"""Offline targets and SDK solves. Run the frozen SDK worker in a child per trajectory."""
import os
os.environ.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
import argparse
import hashlib
import json
import sys
import time
import traceback
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
import h5py
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'sim/out/all_motion'
BASE = ROOT/'sim/out/apex/home702'
sys.path.insert(0, str(BASE/'ref/wbc_alg'))
from run import Robot, recorded_q, TargetFilter, Scheme5


def key(row):
    return row['file'].replace('/', '__').removesuffix('.hdf5')


def atomic(dest, **fields):
    tmp = dest.with_suffix('.tmp')
    with tmp.open('wb') as f:
        np.savez(f, **fields)
    tmp.replace(dest)


def targets(row):
    dest = OUT/'targets'/(key(row)+'.npz')
    if dest.exists():
        with np.load(dest) as z:
            assert z['digest'].item()==row['sha256']
        return dest
    with h5py.File(OUT/'input'/row['file']) as h:
        x,ns = h['states/values'][:], h['states/timestamp_ns'][:].astype('int64')
    assert hashlib.sha256(ns.tobytes()+x.tobytes()).hexdigest()==row['sha256']
    t = (ns - ns[0])*1e-9
    assert np.all(np.diff(t)>0)
    grid = np.arange(0,t[-1],.005)
    bot = Robot()
    poses = np.array([bot.kinematics(recorded_q(r))[0] for r in x])
    raw = np.tile(np.eye(4),(len(grid),2,1,1))
    for a in range(2):
        for d in range(3):
            raw[:,a,d,3] = np.interp(grid,t,poses[:,a,d,3])
        raw[:,a,:3,:3] = Slerp(t,Rotation.from_matrix(poses[:,a,:3,:3]))(grid).as_matrix()
    filt = TargetFilter(raw[0],10.)
    goal = np.array([filt.step(p,.005) for p in raw])
    atomic(dest, q0=recorded_q(x[0]), raw=raw, goal=goal, digest=row['sha256'])
    return dest


def solve(row, method, z):
    dest = OUT/method/(key(row)+'.npz')
    if dest.exists():
        with np.load(dest) as data:
            assert data['digest'].item()==row['sha256']
        return 'cached'
    stride = 4 if method=='r50' else 1
    q0 = z['q0'].copy()
    goal = z['goal'][::stride]
    first = z['raw'][0]
    if method!='r50':
        bot = Robot()
        q0[:3] = np.clip(q0[:3],bot.lo[:3],bot.hi[:3])
    solver = Scheme5(q0,first, None if method=='v5' else 570.)
    try:
        initial = solver.q.copy()
        q = np.empty((len(goal),17))
        fails = np.empty((len(goal),2),dtype=np.int32)
        prev=first
        for i,g in enumerate(goal):
            solver.step(g,prev,.005*stride)
            prev=g
            q[i]=solver.q
            fails[i]=solver.fail1,solver.fail2
        assert np.isfinite(q).all()
        atomic(dest, q=q, initial=initial, counts=fails, digest=row['sha256'])
        return f'{len(q)}/{solver.fail1}/{solver.fail2}'
    finally:
        solver.close()


def job(row, methods):
    with open(os.devnull,'w') as null:
        os.dup2(null.fileno(),1)
    result={}
    with np.load(targets(row)) as z:
        for m in methods:
            if m=='targets' or (row.get('old') and m in ('v5','r570')):
                continue
            try:
                result[m]=solve(row,m,z)
            except Exception:
                result[m]='ERROR '+traceback.format_exc()
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('methods',nargs='+',choices=['v5','r570','r50','targets'])
    p.add_argument('--workers',type=int,default=19)
    p.add_argument('--match',default='')
    p.add_argument('--cohort',choices=['new','old','all'],default='all')
    args=p.parse_args()
    rows=[r for r in json.loads((OUT/'manifest.json').read_text()) if args.match in r['file'] and
          (args.cohort=='all' or r['old']==(args.cohort=='old'))]
    rows.sort(key=lambda r:(r['old'],-r['seconds']))
    t0=time.monotonic()
    errors=0
    print('rows',len(rows),'workers',args.workers,'methods',args.methods,flush=True)
    with ProcessPoolExecutor(args.workers) as pool:
        jobs={pool.submit(job,r,args.methods):r for r in rows}
        for n,f in enumerate(as_completed(jobs),1):
            try:
                result=f.result()
                errors+=sum('ERROR' in x for x in result.values())
            except Exception:
                result='ERROR '+traceback.format_exc()
                errors+=1
            print(n,round(time.monotonic()-t0,1),key(jobs[f]),result,flush=True)
    print('errors',errors)
    sys.exit(bool(errors))
