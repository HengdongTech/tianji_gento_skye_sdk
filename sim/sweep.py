"""Compare V5 std_body or k_body triples on full feedback episodes, without wall-clock sleeps."""
import argparse
import csv
import itertools
import json
import sqlite3
import struct
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np
from live import Solver, config, pack, read, v5
from model import NAMES, build
from solve import IK, OUT

DEST = OUT/'sweep'
SETS = ['MoveParcelNew_20261027_2100','FlipMoveLeft_20261029_1520',
        'MoveFlipParcelHandToHand_20261103_1550','MoveParcel_20260928_1550']
GRID = [None, *itertools.product([540,600,660],[-20,-10,0],[-10,0,10])]
GRID += [p for p in itertools.product([480,510,540,570],[-5,0],[-5,0,5]) if p not in GRID]
GRID += list(itertools.product([430,455],[-5,0],[-5,0,5]))


def response(bag_root=IK/'remote', report=OUT/'bags/report.json', names=NAMES):
    # Header-to-recorder time is only a proxy for the command transport path.
    path = next(bag_root.rglob('bag_wbrt_sdk_1_0.db3'))
    offsets = {}
    with sqlite3.connect(path.as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        for suffix in ['body','A','B']:
            samples = []
            for ts,x in db.execute('select timestamp,data from messages join topics on topic_id=topics.id where name=? order by timestamp',
                                   ('/tj/control/user/joint_cmd_'+suffix,)):
                sec,ns = struct.unpack_from('<iI',x,4)
                stamp = sec*10**9+ns
                if samples and stamp-last>500_000_000:
                    break
                samples.append((ts-stamp)/1e6)
                last = stamp
            offsets[suffix] = np.array(samples)
    comm = np.column_stack([offsets['body']]*3+[offsets['A']]*7+[offsets['B']]*7)
    model = json.loads(report.read_text())['delay_ms']
    residual = np.array([model[n] for n in names])-np.median(comm,axis=0)
    if np.any(residual<0) or np.any(comm<0):
        raise ValueError('Check timestamp synchronization')
    return comm,residual


def prepare(path):
    _,t,b,q,tcp = read(path)
    if np.diff(t).max()>.1:
        raise ValueError(f'Feedback gap in {path}')
    return t,b,q,tcp


def evaluate(job):
    key,params = job
    std = None if vary_k else params
    path, (t,b,q,tcp) = records[key]
    args = config(v5,path)
    if vary_k:
        args.sdk_k_body = list(params)
    solver = Solver(v5,args,b[0],q[0],tcp[0],std)
    goal = np.empty((len(t),17))
    failures = held = missing = 0
    worst = 0.
    try:
        for i,target in enumerate(tcp):
            fail,hold,miss = solver.step(target)
            if vary_k and solver.worker.timeouts>=3:
                return dict(dataset=path.parent.name,episode=path.stem,split=key[0],
                            k_body='/'.join(map(str,params)),frames=i+1,timeouts=solver.worker.timeouts,
                            failure=failures+int(fail[0]),held=held+int(hold),missing=missing+int(miss))
            failures += int(fail[0])
            held += int(hold)
            missing += int(miss)
            goal[i] = pack(solver.b,solver.q)
            fk = np.array(solver.kin.hands(solver.b,*solver.q))
            worst = max(worst,np.linalg.norm(fk[:,:3,3]-target[:,:3,3],axis=1).max())
    finally:
        solver.worker.close()
        solver.worker.proc.join()
    if solver.worker.timeouts and not vary_k:
        raise RuntimeError(f'Worker timeout {key} {std}')
    # Same interpolation and per-frame bounds as live.py.
    initial = pack(b[0],q[0])
    limit = np.r_[args.max_lift_step,np.full(16,args.max_angular_step)]
    u = initial.copy()
    ticks,commands = [],[]
    for i,dt in enumerate(np.diff(t)):
        n = max(1,round(dt*args.control_rate))
        delta = np.clip(goal[i]-u,-limit,limit)/n
        for k in range(n):
            ticks.append((t[i]+dt*k/n)*1000)
            u = u+delta
            commands.append(u)
    # Subtract transport median from the fitted extra lag before adding jitter.
    # Preserve message order. Motor dynamics are integrated by MuJoCo position servos.
    arrivals = np.maximum.accumulate(np.array(ticks)[:,None]+residual+
                                      comm[np.arange(len(ticks))%len(comm)],axis=0)
    steps = np.rint(t*1000).astype(int)
    clock = np.arange(steps[-1])
    controls = np.vstack([initial,commands])
    inputs = np.column_stack([controls[np.searchsorted(a,clock,'right'),j]
                              for j,a in enumerate(arrivals.T)])
    d = mj.MjData(m)
    d.qpos[idx] = initial
    actual = np.empty_like(tcp[:,:,:3,3])
    rotations = np.empty_like(tcp[:,:,:3,:3])
    for i,end in enumerate(steps):
        for ctrl in inputs[steps[i-1] if i else 0:end]:
            d.ctrl[:] = ctrl
            mj.mj_step(m,d)
        mj.mj_kinematics(m,d)
        actual[i] = d.xpos[ids]
        rotations[i] = d.xmat[ids].reshape(2,3,3)
    if d.warning.number.any() or not np.isfinite(actual).all():
        raise ValueError('Simulation unstable')
    mm = np.linalg.norm(actual-reference[key][0],axis=2)*1000
    tr = (rotations*reference[key][1]).sum((2,3))
    deg = np.degrees(np.arccos(np.clip((tr-1)/2,-1,1)))
    return dict(dataset=path.parent.name,episode=path.stem,split=key[0],
                **{column: 'initial' if params is None else '/'.join(map(str,params))},
                frames=len(t),timeouts=solver.worker.timeouts,failure=failures,held=held,missing=missing,
                ik_peak_mm=worst,max_arm_step_deg=np.degrees(np.abs(np.diff(goal[:,3:],axis=0))).max(),
                left_mm=mm[:,0].mean(),right_mm=mm[:,1].mean(),mean_mm=mm.mean(),
                p95_mm=np.percentile(mm,95),peak_mm=mm.max(),mean_deg=deg.mean())


def save(name,rows):
    if not rows:
        return
    with (DEST/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=max(rows,key=len).keys())
        w.writeheader()
        w.writerows(rows)


def rank(rows):
    result=[]
    for name in sorted({r[column] for r in rows}):
        group=[r for r in rows if r[column]==name]
        if any('mean_mm' not in r for r in group):
            continue
        item={column:name}
        for split in ['train','test']:
            part=[r for r in group if r['split']==split]
            for k in ['timeouts','failure','held','missing','mean_mm','p95_mm','mean_deg','peak_mm','max_arm_step_deg']:
                fun = sum if k in ('timeouts','failure','held','missing') else max if k in ('peak_mm','max_arm_step_deg') else np.mean
                item[split+'_'+k]=fun([r[k] for r in part])
        result.append(item)
    return sorted(result,key=lambda r:(r['train_failure'],r['train_timeouts'],r['train_mean_mm'],r['train_p95_mm']))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('root',type=Path)
    parser.add_argument('--k-body',action='store_true')
    parser.add_argument('--refine',action='store_true')
    parser.add_argument('--holdout',action='store_true')
    parser.add_argument('--resume',action='store_true')
    parser.add_argument('--workers',type=int,default=6)
    args=parser.parse_args()
    vary_k = args.k_body or args.refine or args.holdout
    column = 'k_body' if vary_k else 'std'
    if vary_k:
        DEST = OUT/'k_body_scan'
        GRID = [(1,1,1)] + [p for p in itertools.product([1,3,10,0.25],repeat=3) if p != (1,1,1)]
    if args.refine:
        DEST = OUT/'k_body_refine'
        GRID = [p for p in itertools.product([0.5,1,2],[2,3,4],[1,1.5,2]) if p != (1,3,1)]
    splits = [('train',5),('test',31)]
    if args.holdout:
        DEST = OUT/'k_body_final'
        splits = [('holdout',47)]
        candidates = []
        for folder in ['k_body_scan','k_body_refine']:
            with (OUT/folder/'episodes.csv').open() as f:
                candidates.extend(csv.DictReader(f))
        assert len(candidates)==90*8
        GRID = []
        for name in sorted({r[column] for r in candidates}):
            group = [r for r in candidates if r[column]==name]
            if len(group)==8 and all(float(r['failure'])==float(r['timeouts'])==float(r['missing'])==0 for r in group):
                GRID.append(tuple(map(float,name.split('/'))))
        GRID = [tuple(int(v) if v.is_integer() else v for v in p) for p in GRID]
    DEST.mkdir(exist_ok=True)
    m=build()
    idx=[m.joint(n).qposadr[0] for n in NAMES]
    ids=[m.body('TCP_Link_'+s).id for s in 'LR']
    comm,residual=response()
    print('Transport medians',np.median(comm,axis=0),flush=True)
    records,reference={},{}
    for split,num in splits:
        for dataset in SETS:
            key=(split,dataset)
            path=args.root/dataset/f'raw_episode_{num:06d}.hdf5'
            records[key]=path,prepare(path)
            t,b,q,_=records[key][1]
            d=mj.MjData(m)
            xyz,rot=[],[]
            for body,arms in zip(b,q):
                d.qpos[idx]=pack(body,arms)
                mj.mj_kinematics(m,d)
                xyz.append(d.xpos[ids])
                rot.append(d.xmat[ids].reshape(2,3,3))
            reference[key]=np.array(xyz),np.array(rot)
            print(key,len(t),t[-1],b[0],flush=True)
    import multiprocessing as mp
    with ProcessPoolExecutor(args.workers,mp_context=mp.get_context('fork')) as pool:
        rows=[]
        if args.resume:
            with (DEST/'episodes.csv').open() as f:
                for row in csv.DictReader(f):
                    rows.append({k:v if k in ('dataset','episode','split',column) else float(v) for k,v in row.items() if v!=''})
            count, remainder = divmod(len(rows),len(records))
            expected = ['initial' if p is None else '/'.join(map(str,p)) for p in GRID[:count]]
            if remainder or expected != [r[column] for r in rows[::len(records)]]:
                raise ValueError('Incomplete coarse sweep')
            GRID=GRID[count:]
        for r in pool.map(evaluate,[(k,std) for std in GRID for k in records]):
            rows.append(r)
            if len(rows)%len(records)==0:
                print(len(rows),r[column],flush=True)
                save('episodes.csv',rows)
                if not args.holdout:
                    save('ranking.csv',rank(rows))
