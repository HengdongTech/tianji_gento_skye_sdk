"""Replay every Home match through the unchanged V5 and Apex regression functions."""
import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import ik_pilot as p
from live import read
from home_screen import HOME, OUT


def fk(kin, q):
    return np.asarray(kin.hands(np.r_[1000*q[0], np.degrees(q[1:3])], *np.degrees(q[3:].reshape(2, 7))))


def screen(root):
    rows = list(map(json.loads, (OUT/'starts.jsonl').read_text().splitlines()))
    kin = p.sdk.SdkKin(p.config(p.sdk, root/rows[0]['file']))
    ref = fk(kin, HOME)
    cases = []
    for row in rows:
        for kind in ['aligned', 'raw']:
            if kind+'_q' not in row:
                continue
            tcp = fk(kin, np.array(row[kind+'_q']))
            mm = np.linalg.norm((tcp-ref)[:, :3, 3],axis=1).max()
            tr = (tcp[:,:3,:3]*ref[:,:3,:3]).sum((1,2))
            deg = np.degrees(np.arccos(np.clip((tr-1)*.5,-1,1))).max()
            row[kind+'_mm'], row[kind+'_deg'] = mm, deg
            matched = row[kind+'_lift_mm']<=3 and row[kind+'_angle_deg']<=2
            row[kind+'_match'] = bool(matched and mm<=12 and deg<=2.5)
            if matched:
                cases.append((row['file'],kind))
    (OUT/'screen.json').write_text(json.dumps(rows,allow_nan=False))
    return cases


def replay(root, file, kind):
    path = root/file
    dest = OUT/kind/(file.replace('/','_')+'.json')
    if dest.exists():
        return
    ns,t,body,arms,targets = read(path)
    start = 0
    if kind == 'aligned':
        with p.h5py.File(path) as f:
            first = int(f['actions/timestamp_ns'][0])
        start = int(np.argmin(abs(ns.astype('int64')-first)))
        assert abs(int(ns[start])-first)<=20_000_000
    t = (ns[start:]-ns[start])*1e-9
    b,q,tcp = body[start],arms[start],targets[start:]
    ini = p.pack(b,q)
    assert abs(ini[0]-HOME[0])<=.003 and np.degrees(abs(ini[1:]-HOME[1:])).max()<=2
    m = p.mj.MjModel.from_xml_path(str(p.ROOT/'sim/apex_pilot.xml'))
    idx = [m.joint(n).qposadr[0] for n in p.NAMES]
    goal,flags,to = p.solve(path,(t,b,q,tcp),p.v5,[1,1,1])
    fail,held,missing = flags.sum(0).tolist()
    r = dict(file=file,kind=kind,start=start,frames=len(t),seconds=t[-1],
             fail=fail,held=held,missing=missing,timeouts=to,gap_ms=1000*np.diff(t).max(),
             step=np.degrees(abs(np.diff(goal[:,3:],axis=0))).max(),**p.audit(m,idx,goal,ini,t))
    intervals = np.flatnonzero(np.diff(np.r_[0,flags[:,0],0])).reshape(-1,2)
    r['intervals'] = [[int(i)+start,int(j)-1+start,t[i],t[j-1]] for i,j in intervals]
    assert sum(j-i+1 for i,j,_,_ in r['intervals']) == fail
    for tag, delay in [('servo',None),('delayed',p.response())]:
        feedback,command = p.replay(m,idx,t,ini,goal,delay)
        r[tag] = p.score(m,idx,feedback,tcp)
    for tag,x in [('raw',goal),('command',command)]:
        r[tag] = p.score(m,idx,x,tcp)
    dest.with_suffix('.tmp').write_text(json.dumps(r,allow_nan=False))
    dest.with_suffix('.tmp').replace(dest)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('--case',nargs=2)
    parser.add_argument('--workers',type=int,default=12)
    args = parser.parse_args()
    if args.case:
        replay(args.root,*args.case)
    else:
        for kind in ('raw','aligned'):
            (OUT/kind).mkdir(exist_ok=True)
        cases = screen(args.root)
        print('cases',len(cases),flush=True)
        def launch(job):
            res = subprocess.run([sys.executable,__file__,str(args.root),'--case',*job],
                                 stdout=subprocess.DEVNULL)
            if res.returncode:
                print('ERROR',job,res.returncode,flush=True)
            return res.returncode
        begin = time.monotonic()
        bad = 0
        with ThreadPoolExecutor(args.workers) as ex:
            for k,rc in enumerate(ex.map(launch,cases),1):
                bad += int(bool(rc))
                if k%25==0: print(k, round(time.monotonic()-begin,1),flush=True)
        print('done',len(cases),'errors',bad,flush=True)
        sys.exit(int(bool(bad)))
