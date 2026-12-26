"""Repeat each failing case serially, recording which arm first rejects a target."""
import json
import sys
from pathlib import Path
import numpy as np
from home_screen import OUT
from live import Solver, config, pack, read, v5

def verify(root,r):
    path=root/r['file']
    ns,t,b,q,tcp=read(path)
    a=r['start']
    args=config(v5,path)
    args.sdk_k_body=[1,1,1]
    solver=Solver(v5,args,b[a].copy(),q[a].copy(),tcp[a])
    track=solver.kin.arms.track
    rejects=[]
    def log(i,*params):
        result=track(i,*params)
        if result[0] is None:
            rejects.append(['L','R'][i])
        return result
    solver.kin.arms.track=log
    goals=[]
    failed={}
    try:
        for i in range(a,len(t)):
            rejects.clear()
            fail,_,_=solver.step(tcp[i])
            goals.append(pack(solver.b,solver.q))
            if any(fail):
                failed[i]=''.join(rejects)
    finally:
        solver.worker.close()
        solver.worker.proc.join()
    expected=[i for x,y,_,_ in r['intervals'] for i in range(x,y+1)]
    diff=np.degrees(np.diff(np.array(goals)[:,3:],axis=0))
    step,joint=np.unravel_index(abs(diff).argmax(),diff.shape)
    return dict(file=r['file'],kind=r['kind'],same_frames=list(failed)==expected,
                failures=len(failed),timeouts=solver.worker.timeouts,
                rejected_attempts={v:list(failed.values()).count(v) for v in set(failed.values())},
                jump_frame=int(a+step+1),jump_joint=('L' if joint<7 else 'R')+str(joint%7+1),
                jump_deg=diff[step,joint])
if __name__=='__main__':
    cases=[json.loads(p.read_text()) for p in sorted(OUT.glob('*/*.json'))]
    results=[verify(Path(sys.argv[1]),r) for r in cases if r['fail']]
    (OUT/'recheck.json').write_text(json.dumps(results,indent=2))
