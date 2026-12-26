"""Offline paired SDK replay with identical online targets and a shared logged starting pose."""
from pathlib import Path
import json
import sys
import numpy as np

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parents[2]/'wbc_alg'))
from scheme5_reach import Scheme5
path = here/'data/online_logs/flip71-1x.ezENY2XX'
frames = np.loadtxt(path/'ik.csv',delimiter=',',skiprows=1)
targets = frames[:,39:].reshape(-1,2,4,4)
seed = np.loadtxt(path/'sent.csv',delimiter=',',skiprows=1,max_rows=1)[5:22]

def solve(reach):
    solver = Scheme5(seed,targets[0],reach=reach)
    result = []
    try:
        for i,x in enumerate(targets):
            solver.step(x,targets[max(0,i-1)],.02)
            if solver.fail1 or solver.fail2:
                raise RuntimeError(f'SDK timeout or failure at {i}')
            result.append(solver.q.copy())
    finally:
        solver.close()
    return np.array(result)

def difference(a,b):
    delta = abs(a-b)
    return dict(lift_mm=delta[:,0].max()*1000,angle_deg=np.degrees(delta[:,1:].max()),
                frames_above_1e_8=int(np.count_nonzero(delta.max(axis=1)>1e-8)))

on,off = solve(570.),solve(None)
out = dict(n=len(frames),projected_vs_off=difference(on,off),projected_vs_live=difference(on,frames[:,5:22]))
(here/'projection.json').write_text(json.dumps(out,indent=2)+'\n')
print(out)
