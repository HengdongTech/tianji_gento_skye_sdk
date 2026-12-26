"""Read-only geometry audit using the deployed MuJoCo binary model and the original logs."""
import json
import hashlib
from pathlib import Path
import sys
import mujoco as mj
import numpy as np

root=Path(sys.argv[1])
models=Path(sys.argv[2])
m=mj.MjModel.from_binary_path(str(models/'collision.mjb'))
d=mj.MjData(m)
names=[f'waist_joint_{i}' for i in (1,2,3)]+[f'Joint{i}_{side}' for side in 'LR' for i in range(1,8)]
joints=m.jnt_qposadr[[m.joint(n).id for n in names]]
head,*pairs=(models/'collision_pairs.txt').read_text().splitlines()
assert head==f'skye-pairs-v1 {mj.mj_version()} 261'
ids=np.array([[m.geom(a).id,m.geom(b).id,int(k)] for a,b,k in (row.split() for row in pairs)])
a,b,group=ids.T
margin=m.geom_rbound[a]+m.geom_rbound[b]+.06
out={'version':mj.__version__,'assets':{p:hashlib.sha256((models/p).read_bytes()).hexdigest()
                                        for p in ('collision.mjb','collision_pairs.txt')}}
def analyze(q,t):
    low=np.ones((len(q),2))*60.
    key=np.full(low.shape,-1,dtype=int)
    for i,u in enumerate(q):
        d.qpos[joints]=u
        mj.mj_kinematics(m,d)
        diff=d.geom_xpos[a]-d.geom_xpos[b]
        for j in np.flatnonzero(np.einsum('ij,ij->i',diff,diff)<margin*margin):
            mm=mj.mj_geomDistance(m,d,int(a[j]),int(b[j]),.06,None)*1e3
            if mm<low[i,group[j]]:
                low[i,group[j]]=mm
                key[i,group[j]]=j
    ans={}
    for k,label in enumerate(['body','hand']):
        i=int(np.argmin(low[:,k]))
        pair=key[i,k]
        assert pair>=0
        ans[label]=dict(mm=float(low[i,k]),t_s=float(t[i]),index=i,pair=pairs[pair].rsplit(' ',1)[0],
                        under=int((low[:,k]<(5 if k else 20)).sum()))
    return ans
for run in ['flip71-1x.ezENY2XX','000049-1x.8OLLJbpu','000001-1x.gCZb7Itv']:
    folder=root/'online_logs'/run
    x=np.loadtxt(folder/'sent.csv',delimiter=',',skiprows=1)
    z=np.loadtxt(folder/'ik.csv',delimiter=',',skiprows=1)
    p=x[x[:,3]==2]
    t=p[:,0]-p[0,0]
    out[run.split('-')[0]]=dict(raw=analyze(z[:,5:22],z[:,0]*.02),corrected=analyze(z[:,22:39],z[:,0]*.02),
        sent=analyze(p[:,5:22],t),feedback=analyze(p[:,22:39],t))
print(json.dumps(out,indent=2))
