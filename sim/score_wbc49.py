"""Score the actual same-tick command against the C++ controller target, plus upstream results."""
import csv
import json
from pathlib import Path
import re
import sys
import mujoco as mj
import numpy as np

root=Path(__file__).resolve().parents[1]
out=Path(sys.argv[1])
author=Path(sys.argv[2])
model=mj.MjModel.from_xml_path(str(root/'wbc_alg/cpp/build/models/Gento_Skye_wbc.urdf'))
names=['waist_joint_1','waist_joint_2','waist_joint_3']+[f'Joint{j}_{arm}' for arm in 'LR' for j in range(1,8)]
idx=[model.joint(n).qposadr[0] for n in names]
d=mj.MjData(model)
body=[model.body('TCP_Link_'+s).id for s in 'LR']
rows=[]
for path in sorted(author.glob('*/*.npz')):
    name=path.parent.name
    r=json.loads((author/(name+'_summary.json')).read_text())[0]
    with np.load(path) as f:
        t=f['t']
        mm,deg=f['errors'].max(axis=1).T
        bad=(mm>1)|(deg>.5)
        assert bad.sum()==r['failed_frames'] and len(t)==5221
        rows.append((name,t,mm,deg,bad,r['arm_step_change_max_deg']))
for name in ['full','direct','nofilter','fastfilter']:
    log=(out/(name+'.txt')).read_text()
    start=float(re.search('playback_start_s=([0-9.]+)',log)[1])
    x=np.loadtxt(out/(name+'.csv'),delimiter=',',skiprows=1)
    x=x[(x[:,0]>=start)&(x[:,0]<start+26.103924131)]
    t=x[:,0]-start
    assert len(t)==5221
    poses=x[:,-24:].reshape(-1,2,3,4)
    p=[]; rots=[]
    for q in x[:,8:25]:
        d.qpos[idx]=q
        mj.mj_kinematics(model,d)
        p.append(d.xpos[body])
        rots.append(d.xmat[body].reshape(2,3,3))
    mm=1000*np.linalg.norm(np.array(p)-poses[:,:,:,3],axis=2).max(1)
    tr=(np.array(rots)*poses[:,:,:,:3]).sum((2,3))
    deg=np.degrees(np.arccos(np.clip((tr-1)*.5,-1,1))).max(1)
    bad=(mm>1)|(deg>.5)
    rows.append((name,t,mm,deg,bad,np.degrees(np.abs(np.diff(x[:,11:25],axis=0))).max()))
with (root/'docs/WBC49_200Hz.csv').open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow(['mode','steps','failed','peak_mm','peak_deg','max_arm_step_deg','failed_intervals_seconds'])
    for name,t,mm,deg,bad,step in rows:
        intervals=' | '.join(f'{t[i]:.3f}-{t[j-1]:.3f}' for i,j in np.flatnonzero(np.diff(np.r_[0,bad,0])).reshape(-1,2))
        writer.writerow([name,len(t),bad.sum(),mm.max(),deg.max(),step,intervals])
        print(name,bad.sum(),round(mm.max(),4),round(deg.max(),4),round(step,4),intervals[:105])
