"""Reproduce three live online trials. No ROS or robot access."""
from pathlib import Path
import csv
import hashlib
import json
import sys
import h5py
import numpy as np
from scipy.spatial.transform import Rotation

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[2]
sys.path.insert(0, str(ROOT/'wbc_alg'))
from prepare_reach570 import FILES, Robot, recorded_q, source, TargetFilter

LOGS = BASE/'logs'
runs = [('flip71','ezENY2XX'), ('000049','8OLLJbpu'), ('000001','gCZb7Itv')]
model = Robot()
axes = ['pitch','yaw']+[s+'J'+str(i) for s in 'LR' for i in range(1,8)]
def fk(q):
    return np.stack([model.kinematics(row)[0] for row in q])

def align(t,q,u):
    assert t[0] <= u[0]+1.e-7 and u[-1] <= t[-1]+1.e-7 and np.min(np.diff(t))>=-1e-7
    return np.column_stack([np.interp(u,t,v) for v in q.T])

def delta(P,Q):
    d = np.linalg.norm(P[:,:,:3,3]-Q[:,:,:3,3],axis=2)*1000
    rot = P[:,:,:3,:3] @ Q[:,:,:3,:3].swapaxes(2,3)
    a = np.degrees(Rotation.from_matrix(rot.reshape(-1,3,3)).magnitude()).reshape(d.shape)
    return np.stack([d,a],axis=2)

def score(d):
    return dict(over=(d>[1,.5]).any(axis=(1,2)).sum(),max=d.max(axis=(0,1)),
                p95=np.percentile(d.max(1),95,axis=0),rms=np.mean(d**2,axis=(0,1))**.5)

def lag(P,Q):
    # 10 ms grids, common overlap for all shifts up to 1.5 s.
    u,v=P[:,:,:3,3]*1000,Q[:,:,:3,3]*1000
    loss=[np.mean(np.sum((u[150-i:len(u)-i]-v[150:])**2,axis=2))**.5 for i in range(151)]
    return dict(ms=10*np.argmin(loss),before=loss[0],after=min(loss))

def run(name,suffix):
    folder=LOGS/'online_logs'/f'{name}-1x.{suffix}'
    m=dict(f.split('=',1) for f in (folder/'result.txt').read_text().split())
    assert m['name']==name and (m['mode'],m['speed'],m['reason'])==('--execute','1','completed')
    x=np.loadtxt(folder/'sent.csv',delimiter=',',skiprows=1)
    with (folder/'sent.csv').open() as f:
        ns=np.array([int(r['feedback_ns']) for r in csv.DictReader(f)],dtype=np.int64)
    z=np.loadtxt(folder/'ik.csv',delimiter=',',skiprows=1)
    assert x.shape==(int(m['sent']),44) and z.shape[1]==71 and np.isfinite(x).all() and np.isfinite(z).all()
    assert np.all(np.diff(ns)>=0) and np.all(np.diff(x[:,0])>0)
    assert np.array_equal(z[:,0],np.arange(len(z))) and m['online_ik']==f'{len(z)}/{len(z)}'
    grid,ref,_=source(LOGS,name,model)
    filt=TargetFilter(ref[0],10)
    target=z[:,39:].reshape(-1,2,4,4)
    rebuilt=np.array([filt.step(u,.005) for u in ref])[::4]
    np.testing.assert_allclose(rebuilt,target,atol=1e-7,rtol=0)
    with h5py.File(LOGS/'data'/FILES[name][0]) as f:
        data,time=('action','timestamps/action_ns') if name=='flip71' else ('states/values','states/timestamp_ns')
        end=recorded_q(f[data][-1])
        dur=(f[time][-1]-f[time][0])/1.e9
        nrec=len(f[time])
    a=np.flatnonzero(x[:,3]==2)
    assert len(a)==int(m['playback_ticks']) and np.all(np.diff(a)==1) and x[-1,3]==5
    p=x[a]
    t0=p[0,0]
    t=p[:,0]-t0
    cmd,obs=p[:,5:22],p[:,22:39]
    for col in (2,43):
        assert abs(p[-1,col]-(len(z)-1))<1e-6
    progress=(p[:,2]-p[:,43])*20
    assert np.min(progress)>-1e-6
    # Playback guards use the current feedback and last sent command, even on repeated stamps.
    diff=np.abs(obs-x[a-1,5:22])
    deg=np.degrees(diff[:,1:])
    i,j=np.unravel_index(deg.argmax(),deg.shape)
    lo,hi=np.searchsorted(ns,ns[a[i]],side='left'),np.searchsorted(ns,ns[a[i]],side='right')
    assert lo>=a[0] and hi<=a[-1]
    fresh=np.r_[True,np.diff(ns)>0]
    stampgap=np.diff(ns[a][fresh[a]])*1e-6
    # Existing --last defines the domain using the issuing tick.
    idx=a[fresh[a+1]]
    tracking=delta(fk(x[idx,5:22]),fk(x[idx+1,22:39])).max(1)
    guard=dict(peak=deg[i,j],t=t[i],axis=axes[j],lift_mm=diff[:,0].max()*1000,ge9=(deg.max(1)>=9).sum(),
               fresh_deg=np.degrees(abs(x[idx,6:22]-x[idx+1,23:39])).max(),fresh_n=len(idx),
               fresh_tcp=np.percentile(tracking,[50,95,100],axis=0),stamp_gap_ms=np.percentile(stampgap,[50,100]),
               first_row=lo,span_ms=1000*(x[hi-1,0]-x[lo,0]),seen=int(hi-lo),
               same_stamp_deg=deg[lo-a[0]:hi-a[0]+1,j],to_next_ms=(ns[hi]-ns[lo])/1.e6,
               max_send_gap_50ms=p[abs(t-t[i])<.05,1].max())
    pathq=align(p[:,43],cmd,z[:,0])
    scores={k:score(delta(fk(q),target)) for k,q in [('raw',z[:,5:22]),('corrected',z[:,22:39]),
                    ('input',align(p[:,2],cmd,z[:,0])),('path',pathq)]}
    np.testing.assert_allclose(scores['raw']['max'],z[:,3:5].max(0),atol=1e-6)
    # Start 20 ms in, stop 30 ms before the 5 ms reference grid endpoint.
    g=np.arange(2,2*(len(z)-1)-2)*.01
    R=ref[4:2*(len(g)+2):2]
    C=fk(align(t,cmd,g))
    F=fk(align(x[fresh,0]-t0,x[fresh,22:39],g))
    assert len(R)==len(g) and np.allclose(g,grid[4:2*(len(g)+2):2])
    compare={}
    for label,A,B in [('ref_cmd',R,C),('ref_fb',R,F),('cmd_fb',C,F)]:
        e=delta(A,B)
        compare[label]=dict(rms=np.mean(e**2,axis=(0,1))**.5,fit=lag(A,B))
    gap=p[:,1]
    phase=gap.sum()/1000.
    assert abs(float(m['playback_s'])-phase)<1e-4
    assert abs(float(m['mean_publish_hz'])-len(p)/phase)<.001
    span=t[p[:,2]==len(z)-1][0]-t[p[:,2]==0][-1]
    np.testing.assert_allclose(span,float(m['input_span_s']),atol=.0001)
    final=delta(fk(x[-1:,22:39]),fk(end[None]))[0]
    fin_cmd=delta(fk(x[-1:,22:39]),fk(x[-1:,5:22]))[0]
    assert np.all(fin_cmd<=[8,1.5])
    timing=dict(recorded=dur,rec_rows=nrec,seconds=phase,extra=phase-dur,scale=dur/phase,
                input_s=span,hz=len(p)/phase,ticks=len(p),n_ik=len(z),waits=int(m['waits']),
                gap10=(gap>=10).sum(),gap_ms=np.percentile(gap,[50,99,100]),gap_t=t[gap.argmax()],
                peak_all=x[:,1].max(),solve_ms=[z[:,2].mean(),*np.percentile(z[:,2],[99,100])],
                solve20=(z[:,2]>20).sum(),progress_ms=np.percentile(progress,[50,95,100]),
                lag_peak_t=t[progress.argmax()],local_ms=float(m['max_local_delay_ms']))
    adjust=abs(z[:,5:22]-z[:,22:39]).max(1)
    # Keep every controller tick. Re-used timestamps are indicated explicitly.
    np.savetxt(BASE/f'{name}.csv',np.c_[t,p[:,2]*.02,p[:,43]*.02,progress,gap,
               fresh[a].astype(int),deg.max(1),diff[:,0]*1000,deg[:,j]],
               header='t_s,input_s,path_s,progress_gap_ms,gap_ms,new_feedback,guard_max_deg,guard_lift_mm,'+
               axes[j]+'_deg',delimiter=',',fmt='%.8f',comments='')
    return dict(folder=folder.name,timing=timing,scores=scores,compare=compare,guard=guard,
                adjustments=(adjust>1e-8).sum(),adj_deg=np.degrees(adjust.max()),final=final,final_cmd=fin_cmd)

metrics={key:run(key,suffix) for key,suffix in runs}
(BASE/'metrics.json').write_text(json.dumps(metrics,indent=2,default=lambda a:a.tolist(),allow_nan=False)+'\n')
files=sorted(p for p in LOGS.rglob('*') if p.is_file())
(BASE/'sources.sha256').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+str(p.relative_to(BASE))+'\n' for p in files))
for key,m in metrics.items():
    print(key,m['timing']['n_ik'],m['guard']['peak'],m['timing']['seconds'])
