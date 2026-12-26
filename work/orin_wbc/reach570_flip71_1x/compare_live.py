"""Recompute the same-input comparison from the archived bag and CSVs, without ROS."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'ep71_1x_comparison'))
from analyze import BAG, DATA, ROOT, err, fac, fk, interp, names, poses, read, rob, source
from collision import SelfCollision

live = HERE/'data/online_logs/flip71-1x.ezENY2XX'
prior = HERE/'data/logs/flip71.OigoYXxs'
recording = DATA/'episode_MoveFlipOneNewHome_ep71_recorded.hdf5'
paths = [recording, BAG, next(DATA.glob('*.npz')), live/'result.txt', live/'ik.csv',
         live/'sent.csv', prior/'live.csv', prior/'result.txt', ROOT/'wbc_alg/urdf/Gento_Skye_wbc.urdf',
         ROOT/'wbc_alg/urdf/collision_hulls.npz']
assert hashlib.sha256(recording.read_bytes()).hexdigest() == 'd4d01e9a4e915726618f23b022457c6694ffebabefd9e2135d4cf2b1f9fd36fb'
rt, rq, ref = source(recording)
assert len(rt) == 469 and abs(rt[-1]-15.6)<1e-6
z = np.load(paths[2])
np.testing.assert_allclose(rq*fac, np.c_[z['recorded_body'], z['recorded_q'].reshape(-1,14)], atol=1e-9, rtol=0)
g = np.arange(2, 1558)*.01
R = poses(rt,ref,g)
sc = SelfCollision()
report = {}
series = {'t_s':g}

def clearance(q):
    return np.min([sc.minimum(row) for row in q],axis=0)*1000

def compare(key, a, b):
    # Both hands. Spatial data are in metres. Shift is fitted in 10 ms steps.
    d, angle = err(a,b)
    series[key] = d.max(1)
    u,v = a[:,:,:,3]*1000,b[:,:,:,3]*1000
    cost = [np.mean(np.sum((u[100-i:len(g)-i] - v[100:])**2,axis=-1))**.5 for i in range(101)]
    return dict(rms_mm=np.mean(d*d)**.5, rms_deg=np.mean(angle*angle)**.5, peak_mm=d.max(),
                fitted_ms=10*np.argmin(cost), common_rms_mm=cost[0], shifted_rms_mm=min(cost))

def trial(label, t, q, s, f):
    assert all(a[0]<=g[0] and a[-1]>=g[-1] and np.all(np.diff(a)>0) for a in [t,s])
    C,F = fk(interp(t,q,g)), fk(interp(s,f,g))
    gaps = np.diff(t)*1000
    series[label+'_left_z_mm'] = F[:,0,2,3]*1000
    return dict(seconds=t[-1]-t[0],hz=1000/gaps.mean(),p99_ms=np.percentile(gaps,99),peak_ms=gaps.max(),
                ge10=(gaps>=10).sum(),gaps=len(gaps),cmd_min_mm=clearance(q),
                fb_min_mm=clearance(f[(s>=0)&(s<=t[-1])]),step_deg=np.max(abs(np.diff(q[:,3:],axis=0)))*180/np.pi,
                ref_cmd=compare(label+'_ref_cmd',R,C),ref_fb=compare(label+'_ref_fb',R,F),
                cmd_fb=compare(label+'_cmd_fb',C,F))

for n,(t,q,s,f) in enumerate(read(BAG)):
    b = len(t)-(1+7*(len(rt)-1))
    assert t[b]-t[b-1]>.03 and np.max(abs((q[b::7,:3]*fac[:3])-z['body']))<.001
    report['V5'+str(n+1)] = trial('V5'+str(n+1), t[b:]-t[b], q[b:], s-t[b], f)
assert len(report)==2

def read_live(path):
    x = np.loadtxt(path,delimiter=',',skiprows=1)
    assert np.isfinite(x).all() and np.all(np.diff(x[:,0])>0) and np.all(np.diff(x[:,4])>=0)
    p = x[x[:,3]==2]
    ix = np.flatnonzero((x[:-1,3]==2) & (np.diff(x[:,4])>0))
    d,a = err(fk(x[ix,5:22]),fk(x[ix+1,22:39]))
    dev = np.abs(x[ix,5:22]-x[ix+1,22:39])*fac
    pos = np.unravel_index(dev[:,1:].argmax(), dev[:,1:].shape)
    stats = dict(samples=len(p),fresh=len(ix),seconds=p[:,1].sum()/1000, hz=1000/p[:,1].mean(),
                 gap_ms=np.percentile(p[:,1],[99,100]),lift_mm=dev[:,0].max(),angle_deg=dev[:,1:].max(),
                 joint=names[1+pos[1]],at_s=x[ix[pos[0]],0]-p[0,0],
                 xyz_mm=np.percentile(d.max(1),[50,95,100]),rot_deg=np.percentile(a.max(1),[50,95,100]))
    return x,p,stats

x,p,report['online_vs_prev'] = read_live(live/'sent.csv')
_,_,report['precomputed_vs_prev'] = read_live(prior/'live.csv')
assert 'mode=--execute speed=1 reason=completed' in (live/'result.txt').read_text()
assert 'reason=completed' in (prior/'result.txt').read_text()
fresh = x[np.r_[True,np.diff(x[:,4])>0]]
t0 = p[0,0]
report['new'] = trial('new',p[:,0]-t0,p[:,5:22],fresh[:,0]-t0,fresh[:,22:39])
series['ref_left_z_mm'] = R[:,0,2,3]*1000
series['cmd_left_z_mm'] = fk(interp(p[:,0]-t0,p[:,5:22],g))[:,0,2,3]*1000
series['progress_gap_ms'] = interp(p[:,0]-t0,20*(p[:,2]-p[:,43]),g)
ik = np.loadtxt(live/'ik.csv',delimiter=',',skiprows=1)
assert np.array_equal(ik[:,0],np.arange(781)) and len(p)==3217 and len(x)==3952
raw, corrected = ik[:,5:22], ik[:,22:39]
distances=[]
for q in raw:
    rob.kinematics(q)
    distances.append(rob.distances())
local = (p[:,2]-p[:,43])*20
report['ik'] = dict(max_reach_mm=np.max(distances,axis=0)*1000, raw_min_mm=clearance(raw),
                    corrected_min_mm=clearance(corrected),changes=(np.max(abs(corrected-raw),axis=1)>1e-8).sum(),
                    lag_ms=np.percentile(local,[50,95,100]),peak_at_s=p[local.argmax(),0]-t0,
                    over20ms=(ik[:,2]>20).sum(),solve_ms=np.percentile(ik[:,2],[50,95,99,100]),
                    final_mm_deg=[e[0] for e in err(fk(x[-1:,22:39]),ref[-1:])])
for key,j in [('input',2),('path',43)]:
    assert np.all(np.diff(p[:,j]) >= -1e-7) and abs(p[-1,j]-780)<1e-6
    cmd = interp(p[:,j],p[:,5:22],ik[:,0])
    d,a = err(fk(cmd),ik[:,39:].reshape(-1,2,4,4)[:,:,:3])
    report[key] = dict(peak_mm=d.max(),peak_deg=a.max(),over=((d>1)|(a>.5)).any(1).sum())

for i,folder in enumerate(['flip71._wkk5mr8','flip71.gzkszmz8','flip71.uvpbf_ha'],1):
    path = HERE.parent/'flip71_live/data'/folder
    assert hashlib.sha256((path/'episode71_aligned.hdf5').read_bytes()).digest()==hashlib.sha256(recording.read_bytes()).digest()
    paths.extend([path/'live.csv.result.txt',path/'live.csv'])
    meta = dict(row.split('=',1) for row in paths[-2].read_text().splitlines())
    w = np.loadtxt(paths[-1],delimiter=',',skiprows=1)
    assert meta['trajectory']=='MoveFlipOneNewHome' and meta['speed']=='1'
    t = w[:,0]
    origin = t[np.argmin(abs(t-float(meta['playback_start_s'])))]
    report['W'+str(i)] = dict(reason=meta['reason'],last_s=w[-1,1]-origin,qp=meta['qp_fail'],col=meta['col_stop'])
(HERE/'metrics.json').write_text(json.dumps(report,indent=2,default=lambda x:x.tolist(),allow_nan=False)+'\n')
(HERE/'sources.sha256').write_text(''.join(hashlib.sha256(path.read_bytes()).hexdigest()+'  '+str(path.relative_to(ROOT))+'\n' for path in paths))
np.savetxt(HERE/'curves.csv',np.column_stack(list(series.values())),fmt='%.6f',delimiter=',',header=','.join(series),comments='')
