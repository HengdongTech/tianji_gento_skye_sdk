"""Recompute MoveFlipOneNewHome 71 from archived logs and the historical ROS bag. No ROS client."""
import sys, json, csv, hashlib
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(OUT.parent/'ep71_1x_comparison'))
from analyze import fk, err, stats, interp, poses, fit, cadence, source, read, BAG, DATA, ROOT, fac, names
from collision import SelfCollision

ORDER=['flip71._wkk5mr8','flip71.gzkszmz8']
SHA=['30cdb8e30063c39e8ee984fe1d13b788993de556216e0075b2fd7bc45f304cdc',
     '93a11c8140f6b3272820696c558a9b2cf912810074508aafad54079df3abd1e9']
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
paths=[BAG,ROOT/'wbc_alg/urdf/Gento_Skye_wbc.urdf',ROOT/'wbc_alg/urdf/collision_hulls.npz',
       next(DATA.glob('*.npz')),next(DATA.glob('*.hdf5'))]
rt,rq,R=source(paths[-1])
assert digest(paths[-1])=='d4d01e9a4e915726618f23b022457c6694ffebabefd9e2135d4cf2b1f9fd36fb'
assert len(rt)==469 and np.isclose(rt[-1],15.600000381)
sc=SelfCollision()
def save(name,h,arr):
    np.savetxt(OUT/name,arr,delimiter=',',header=h,comments='',fmt='%.9f')
def ranges(mask,t):
    ix=np.flatnonzero(mask)
    return [[t[g[0]],t[g[-1]],len(g)] for g in np.split(ix,np.where(np.diff(ix)>1)[0]+1) if len(g)]
def summarize(t,c,f):
    D,A=err(c,f)
    return dict(mm=stats(D),deg=stats(A),peak_time_mm=t[D.argmax(0)],peak_time_deg=t[A.argmax(0)])

def trial(k):
    p=OUT/'data'/ORDER[k]
    paths.extend(sorted(p.glob('*')))
    assert digest(p/'live.csv')==SHA[k] and digest(p/'episode71_aligned.hdf5')==digest(next(DATA.glob('*.hdf5')))
    info=dict(l.split('=',1) for l in (p/'live.csv.result.txt').read_text().splitlines())
    assert info['trajectory']=='MoveFlipOneNewHome' and info['speed']=='1' and info['final_target_s']=='-1'
    x=np.loadtxt(p/'live.csv',delimiter=',',skiprows=1)
    with (p/'live.csv').open() as fp:
        ns=np.array([int(r['stamp_ns']) for r in csv.DictReader(fp)],np.int64)
    assert np.isfinite(x).all() and len(x)==int(info['samples']) and np.all(np.diff(ns)>=0)
    start=int(np.argmin(abs(x[:,0]-float(info['playback_start_s']))))
    origin=x[start,0]
    assert abs(origin-float(info['playback_start_s']))<1e-5
    z=x[start:]
    assert (z[:,2]==0).all()
    t=z[:,0]-origin
    ct=z[:,1]-origin
    assert np.all(np.diff(ct)>0) and np.all(np.diff(t)>0)
    c=z[:,8:25]; f=z[:,25:42]
    prev=x[start-1:-1,8:25]
    delta=abs(prev-f)*fac
    head=np.degrees(abs(x[start-1:-1,42:44]-z[:,44:46]))
    assert np.all(delta<=np.r_[20,np.full(16,10)]) and head.max()<=10
    if_same=abs(c-f)*fac
    fresh=np.diff(ns[start-1:])>0
    u=np.where(fresh)[0]
    C,F,T=fk(c),fk(f),z[:,-24:].reshape(-1,2,3,4)
    D,A=err(C,T)
    over=((D>1)|(A>.5)).any(1)
    gaps=np.r_[0,np.diff(x[:,1])*1000]
    assert np.isclose(gaps.max(),float(info['send_gap_max_ms']))
    assert int(info['missed_ticks'])==sum(x[:,46]>5) and int(info['wake_late_ticks'])==sum(x[:,6]>=5)
    idx=(x[:,46]>5)|(x[:,6]>=5)|(gaps>=10)|(x[:,3]>=5)
    events=np.c_[np.arange(len(x)),x[:,0]-origin,np.roll(x[:,1],1)-origin,x[:,1]-origin,
                 x[:,3:7],x[:,46],gaps][idx]
    tag='W'+str(k+1)
    save(tag+'_timing.csv','row,time_s,prev_sent_s,sent_s,step_ms,cpu_ms,work_ms,wake_late_ms,pre_wait_late_ms,gap_ms',events)
    save(tag+'_tracking.csv','row,time_s,sent_s,fresh,gap_ms,step_ms,prev_L3_deg,feedback_L3_deg,cmd_L3_deg,guard_L3_deg,if_reused_L3_deg,guard_L5_deg,guard_L4_deg,guard_lift_mm,solver_L_mm,solver_R_mm,solver_L_deg,solver_R_deg',
         np.c_[np.arange(start,len(x)),t,ct,fresh,gaps[start:],z[:,3],np.degrees(np.c_[prev[:,5],f[:,5],c[:,5]]),
               delta[:,5],if_same[:,5],delta[:,7],delta[:,6],delta[:,0],D,A])
    last200=np.where(ct>=ct[-1]-.2)[0]
    last500=u[t[u]>=t[-1]-.5]
    stamp_s=(ns[start:][u]-ns[start:][u[0]])*1e-9
    clear=np.array([sc.minimum(j) for j in f[u]])*1e3
    rates=lambda q: np.degrees((q[-1,5]-q[last200[0],5])/(ct[-1]-ct[last200[0]]))
    rows=last200
    # Max step at the actual publication instants and concentration of timing anomalies.
    event_gaps=gaps[start:]
    band=(t>=1.55)&(t<=1.75)
    result=dict(band_late_count=int(np.sum(z[band,46]>5)),band_gaps=event_gaps[band&(event_gaps>=10)],run=ORDER[k],meta=info,origin=origin,n=len(z),last_t=t[-1],last_sent=ct[-1],
                pct=100*ct[-1]/rt[-1],obs=cadence(stamp_s),cmd=cadence(ct),guard_max=delta.max(0),
                guard_peak_time=t[delta.argmax(0)],head_max=head.max(0),axes=names,guard_final=delta[-1],
                last_deg=np.degrees([prev[-1,5],f[-1,5],c[-1,5]]),if_unchanged=if_same[-1],
                gap_count_in_half=np.diff(last500),solver_fit=summarize(t,C,T),
                control_fb=summarize(t,F,T),bad=ranges(over,t),bad_count=sum(over),min_feedback_gap_mm=clear.min(0),
                timing_count=len(events),step_ms=stats(z[:,3]),prev_200=dict(duration_s=ct[-1]-ct[rows[0]],
                gap_ms=np.max(np.diff(ct[rows])*1000),step_ms=z[rows,3].max(),cmd_change_deg_s=rates(c),
                obs_change_deg_s=rates(f),start_deg=delta[rows[0],5]),
                fb_age_fit_l3=fit(ct,c[:,5:6]*fac[5],t[u],f[u,5:6]*fac[5]),
                max_cmd_step_deg=np.degrees(abs(np.diff(c[:,3:],axis=0))).max())
    return result,(ct,c,t[u],f[u])

def v5():
    z=np.load(next(DATA.glob('*.npz')))
    np.testing.assert_allclose(rq*fac,np.c_[z['recorded_body'],z['recorded_q'].reshape(-1,14)],atol=1e-10,rtol=0)
    solved=np.c_[z['body'],z['q'].reshape(-1,14)]/fac
    count=1+(len(solved)-1)*7
    for t,q,s,f in read(BAG):
        start=len(q)-count
        assert t[start]-t[start-1]>.03 and abs((q[start::7,:3]-solved[:,:3])*fac[:3]).max()<.001
        st=t[start]
        yield t[start:]-st,q[start:],s-st,f

def compare(tag,series,stop):
    ct,c,s,f=series
    # Uniform grid, identical alignment and no endpoint extrapolation.
    g=np.arange(2,round(stop*100)+1)*.01
    assert g[0]>=max(s[0],ct[0]) and g[-1]<=min(ct[-1],s[-1])
    q=interp(ct,c,g)
    obs=interp(s,f,g)
    C,F=fk(q),fk(obs)
    raw=poses(rt,R,g)
    DR,AR=err(raw,F)
    DC,AC=err(C,F)
    DRc,ARc=err(raw,C)
    d=abs(q-obs)*fac
    fitC=fit(g,C[:,:,:,3]*1000,g,F[:,:,:,3]*1000)
    fitR=fit(g,raw[:,:,:,3]*1000,g,F[:,:,:,3]*1000)
    samp=(ct>=g[0])&(ct<=g[-1])
    # Estimate per-joint peak 50 ms mean command rate on a 1 ms sliding grid.
    moving=np.arange(20,round(stop*1000)-50+1)*.001
    vel=abs(interp(ct,c,moving+.05)-interp(ct,c,moving))*fac/.05
    save(tag+'_common.csv','time_s,ref_fb_L_mm,ref_fb_R_mm,ref_fb_L_deg,ref_fb_R_deg,cmd_fb_L_mm,cmd_fb_R_mm,cmd_fb_L_deg,cmd_fb_R_deg,ref_cmd_L_mm,ref_cmd_R_mm,cmd_L3,fb_L3,abs_L2,abs_L3,abs_L5,lift_cmd_mm,pitch_cmd_deg,yaw_cmd_deg',
         np.c_[g,DR,AR,DC,AC,DRc,np.degrees(q[:,5]),np.degrees(obs[:,5]),d[:,[4,5,7]],(q*fac)[:,:3]])
    return dict(label=tag,begin=g[0],end=g[-1],n=len(g),cadence=cadence(ct[samp]),reference_feedback=summarize(g,raw,F),
                reference_command=summarize(g,raw,C),command_feedback=summarize(g,C,F),fit_command=fitC,fit_raw=fitR,
                fit_raw_command=fit(g,raw[:,:,:,3]*1000,g,C[:,:,:,3]*1000),joint_max=d.max(0),joint_peak_s=g[d.argmax(0)],joint_span=np.ptp(q*fac,axis=0),
                joint_max_speed_50ms=vel.max(0),cmd_step_deg=np.degrees(abs(np.diff(c[samp,3:],axis=0))).max(),
                left_j3_cmd_delta=np.degrees(q[-1,5]-q[-21,5]),left_j3_feedback_delta=np.degrees(obs[-1,5]-obs[-21,5]))
if __name__=='__main__':
    (r1,S1),(r2,S2)=trial(0),trial(1)
    va,vb=v5()
    spans=[compare(label,s,6.05) for label,s in [('WBC',S2),('V5A',va),('V5B',vb)]]
    short=[compare(label,s,1.62) for label,s in [('early_W1',S1),('early_W2',S2),('early_V5A',va),('early_V5B',vb)]]
    result=dict(trials=[r1,r2],matched=spans,early=short)
    (OUT/'findings.json').write_text(json.dumps(result,default=lambda x:x.tolist(),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    (OUT/'sources.sha256').write_text(''.join(digest(p)+'  '+str(p.relative_to(ROOT))+'\n' for p in paths))
    for r in [r1,r2]:
        print(r['run'],r['n'],r['last_t'],r['last_sent'],r['pct'],r['obs']['n'],r['cmd']['hz'],r['bad'],r['min_feedback_gap_mm'],r['prev_200'],r['fb_age_fit_l3']['ms'])
    for r in spans:
        print(r['label'],r['cadence']['pct10'],r['cadence']['gap']['p99'],r['cadence']['gap']['max'])
        for name in ('reference_feedback','reference_command','command_feedback'):
            print(name,*[np.round(r[name][u][k],3) for u in ['mm','deg'] for k in ['mean','p95','max']])
        print('fit',r['fit_command']['ms'],r['fit_raw']['ms'],r['fit_raw']['shifted'])
        print('joints',r['joint_max'][:10].round(2))
