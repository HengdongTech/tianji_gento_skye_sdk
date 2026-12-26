"""Read saved logs only. Run with .venv/bin/python -B work/orin_wbc/ep71_1x_comparison/analyze.py"""
from pathlib import Path
import csv, hashlib, json, sys
import h5py
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
DATA = OUT / 'data'
W = DATA / 'trial._q14jw69'
BAG = next(ROOT.glob('Gento*/02_*/*/bag_wbrt_sdk_1_0.db3'))
sys.path[:0] = [str(ROOT / 'wbc_alg'), str(ROOT / 'sim')]
from robot import Robot
from bag_test import read

rob = Robot()
fac = np.r_[1000, np.full(16,180 / np.pi)]
names = ['lift','pitch','yaw'] + [f'J{i}_{a}' for a in 'LR' for i in range(1,8)]
def fk(q):
    return np.stack([rob.kinematics(u)[0][:,:3,:] for u in q])
def err(P,Q):
    R = P[:,:,:,:3] @ Q[:,:,:,:3].transpose(0,1,3,2)
    return (np.linalg.norm(P[:,:,:,3]-Q[:,:,:,3],axis=2)*1e3,
            np.degrees(Rotation.from_matrix(R.reshape(-1,3,3)).magnitude()).reshape(-1,2))
def stats(x):
    x = np.asarray(x)
    return dict(mean=x.mean(0), rms=np.sqrt((x*x).mean(0)), p50=np.median(x,axis=0),
                p95=np.percentile(x,95,axis=0),p99=np.percentile(x,99,axis=0),max=x.max(0))
def errors(P,Q):
    d,a=err(P,Q)
    return dict(mm=stats(d),deg=stats(a))
def interp(t,q,s):
    z = q.reshape(len(q),-1)
    return np.column_stack([np.interp(s,t,v) for v in z.T]).reshape(len(s),*q.shape[1:])
def poses(t,p,s):
    out=interp(t,p,s)
    for a in range(2):
        out[:,a,:,:3]=Slerp(t,Rotation.from_matrix(p[:,a,:,:3]))(np.clip(s,t[0],t[-1])).as_matrix()
    return out
def source(path,wbc=False):
    with h5py.File(path) as h:
        a = h['states/values' if wbc else 'action'][:].astype(float)
        t = h['states/timestamp_ns' if wbc else 'timestamps/action_ns'][:]
        if wbc:
            assert h.attrs['source_start_index']==497 and len(a)==1167
            raw=ROOT/'work/wbc_22701ff/raw_episode_000071.hdf5'
            if raw.exists():
                assert h.attrs['source_sha256']==hashlib.sha256(raw.read_bytes()).hexdigest()
                with h5py.File(raw) as f:
                    assert np.array_equal(t,f['states/timestamp_ns'][497:]) and np.array_equal(a,f['states/values'][497:])
    assert np.all(np.diff(t)>0)
    q=a[:,np.r_[16,18,17,0:7,8:15]]
    return (t-t[0])*1e-9,q,fk(q)
def fit(t,x,s,y):
    """Fixed time shift, same overlap at every lag; first/second-half sensitivity."""
    sel=(s>=t[0]+.35)&(s<=t[-1])
    ss=s[sel]
    yy=y[sel]
    n=len(ss)//2
    cost=[]
    for ms in range(351):
        e=np.sum((interp(t,x,ss-ms/1000)-yy)**2,axis=-1)
        cost.append([e.mean(0),e[:n].mean(0),e[n:].mean(0)])
    r=np.sqrt(cost)
    bi=r.argmin(0)
    holdout=np.take_along_axis(r[:,2],np.expand_dims(bi[1],0),axis=0)[0]
    return dict(ms=bi[0],unaligned=r[0,0],shifted=r[:,0].min(0),halves=bi[1:],
                second_half_raw=r[0,2],second_half_with_first_fit=holdout)
def cadence(t):
    d=np.diff(t)*1e3
    return dict(n=len(t),dur=t[-1]-t[0],hz=1000/d.mean(),gap=stats(d),ge10=(d>=10).sum(),
                pct10=(d>=10).mean()*100,peak_at=t[d.argmax()+1])
def speed(t,P,s):
    a,b=np.maximum(t[0],s-.025),np.minimum(t[-1],s+.025)
    return np.linalg.norm(interp(t,P[:,:,:,3],b)-interp(t,P[:,:,:,3],a),axis=2)*1000/(b-a)[:,None]
def csvout(name,h,z):
    np.savetxt(OUT/name,z,delimiter=',',header=h,comments='',fmt='%.8f')
def common(label,ct,q,s,f,ref):
    rt,rq,R=ref
    C,F=fk(q),fk(f)
    ctF=poses(ct,C,s)
    refF=poses(rt,R,s)
    de,ae=err(ctF,F)
    dr,ar=err(refF,F)
    v=speed(ct,C,s)
    fitcmd=fit(ct,C[:,:,:,3]*1000,s,F[:,:,:,3]*1000)
    fitref=fit(rt,R[:,:,:,3]*1000,s,F[:,:,:,3]*1000)
    step=np.abs(np.diff(q,axis=0))*fac
    actual=interp(ct,q,s)
    groups={}
    for k,j in dict(lift=slice(0,1),waist=slice(1,3),left=slice(3,10),right=slice(10,17)).items():
        groups[k]=fit(ct,(q*fac)[:,j],s,(f*fac)[:,j])
    bins={}
    for lo,hi in [(0,50),(50,100),(100,200),(200,300),(300,400),(400,1e4)]:
        m=(v>=lo)&(v<hi)
        bins[str(lo)]={'n':m.sum(),'mean':de[m].mean() if m.any() else None,'p95':np.percentile(de[m],95) if m.any() else None}
    # Reconstruct actual shape by shifting each joint group on the command history.
    lagq=np.repeat([g['ms'] for g in groups.values()],[1,2,7,7])
    pred=np.column_stack([np.interp(s-ms/1000,ct,u) for ms,u in zip(lagq,q.T)])
    df,af=err(fk(pred),F)
    csvout(label+'.csv','time_s,cmd_fb_L_mm,cmd_fb_R_mm,cmd_fb_L_deg,cmd_fb_R_deg,raw_fb_L_mm,raw_fb_R_mm,raw_fb_L_deg,raw_fb_R_deg,cmd_v_L_mm_s,cmd_v_R_mm_s,bygroup_L_mm,bygroup_R_mm,lift_mm,pitch_deg,yaw_deg',
           np.c_[s,de,ae,dr,ar,v,df,(f*fac)[:,:3]])
    return dict(label=label,source_n=len(rt),source_s=rt[-1],cmd=cadence(ct),obs=cadence(s),bins=bins,
        cmd_fb=errors(ctF,F),raw_fb=errors(refF,F),raw_cmd=errors(poses(rt,R,ct),C),
        cmd_fit=fitcmd,raw_fit=fitref,raw_cmd_fit=fit(rt,R[:,:,:,3]*1000,ct,C[:,:,:,3]*1000),
        group_fit=groups,group_resid=stats(df[s>=.36]),peak_time_cmd=s[de.argmax(0)],peak_time_raw=s[dr.argmax(0)],
        arm_step=stats(step[:,3:].max(1)),speed=stats(v),span_cmd=np.ptp(q*fac,axis=0),span_fb=np.ptp(f*fac,axis=0),
        excursion_max=err(F,F[:1])[0].max(0),mae_axis=np.abs(actual-f).mean(0)*fac,peak_axis=np.abs(actual-f).max(0)*fac,
        ref_end_mm=dr[-1],ref_end_deg=ar[-1])
def wbc():
    meta=dict(r.split('=',1) for r in (W/'live.csv.result.txt').read_text().splitlines())
    x=np.loadtxt(W/'live.csv',skiprows=1,delimiter=',')
    with (W/'live.csv').open() as h: stamps=np.array([int(r['stamp_ns']) for r in csv.DictReader(h)])
    assert np.all(np.diff(stamps)>=0) and np.all(np.diff(x[:,1])>0)
    assert int(meta['samples'])==len(x) and meta['speed']=='1' and meta['reason']=='completed'
    i,j=[np.argmin(abs(x[:,0]-float(meta[k]))) for k in ['playback_start_s','final_target_s']]
    assert 0<i<j<len(x)-1
    m=np.arange(i,j+1)
    z=x[m]
    first=np.flatnonzero(np.r_[True,np.diff(stamps)>0])
    u=first[(first>=i)&(first<=j)]
    rt,rq,R=ref=source(W/'episode71_aligned.hdf5',True)
    origin=x[i,0]
    obs=x[u,0]-origin
    t=z[:,0]-origin
    sent=z[:,1]-origin
    q=z[:,8:25]
    f=z[:,25:42]
    C,F=fk(q),fk(f)
    T=z[:,-24:].reshape(-1,2,3,4)
    result=common('WBC',sent,q,obs,x[u,25:42],ref)
    B=poses(rt,R,t)
    pre=x[m-1,8:25]
    delta=abs(f-pre)*fac
    dt,at=err(F,T)
    dp,ap=err(F,x[m-1,-24:].reshape(-1,2,3,4))
    dc,ac=err(C,T)
    df,af=err(T,B)
    over=((dp>20)|(ap>4)).any(1)
    h=np.abs(z[:,44:46]-x[m-1,42:44])*180/np.pi
    gaps=np.diff(x[:,1])*1000
    calc=x[x[:,2]!=8]
    slow=[]
    for row in np.flatnonzero((x[:,3]>=5)|(x[:,46]>5)|(x[:,6]>=5)|(np.r_[0,gaps]>=10)):
        slow.append([row,x[row,0]-origin,x[row,3],x[row,4],x[row,5],x[row,46],x[row,6],gaps[row-1],x[row-1,1]-origin,x[row,1]-origin])
    csvout('events.csv','index,playback_s,step_ms,cpu_ms,work_ms,pre_wait_late_ms,wake_late_ms,gap_ms,previous_sent_s,sent_s',slow)
    csvout('tracking.csv','time_s,filtered_fb_L_mm,filtered_fb_R_mm,filtered_fb_L_deg,filtered_fb_R_deg,filtered_cmd_L_mm,filtered_cmd_R_mm,raw_filtered_L_mm,raw_filtered_R_mm,lift_dev_mm,angle_dev_deg,send_gap_ms,step_ms,cpu_ms,flags',
        np.c_[t,dt,at,dc,df,delta[:,0],delta[:,1:].max(1),gaps[m-1],z[:,3],z[:,4],z[:,2]])
    assert np.all(z[:,2]==0)
    assert int(meta['missed_ticks'])==(x[:,46]>5).sum() and int(meta['wake_late_ticks'])==(x[:,6]>=5).sum()
    assert np.isclose(gaps.max(),float(meta['send_gap_max_ms'])) and np.isclose(calc[:,3].max(),float(meta['step_max_ms']))
    assert abs(t[-1]-rt[-1])<.06 and np.all(delta.max(0)<np.r_[20,np.full(16,10)]) and h.max()<10
    # Freeze one chain at its command and substitute feedback in the other.
    # This illustrates kinematic sensitivity. The Euclidean norms do not add.
    idx=dt[:,1].argmax()
    v,o=q[idx],f[idx]
    combos=[np.r_[o[:3],v[3:]],np.r_[v[:3],o[3:]],o]
    delta_mm=(C[idx,1,:,3]-fk(combos)[:,1,:,3])*1000
    a=abs(t-t[idx])<=.2
    peak=dict(t=t[idx],delta_cmd_fb_xyz=delta_mm,body_arm_all_norm=np.linalg.norm(delta_mm,axis=1),
              gap_in_400ms=gaps[m[a]-1].max(),step_in_400ms=z[a,3].max(),solve_mm_in_400ms=dc[a].max())
    delay=result["cmd_fit"]
    # Additional evidence on the right Y axis and common movement of the two hands.
    fs=fk(x[u,25:42])
    cobs=poses(sent,C,obs)
    robs=poses(rt,R,obs)
    yf=interp(sent,C[:,1,:,3],obs-delay['ms'][1]/1000)
    span=lambda p:np.linalg.norm(p[:,0,:,3]-p[:,1,:,3],axis=1)*1e3
    csvout('right.csv','time_s,ref_y_mm,cmd_y_mm,observed_y_mm,delayed_cmd_y_mm,ref_span,cmd_span,obs_span',
           np.c_[obs,np.c_[robs[:,1,1,3],cobs[:,1,1,3],fs[:,1,1,3],yf[:,1]]*1000,span(robs),span(cobs),span(fs)])
    result.update(cpp_step_p99_ms=np.percentile(calc[:,3],99,method="lower"),peak=peak,span_error_cmd_fb=stats(abs(span(cobs)-span(fs))),span_error_raw_fb=stats(abs(span(robs)-span(fs))),meta=meta,first_row=i,last_row=j,t_play=t[-1],last_sent=x[-1,1],full=cadence(x[:,1]),step=stats(calc[:,3]),
        cpu=stats(calc[:,4]),step_play=stats(z[:,3]),ge5step=int((calc[:,3]>=5).sum()),late_play=(z[:,6]>=5).sum(),
        slow=slow,axis_max=delta.max(0),axis_peak_s=t[delta.argmax(0)],head_max=h.max(),filter_cmd=errors(T,C),
        filter_fb=errors(T,F),raw_filter=errors(B,T),filter_peak_s=t[dt.argmax(0)],filter_fit=fit(rt,R[:,:,:,3]*1000,t,T[:,:,:,3]*1000),
        first_over=t[np.argmax(over)] if over.any() else None,old_over_pct=100*over.mean(),
        feedback_end=errors(fk(x[-1:,25:42]),R[-1:]),end_hold_s=x[-1,0]-x[j,0],
        active_end=errors(F[-1:],R[-1:]),feedback_stamps=cadence((stamps[u]-stamps[u[0]])*1e-9),
        peak_joint=names[1+delta[:,1:].max(0).argmax()],arm_peak_index=np.argmax(delta[:,1:].max(1)),filter_99_over1=np.mean((dc>1)|(ac>.5),0),
        whole_max=errors(fk(x[:,25:42]),x[:,-24:].reshape(-1,2,3,4))['mm']['max'])
    return result
def v5():
    ref=source(next(DATA.glob('*.hdf5')))
    z=np.load(next(DATA.glob('*.npz')))
    q0=np.c_[z['body'],z['q'].reshape(-1,14)]/fac
    assert np.allclose(np.c_[z['recorded_body'],z['recorded_q'].reshape(-1,14)]/fac,ref[1])
    runs=[]
    for k,(t,q,s,f) in enumerate(read(BAG)):
        # Each interval is 1/30 s and rounded to seven interpolation ticks.
        n=round(200/30)*(len(q0)-1)+1
        start=len(t)-n
        deviation=abs(q[start::7]-q0)*fac
        # V5 bounds the published increment after IK. Reconstruct the arm commands
        # from the solved keyframes rather than equating the two histories.
        u=q[start,3:].copy()
        pred=[u.copy()]
        for a,b in zip(q0[:-1,3:],q0[1:,3:]):
            for j in range(1,8):
                u+=np.clip(a+(b-a)*(j/7)-u,-.05/7,.05/7)
                pred.append(u.copy())
        match=np.degrees(abs(np.array(pred)-q[start:,3:])).max()
        assert match<.002 and deviation[:,:3].max()<.001 and t[start]-t[start-1]>.03
        keyerr=err(fk(q[start::7]),fk(q0))
        d=abs(np.diff(q[start:,3:],axis=0))
        csvout(['clip_a.csv','clip_b.csv'][k],'frame,ref_s,cmd_s,ik_J5L_deg,published_J5L_deg,left_d_mm,left_rot_deg',
               np.c_[np.arange(len(q0)),ref[0],t[start::7]-t[start],np.degrees(q0[:,7]),np.degrees(q[start::7,7]),keyerr[0][:,0],keyerr[1][:,0]])
        st=t[start]
        use=(s>=st)&(s<=t[-1])
        r=common(['V5a','V5b'][k],t[start:]-st,q[start:],s[use]-st,f[use],ref)
        r.update(cut=start,reconstructed_peak_deg=match,key_joint_peak=deviation.max(),key_index=np.unravel_index(deviation.argmax(),deviation.shape),
                 key_mm_max=keyerr[0].max(0),key_angle_max=keyerr[1].max(0),limited_ticks=np.any(np.isclose(d,.05/7,rtol=0,atol=1e-9),axis=1).sum(),solve=stats(z['ik_ms']),fail=z['fail'].sum(),
                 held=z['held_body'].sum(),arm_key_peak=z['arm_step'].max(0),ik_pos_max=z['pos_err'].max())
        runs.append(r)
    assert len(runs)==2
    return runs
if __name__=='__main__':
    results=[wbc(),*v5()]
    def convert(x):return x.tolist()
    (OUT/'metrics.json').write_text(json.dumps(results,default=convert,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    files=[BAG,ROOT/'wbc_alg/urdf/Gento_Skye_wbc.urdf',*sorted(p for p in DATA.rglob('*') if p.is_file())]
    (OUT/'sources.sha256').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+str(p.relative_to(ROOT))+'\n' for p in files))
