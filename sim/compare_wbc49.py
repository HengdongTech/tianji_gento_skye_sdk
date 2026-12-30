"""Offline only. Compare V5 and C++ WBC on the Home-aligned 1045/49 episode."""
import csv
import inspect
import io
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import ik_pilot as p
from live import read

ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'wbc_alg/cpp/build'
DOCS=ROOT/'docs'


def run_wbc(out, name, opts):
    path=out/(name+'.csv')
    res=subprocess.run([BUILD/'wbc_replay',out/'aligned.hdf5','--model',BUILD/'models',
                        '--fixed','--speed','1','--collision',*opts,'--log',path],
                       capture_output=True,text=True)
    log=res.stdout+res.stderr
    (out/(name+'.txt')).write_text(log)
    print(log,flush=True)
    res.check_returncode()
    assert 'reason=completed' in log
    start=float(re.search(r'playback_start_s=([\d.]+)',log)[1])
    data=np.loadtxt(path,delimiter=',',skiprows=1)
    assert np.isfinite(data).all()
    # Feed the exact logged filtered targets back through the solver, then
    # check the command series before attributing events to timestamps.
    x=data[(data[:,2]!=8)&(data[:,2]!=4)]
    poses=np.tile(np.eye(4),(len(x),2,1,1))
    poses[:,:,:3]=x[:,-24:].reshape(-1,2,3,4)
    inp=io.StringIO()
    print(len(x),1,file=inp)
    np.savetxt(inp,data[0,8:25],fmt='%.17g')
    targets=poses.reshape(len(x),32)
    np.savetxt(inp,np.column_stack((targets,targets[np.maximum(0,np.arange(len(x))-1)])),fmt='%.17g')
    reply=subprocess.run([BUILD/'solver_probe',BUILD/'models'],input=inp.getvalue(),
                         text=True,capture_output=True,check=True)
    probe=np.loadtxt(io.StringIO(reply.stdout))
    err=np.max(abs(probe[:,:17]-x[:,8:25]))
    print(name,'probe max joint difference',err,probe[-1,34:])
    assert err<1e-8
    counts=np.diff(probe[:,34:].astype(int),axis=0,prepend=np.zeros((1,5),int))
    events=[]
    for i in np.flatnonzero(counts[:,[0,1,2,4]].any(axis=1)):
        events.append([name,round(x[i,0]-start,6),*counts[i].tolist()])
    print(events)
    playback=x[x[:,0]>=start]
    return playback[:,0]-start,playback[:,8:25],events


def simulate(m,idx,initial,commands,ticks,t,delay):
    # Same zero-order hold, 1 ms engine clock and delay samples as ik_pilot.replay.
    # WBC is already velocity/acceleration limited at 200 Hz, so apply it once.
    arrival=np.broadcast_to(np.rint(1000*ticks)[:,None],commands.shape)
    if delay is not None:
        comm,residual=delay
        arrival=arrival+residual+comm[np.arange(len(commands))%len(comm)]
    arrival=np.maximum.accumulate(arrival,axis=0)
    steps=np.rint(t*1000).astype(int)
    clock=np.arange(steps[-1])
    controls=np.vstack([initial,commands])
    u=np.column_stack([controls[np.searchsorted(a,clock,'right'),j] for j,a in enumerate(arrival.T)])
    d=p.mj.MjData(m)
    d.qpos[idx]=initial
    result=[initial]
    for i,j in zip(steps,steps[1:]):
        for target in u[i:j]:
            d.ctrl[:]=target
            p.mj.mj_step(m,d)
        result.append(d.qpos[idx])
    assert not d.warning.number.any() and np.isfinite(result).all()
    return np.array(result)


def compare(path,out):
    ns,_,body,arms,tcp=read(path)
    with p.h5py.File(path) as f,p.h5py.File(out/'aligned.hdf5','x') as g:
        a=int(np.argmin(abs(ns.astype('int64')-int(f['actions/timestamp_ns'][0]))))
        assert a==480 and len(ns)-a==2526 and path.parent.name=='MoveFlipParcelHandToHand_20261103_1045'
        for key in ('states/values','states/timestamp_ns'):
            g[key]=f[key][a:]
    t=(ns[a:]-ns[a])*1e-9
    tcp=tcp[a:]
    initial=p.pack(body[a],arms[a])
    m=p.mj.MjModel.from_xml_path(str(p.ROOT/'sim/apex_pilot.xml'))
    idx=[m.joint(n).qposadr[0] for n in p.NAMES]
    # The alg-wbc checkout defaults to the legacy bag. Pin the Apex calibration.
    if 'report' in inspect.signature(p.response).parameters:
        delays=p.response(report=p.OUT/'bags/report.json',names=p.NAMES)
    else:
        delays=p.response()
    assert np.allclose(np.median(delays[0],axis=0)+delays[1],[49,176,176]+[91]*7+[94]*7)
    goal,flags,to=p.solve(path,(t,body[a],arms[a],tcp),p.v5,[1,1,1])
    fail=flags[:,0].astype(bool)
    assert np.array_equal(np.flatnonzero(fail)+a,np.arange(2204,2280)) and to==0
    frames={'frame':np.arange(len(t))+a,'seconds':t,'v5_failed':fail.astype(int)}
    rows=[]
    def score(name,qs):
        d=p.mj.MjData(m)
        poses=[]
        for q in qs:
            d.qpos[idx]=q
            p.mj.mj_kinematics(m,d)
            poses.append(p.pose(d))
        poses=np.array(poses)
        mm=np.linalg.norm(1000*poses[:,:,:3]-[180.5,0,351.5]-tcp[:,:,:3,3],axis=2).max(1)
        tr=(poses[:,:,3:].reshape(-1,2,3,3)*tcp[:,:,:3,:3]).sum((2,3))
        deg=np.degrees(np.arccos(np.clip((tr-1)/2,-1,1))).max(1)
        step=np.degrees(abs(np.diff(np.array(qs)[:,3:],axis=0,prepend=initial[None,3:]))).max(1)
        frames[name+'_mm']=mm
        frames[name+'_deg']=deg
        frames[name+'_arm_step_deg']=step
        row=[name,np.percentile(mm,95),mm.max(),np.percentile(deg,95),deg.max(),
             mm[fail].max(),deg[fail].max(),step.max(),step[2857-a]]
        print(name,np.round(row[1:],5),flush=True)
        rows.append(row)
    score('v5_raw',goal)
    for tag,delay in [('servo',None),('delayed',delays)]:
        feedback,command=p.replay(m,idx,t,initial,goal,delay)
        score('v5_'+tag,feedback)
    score('v5_limited',command)
    prev=json.loads(next((p.OUT/'home/aligned').glob('*1045*049*.json')).read_text())
    for tag in ['raw','servo','delayed','command']:
        key='v5_'+('limited' if tag=='command' else tag)+'_mm'
        assert abs(prev[tag]['peak_mm']-frames[key].max())<1e-6
    events=[]
    for name,opts in [('full',['--filter']),('direct',['--source-hz','200']),
                      ('nofilter',[]),('fastfilter',['--source-hz','200','--filter'])]:
        ticks,cmd,ev=run_wbc(out,name,opts)
        events.extend(ev)
        assert ticks[-1]>=t[-1] and np.allclose(np.diff(ticks),.005)
        np.savez_compressed(out/(name+'_joint.npz'),ticks=ticks,cmd=cmd)
        print('max step per 5ms',np.degrees(abs(np.diff(cmd[:,3:],axis=0))).max())
        # Causal command at each original measurement timestamp.
        samples=cmd[np.searchsorted(ticks,t,'right')-1]
        score(name+'_cmd',samples)
        for tag,delay in [('servo',None),('delayed',delays)]:
            score(name+'_'+tag,simulate(m,idx,initial,cmd,ticks,t,delay))
    for name,header,data in [
            ('frames',list(frames),zip(*frames.values())),
            ('events',['config','seconds','fail1','fail2','acc_relaxed','col_active','col_stop'],events),
            ('summary',['mode','p95_mm','peak_mm','p95_deg','peak_deg','v5_failure_window_peak_mm',
                        'v5_failure_window_peak_deg','max_arm_step_deg','frame2857_arm_step_deg'],rows)]:
        with (DOCS/f'WBC49_{name}.csv').open('w',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(header)
            writer.writerows(data)


if __name__=='__main__':
    folder=Path(tempfile.mkdtemp(prefix='wbc49.',dir=p.OUT))
    print(folder,flush=True)
    compare(Path(sys.argv[1]),folder)
