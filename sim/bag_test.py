"""Compare recorded commands replayed in MuJoCo against ROS 2 joint feedback."""
import argparse
import json
import sqlite3
import struct
from pathlib import Path

import mujoco as mj
import numpy as np

from model import NAMES, build
from solve import IK, OUT


def read(path):
    # Fixed little-endian CDR layouts of the two 20261221 bags only.
    with sqlite3.connect(path.as_uri()+'?mode=ro&immutable=1', uri=True) as db:
        def topic(name, size, start, count):
            rows = []
            for x, in db.execute('select data from messages join topics on topic_id=topics.id where name=?', (name,)):
                if len(x)!=size or x[:4]!=b'\x00\x01\x00\x00' or x[12:17]!=b'\x01\0\0\0\0':
                    raise ValueError('Unexpected CDR layout')
                if size==828 and (struct.unpack_from('<I',x,348)[0]!=19 or b'Joint1_L' not in x):
                    raise ValueError('Unexpected feedback format')
                sec, ns = struct.unpack_from('<iI', x, 4)
                rows.append((sec*10**9+ns, np.frombuffer(x,'<f8',count,start)))
            rows.sort(key=lambda r:r[0])
            stamp, q = map(np.array,zip(*rows))
            if (np.diff(stamp)<=0).any() or not np.isfinite(q).all():
                raise ValueError(name)
            return stamp,q

        ts, state = topic('/tj/joint_states',828,356,17)
        state = state[:, np.r_[14:17,0:14]]
        cmds = [topic('/tj/control/user/joint_cmd_'+s, 68 if s=='body' else 76,20,n)
                for s,n in [('body',3),('A',7),('B',7)]]
    stamp = np.intersect1d(cmds[0][0], np.intersect1d(cmds[1][0],cmds[2][0]))
    cmd = np.column_stack([q[t.searchsorted(stamp)] for t,q in cmds])
    for ix in np.split(np.arange(len(stamp)), np.flatnonzero(np.diff(stamp)>500_000_000)+1):
        t = (stamp[ix]-stamp[ix[0]])*1e-9
        s = (ts-stamp[ix[0]])*1e-9
        mask = (s>=0)&(s<=t[-1])
        if np.diff(s[mask]).max()>.05:
            raise ValueError('Feedback gap')
        yield t,cmd[ix],s[mask],state[mask]


def simulate(m, run, lag):
    t,cmd,s,state = run
    d = mj.MjData(m)
    idx = [m.joint(n).qposadr[0] for n in NAMES]
    d.qpos[idx] = state[0]
    step = m.opt.timestep
    times = np.arange(0,t[-1]+step,step)
    which = np.maximum(0, np.searchsorted(t,times[:,None]-lag/1000, side='right')-1)
    inputs = cmd[which,np.arange(17)]
    result = np.empty_like(inputs)
    for i, u in enumerate(inputs):
        result[i] = d.qpos[idx]
        d.ctrl[:] = u
        mj.mj_step(m,d)
    if d.warning.number.any() or not np.isfinite(result).all():
        raise RuntimeError('Unstable simulation')
    return result


def score(m, run, lag, name):
    t,cmd,s,state = run
    sim = simulate(m,run,lag)
    actual = sim[np.rint(s/m.opt.timestep).astype(int)]
    d = mj.MjData(m)
    idx = [m.joint(n).qposadr[0] for n in NAMES]
    def fk(q):
        d.qpos[idx] = q
        mj.mj_forward(m,d)
        return np.array([d.body('TCP_Link_'+side).xpos for side in 'LR'])
    delta = np.array([fk(x)-fk(y) for x,y in zip(actual,state)])
    mm = np.linalg.norm(delta,axis=2)*1000
    np.savez(OUT/'bags'/f'{name}.npz', t=s, measured=state, simulated=actual, tcp_error_mm=mm)
    return dict(mean_mm=mm.mean(0).round(2).tolist(), p95_mm=np.percentile(mm,95,axis=0).round(2).tolist())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('folder',nargs='?',type=Path,default=IK/'remote/Gento全身逆解真机轨迹_20261221')
    root = parser.parse_args().folder.resolve()
    runs = {}
    for prefix, bag in [('v5','bag_wbrt_sdk_1'),('sdk','bag_sdkdefault_1')]:
        path, = root.rglob(bag+'_0.db3')
        for i,run in enumerate(read(path)):
            runs[f'{prefix}_{i+1}'] = run
    out = OUT/'bags'
    out.mkdir(exist_ok=True)
    m = build()
    train = runs['v5_1']
    t,cmd,s,state = train
    base = simulate(m, train, 0)
    ix = np.rint(s/m.opt.timestep).astype(int)
    # Shift the baseline response to estimate extra lag. Then re-simulate delayed commands.
    mse = np.array([np.mean((base[np.maximum(0,ix-k)]-state)**2,axis=0) for k in range(201)])
    lag = np.zeros(17,int)
    for group in [slice(0,1),slice(1,3),slice(3,10),slice(10,17)]:
        lag[group] = np.argmin(mse[:,group].mean(1))
    report = dict(delay_ms=dict(zip(NAMES,lag.tolist())))
    print(report,flush=True)
    for key,run in runs.items():
        report[key] = dict(duration_s=run[0][-1], commands=len(run[0]), feedback=len(run[2]),
                           baseline=score(m,run,0,key+'_base'), delayed=score(m,run,lag,key+'_lag'))
        print(key, report[key],flush=True)
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':
    main()
