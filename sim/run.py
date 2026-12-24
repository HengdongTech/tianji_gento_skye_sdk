"""Run both pinned dry-run solvers and simulate their outputs."""
import argparse
import json
import sys

import mujoco as mj
import numpy as np

from model import NAMES, build
from solve import OUT, SCRIPTS, demo, solve

sys.path.insert(0, str(SCRIPTS))
from replay_collected_hdf5 import load_actions, playback_deadlines


def joints(body, arms):
    return np.column_stack((body[:, 0]/1000, np.radians(body[:, 1:]),
                            np.radians(arms.reshape(-1, 14))))


def pose(d):
    return np.array([np.r_[d.body('TCP_Link_'+s).xpos, d.body('TCP_Link_'+s).xmat]
                     for s in 'LR'])


def metrics(target, actual):
    mm = np.linalg.norm(target[:, :, :3]-actual[:, :, :3], axis=2)*1000
    trace = (target[:, :, 3:]*actual[:, :, 3:]).sum(axis=2)
    deg = np.degrees(np.arccos(np.clip((trace-1)/2, -1, 1)))
    return {k: v.round(4).tolist() for k, v in
            [('mean_mm', mm.mean(0)), ('peak_mm', mm.max(0)), ('mean_deg', deg.mean(0))]}


def simulate(m, log, t, mode):
    ref = joints(log['recorded_body'], log['recorded_q'])
    raw = joints(log['body'], log['q'])
    if len(raw) != len(t) or not np.isfinite(raw).all():
        raise ValueError('Incomplete or invalid IK log')
    idx = [m.joint(n).qposadr[0] for n in NAMES]
    d = mj.MjData(m)
    fk = mj.MjData(m)

    def forward(q):
        fk.qpos[idx] = q
        mj.mj_forward(m, fk)
        return pose(fk)

    d.qpos[idx] = cmd = ref[0].copy()
    limit = np.r_[.01, np.full(16, .12)]
    history = []
    for i, end in enumerate(t):
        if i:
            start = t[i-1]
            count = max(1, round((end-start)*200))
            for k in range(1, count+1):
                goal = raw[i-1] + (raw[i]-raw[i-1])*k/count
                cmd += np.clip(goal-cmd, -limit/count, limit/count)
                d.ctrl[:] = cmd
                deadline = start + (end-start)*k/count
                steps = round((deadline-d.time)/m.opt.timestep)
                if steps > 0:
                    mj.mj_step(m, d, nstep=steps)
        else:
            cmd += np.clip(raw[0]-cmd, -limit, limit)
        mj.mj_forward(m, d)
        if d.warning.number.any() or not np.isfinite(d.qpos).all():
            raise RuntimeError(f'Unstable at frame {i}')
        history.append((d.qpos.copy(), cmd.copy(), pose(d)))
    qpos, ctrl, actual = map(np.array, zip(*history))
    target = np.array([forward(q) for q in ref])
    np.savez(OUT/f'{mode}_sim.npz', t=t, qpos=qpos, ctrl=ctrl, target=target, actual=actual)
    fail = log['fail'].reshape(len(t), -1) != 0
    return dict(frames=len(t), failed_frames=int(fail.any(1).sum()),
                failure_counts=fail.sum(0).tolist(), sdk_peak_mm=float(log['pos_err'].max()),
                raw=metrics(target, np.array([forward(q) for q in raw])),
                command=metrics(target, np.array([forward(q) for q in ctrl])),
                simulation=metrics(target, actual))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('episode', nargs='?')
    parser.add_argument('--rate', type=float, default=0)
    args = parser.parse_args()
    path = args.episode or demo()
    actions, stamps, _ = load_actions(path)
    t = playback_deadlines(stamps, 1, args.rate)
    if len(t)<2 or np.any(np.diff(t)<.001) or not np.isfinite(actions).all():
        parser.error('Need finite data and increasing timestamps >=1 ms apart, or specify --rate 30')
    m = build()
    results = {mode: simulate(m, solve(path, mode), t, mode) for mode in ('sdk', 'v5')}
    report = json.dumps(results, indent=2)
    (OUT/'report.json').write_text(report+'\n')
    print(report)


if __name__ == '__main__':
    main()
