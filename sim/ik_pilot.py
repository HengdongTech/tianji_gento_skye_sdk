"""Offline Skye IK pilot. No robot connection. Keep reference and delayed FK separate."""
import argparse
import json
from pathlib import Path

import h5py
import mujoco as mj
import numpy as np

from live import Solver, config, pack, sdk, v5
from apex_urdf import ROOT, SDK, SECTIONS
from run import pose
from solve import OUT as SIM_OUT, demo
from sweep import response


OUT = SIM_OUT / 'apex'
NAMES = ['waist_joint_1', 'waist_joint_2', 'waist_joint_3'] + [
    f'Joint{i}_{side}' for side in 'LR' for i in range(1, 8)]
VMAX = np.array([SDK.getfloat(SECTIONS[n], 'VelMax') *
                 (0.001 if n == 'waist_joint_1' else np.pi / 180) for n in NAMES])


def load(path):
    with h5py.File(path) as f:
        a = f['action'][:]
        ns = f['timestamps/action_ns'][:]
    t = (ns - ns[0]) * 1e-9
    assert len(a) == len(t) and np.all(np.diff(t) >= .001)
    b = sdk.action_to_body(a)
    q = np.degrees(np.stack([a[:, :7], a[:, 8:15]], axis=1))
    kin = sdk.SdkKin(config(sdk, path))
    targets = np.array([kin.hands(body, *arms) for body, arms in zip(b, q)])
    return t, b[0], q[0], targets


def solve(path, data, module, gains):
    t, b, q, tcp = data
    args = config(module, path)
    args.sdk_k_body = gains
    s = Solver(module, args, b.copy(), q.copy(), tcp[0])
    goals, flags = [], []
    try:
        for target in tcp:
            fail, held, missing = s.step(target)
            goals.append(pack(s.b, s.q))
            flags.append([any(fail), held, missing])
    finally:
        s.worker.close()
        s.worker.proc.join()
    return np.array(goals), np.array(flags), s.worker.timeouts


def audit(m, idx, goals, initial, t):
    # Apply V5 criteria to the raw output of either solver for comparison only.
    arm = np.degrees(goals[:, 3:].reshape(-1, 2, 7))
    lo, hi = np.degrees(m.jnt_range[idx[3:]].reshape(2, 7, 2)).transpose(2, 0, 1)
    lo[:, 5], hi[:, 5] = -58., 58.
    margin = np.minimum(hi-arm, arm-lo).min(2)
    wrist = 110.5 - abs(arm[:, :, 6]) - 1.025*abs(arm[:, :, 5])
    margins = np.minimum(margin, wrist).min(1)
    body = goals[:, :3] * [1000, 180/np.pi, 180/np.pi]
    excess = np.maximum(0, np.maximum([430, -50, -24]-body, body-[665, 0, 24]))
    box = excess > 1e-8
    jump = abs(np.diff(body, axis=0)) > np.array([3, 1.5, 1.5])+1e-8
    ratio = abs(np.diff(np.vstack([initial, goals[:-1]]), axis=0))/(np.diff(t)[:,None]*VMAX)
    return dict(b1=int(box.any(1).sum()), b1_peak=excess.max(0).tolist(),
                b1_by_axis=box.sum(0).tolist(), b2=int(jump.any(1).sum()),
                h5=int((margins < 1.5-1e-8).sum()), min_margin_deg=float(margins.min()),
                margin_lt_5=int((margins<5).sum()),
                over_speed_intervals=int((ratio>1+1e-8).any(1).sum()))


def replay(m, idx, t, initial, goals, delays):
    # A sample at t[i] can affect only subsequent states. Same E1 as sweep.py.
    u = initial.copy()
    stamps, controls, endpoints = [], [initial], [initial]
    for i, dt in enumerate(np.diff(t)):
        n = max(1, round(dt*200))
        cap = np.minimum(np.r_[.01, np.full(16, .12)], VMAX * dt)
        du = np.clip(goals[i]-u, -cap, cap)/n
        for k in range(n):
            stamps.append((t[i]+k*dt/n)*1000)
            u = u+du
            controls.append(u)
        endpoints.append(u)
    arrival = np.asarray(stamps)[:, None]
    if delays is not None:
        comm, residual = delays
        arrival = arrival + residual + comm[np.arange(len(stamps)) % len(comm)]
    else:
        arrival = np.broadcast_to(arrival, (len(stamps), 17))
    arrival = np.maximum.accumulate(arrival, axis=0)
    steps = np.rint(t*1000).astype(int)
    clock = np.arange(steps[-1])
    controls = np.array(controls)
    inputs = np.column_stack([controls[np.searchsorted(a, clock, 'right'), j]
                              for j, a in enumerate(arrival.T)])
    d = mj.MjData(m)
    d.qpos[idx] = initial
    result = [initial]
    for start, end in zip(steps, steps[1:]):
        for ctrl in inputs[start:end]:
            d.ctrl[:] = ctrl
            mj.mj_step(m, d)
        result.append(d.qpos[idx])
    if d.warning.number.any() or not np.isfinite(result).all():
        raise ValueError('Unstable replay')
    return result, endpoints


def score(m, idx, joints, target):
    d = mj.MjData(m)
    actual = []
    for q in joints:
        d.qpos[idx] = q
        mj.mj_kinematics(m, d)
        actual.append(pose(d))
    p = np.array(actual)
    delta = 1000*p[:, :, :3]-[180.48, 0, 362.13]-target[:, :, :3, 3]
    mm = np.linalg.norm(delta, axis=-1)
    tr = (p[:, :, 3:].reshape(-1, 2, 3, 3)*target[:, :, :3, :3]).sum((2, 3))
    deg = np.degrees(np.arccos(np.clip((tr-1)/2, -1, 1)))
    return dict(mean_mm=float(mm.mean()), worst_hand_p95_mm=float(np.percentile(mm.max(1), 95)),
                peak_mm=float(mm.max()), worst_hand_p95_deg=float(np.percentile(deg.max(1), 95)),
                peak_deg=float(deg.max()), outside_fk=int(((mm>1)|(deg>.5)).any(1).sum()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episodes', type=Path, nargs='*')
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    m = mj.MjModel.from_xml_path(str(ROOT/'sim/apex_pilot.xml'))
    idx = [m.joint(n).qposadr[0] for n in NAMES]
    delays = response(ROOT/'Gento全身逆解真机轨迹_20261221',
                      ROOT/'docs/mujoco/apex_bags.json', NAMES)
    results = []
    for path in args.episodes or [demo()]:
        data = load(path)
        t, b, q, tcp = data
        for module in (sdk, v5):
            for gains in ([10, 10, 10], [1, 1, 1], [.5, 3, 1], [.5, 2, 2]):
                goal, flags, timeouts = solve(path, data, module, gains)
                fail, held, missing = flags.sum(0).tolist()
                row = dict(source=path.name, frames=len(t), solver='sdk' if module is sdk else 'v5',
                           gains=gains, failures=fail, held=held, missing=missing, timeouts=timeouts,
                           peak_arm_step_deg=float(np.degrees(np.abs(np.diff(goal[:, 3:], axis=0)).max())),
                           audit=audit(m, idx, goal, pack(b, q), t), raw=score(m, idx, goal, tcp))
                cases = [('servo', None), ('delayed', delays)]
                if not fail and module is v5:
                    for group, axes in [('body_only', slice(0, 3)), ('arms_only', slice(3, 17))]:
                        mask = np.zeros(17)
                        mask[axes] = 1
                        cases.append((group, tuple(x*mask for x in delays)))
                for key, delay in cases:
                    feedback, command = replay(m, idx, t, pack(b, q), goal, delay)
                    if key == 'servo':
                        row['command'] = score(m, idx, command, tcp)
                    row[key] = score(m, idx, feedback, tcp)
                results.append(row)
                print(path.name, row['solver'], gains, fail, held, missing, timeouts,
                      *[round(row[k]['worst_hand_p95_mm'], 3) for k in ('raw','servo','delayed')],
                      flush=True)
    (OUT/'ik_pilot.json').write_text(json.dumps(results, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
