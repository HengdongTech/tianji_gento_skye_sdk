"""Time-paced IK from measured robot states. No hardware output."""
import argparse
import json
import sys
import time
from unittest.mock import patch

import h5py
import mujoco as mj
import numpy as np

from model import NAMES, build
from run import metrics, pose
from solve import IK, OUT, SCRIPTS

sys.path.insert(0, str(SCRIPTS))
import replay_wholebody_ik_sdk_default as sdk
import replay_wholebody_ik_realtime as v5


def config(module, path):
    with patch.object(sys, 'argv', ['live', '--dry-run', '--episode-path', str(path),
                                    '--arm-ini', str(IK/'arm.ini'),
                                    '--sdk-dir', str(IK/'SDK/00040701')]):
        return module.parse_args()


def read(path):
    with h5py.File(path) as f:
        a = f['states/values'][:].astype(float)
        ns = f['states/timestamp_ns'][:]
        names = json.loads(f.attrs['joint_names'])
        units = json.loads(f.attrs['state_units'])
    expected = [f'{s}_joint_{i}' for s in ('left', 'right') for i in range(7)]
    if (names[:7]+names[8:15] != expected or names[16:19] != ['lift','waist_yaw','waist_pitch']
            or units[:7]+units[8:15]+units[16:19] != ['radian']*14+['meter','radian','radian']
            or a.shape != (len(ns), 21) or len(ns)<2 or np.any(np.diff(ns)<1000000)
            or not np.isfinite(a).all()):
        raise ValueError('Check measured state schema, units and timestamps')
    t = (ns-ns[0])*1e-9
    body = sdk.action_to_body(a)
    arms = np.degrees(np.stack([a[:, :7], a[:, 8:15]], axis=1))
    kin = sdk.SdkKin(config(sdk, path))
    tcp = np.array([kin.hands(b, *q) for b, q in zip(body, arms)])
    if not np.isfinite(tcp).all():
        raise ValueError('Invalid FK')
    return ns, t, body, arms, tcp


def pack(b, q):
    return np.r_[b[0]/1000, np.radians(b[1:]), np.radians(np.ravel(q))]


class Solver:
    def __init__(self, module, args, b, q, target, std_body=None):
        self.improved = module is v5
        self.args = args
        self.kin = v5.WholeBody(args) if self.improved else sdk.SdkKin(args)
        self.b = np.clip(b, self.kin.lo, self.kin.hi) if self.improved else b.copy()
        self.q = q.copy()
        self.phi = []
        lens = []
        for i, base in enumerate(self.kin.bases(self.b)):
            local = np.linalg.inv(base) @ target[i]
            if self.improved:
                phi, self.q[i] = self.kin.arms.start_phi(i, local, q[i])
                self.phi.append(phi)
            else:
                sol, code = self.kin.arm_ik(i, local, q[i])
                if sol is None:
                    raise ValueError(f'Initial arm {i} failed: {code}')
                self.q[i] = sol
            shoulder = base[:3, 3]+174.5*base[:3, 2]
            lens.append(np.linalg.norm(target[i,:3,3]-shoulder))
        self.worker = module.SdkBodyIK(args)
        self.worker.set_condition(self.b if std_body is None else std_body, args.sdk_k_body, *lens)

    def step(self, target):
        raw = self.worker.solve(self.b, *target[:, :3, 3])
        want = self.b if raw is None else raw
        if not self.improved:
            self.b = want
            failed = []
            for i, base in enumerate(self.kin.bases(want)):
                sol, _ = self.kin.arm_ik(i, np.linalg.inv(base) @ target[i], self.q[i])
                failed.append(sol is None)
                if sol is not None:
                    self.q[i] = sol
            return failed, False, raw is None
        lo, hi = self.kin.lo, self.kin.hi
        delta = self.args.body_alpha*(np.clip(want, lo, hi)-self.b)
        lim = np.asarray(self.args.body_step)
        want = np.clip(self.b+np.clip(delta, -lim, lim), lo, hi)
        for b, held in [(want, False), (self.b, True)]:
            arms, angles = [], []
            for i, base in enumerate(self.kin.bases(b)):
                sol, phi, _, _ = self.kin.arms.track(
                    i, np.linalg.inv(base) @ target[i], self.q[i], self.phi[i])
                if sol is None:
                    break
                arms.append(sol)
                angles.append(phi)
            if len(arms) == 2:
                self.b, self.q, self.phi = b, np.array(arms), angles
                return [False], held, raw is None
        return [True], False, raw is None


def wait_until(deadline):
    remaining = deadline-time.perf_counter()
    if remaining > 0:
        time.sleep(remaining)


def run(m, path, mode, t, initial, tcp, target, dest, lag):
    module = sdk if mode == 'sdk' else v5
    args = config(module, path)
    solver = Solver(module, args, *initial, tcp[0])
    d = mj.MjData(m)
    idx = [m.joint(name).qposadr[0] for name in NAMES]
    cmd = pack(*initial)
    d.qpos[idx] = cmd
    d.ctrl[:] = cmd
    mj.mj_forward(m, d)
    rows = []
    # One slot per simulation millisecond. Negative history holds the initial pose.
    history = np.tile(cmd, (int(lag.max())+1, 1))
    axes = np.arange(len(cmd))
    tick = 0
    limit = np.r_[args.max_lift_step, np.full(16, args.max_angular_step)]
    start = time.perf_counter()
    try:
        for i, ts in enumerate(t):
            wait_until(start+ts)
            # Observe before applying this frame's command. No future target is used.
            before = time.perf_counter()
            fail, held, missing = solver.step(tcp[i])
            goal = pack(solver.b, solver.q)
            done = time.perf_counter()
            rows.append((d.qpos.copy(), pose(d), goal, fail, held, missing,
                         (done-before)*1000, (done-start-ts)*1000))
            if i+1 == len(t):
                break
            interval = t[i+1]-ts
            ticks = max(1, round(interval*args.control_rate))
            previous = cmd.copy()
            for k in range(ticks):
                wait_until(start+ts+interval*k/ticks)
                desired = previous+(goal-previous)*(k+1)/ticks
                cmd += np.clip(desired-cmd, -limit/ticks, limit/ticks)
                d.ctrl[:] = cmd
                steps = round((ts+interval*(k+1)/ticks-d.time)/m.opt.timestep)
                if steps > 0:
                    if lag.any():
                        for _ in range(steps):
                            history[tick % len(history)] = cmd
                            d.ctrl[:] = history[(tick-lag) % len(history), axes]
                            mj.mj_step(m, d)
                            tick += 1
                    else:
                        mj.mj_step(m, d, nstep=steps)
            mj.mj_forward(m, d)
            if d.warning.number.any() or not np.isfinite(d.qpos).all():
                raise RuntimeError(f'Unstable simulation at {i}')
    finally:
        solver.worker.close()
    elapsed = time.perf_counter()-start
    qpos, actual, goal, fail, held, missing, ms, latency = map(np.array, zip(*rows))
    # Compare both the IK result and the simulated feedback in the SDK world frame.
    def fk(q):
        return solver.kin.hands([q[0]*1000, *np.degrees(q[1:3])],
                                np.degrees(q[3:10]), np.degrees(q[10:]))
    solved = np.array([fk(q) for q in goal])
    measured = np.array([fk(q) for q in qpos[:, idx]])
    def to_pose(x):
        return np.concatenate([x[:,:,:3,3]/1000, x[:,:,:3,:3].reshape(len(t),2,9)], axis=2)
    np.savez(dest/f'{mode}_sim.npz', t=t, qpos=qpos, target=target, actual=actual,
             goal=goal, fail=fail, held=held, missing=missing, ik_ms=ms, latency_ms=latency,
             solved_mm=solved, feedback_mm=measured)
    return dict(failed_frames=int(fail.any(1).sum()), failures=fail.sum(0).tolist(),
                held=int(held.sum()), body_missing=int(missing.sum()), timeouts=solver.worker.timeouts,
                elapsed_s=elapsed, ik_ms_mean_p95_max=[ms.mean(), np.percentile(ms,95), ms.max()],
                late_frames=int((latency[:-1]>1000*np.diff(t)).sum()),
                ik=metrics(to_pose(tcp), to_pose(solved)),
                feedback=metrics(to_pose(tcp), to_pose(measured)), urdf=metrics(target, actual))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('episode')
    parser.add_argument('--bag-delay', action='store_true')
    args = parser.parse_args()
    path = args.episode
    lag = np.zeros(len(NAMES), dtype=int)
    if args.bag_delay:
        delays = json.loads((OUT/'bags/report.json').read_text())['delay_ms']
        lag[:] = [delays[n] for n in NAMES]
        if lag.min()<0 or lag.max()>200:
            parser.error('Invalid delay')
    ns, t, b, q, tcp = read(path)
    dest = OUT/('live_delay' if args.bag_delay else 'live')
    dest.mkdir(exist_ok=True)
    np.savez(dest/'tcp.npz', timestamp_ns=ns, t=t, body_mm_deg=b, arms_deg=q, tcp_mm=tcp)
    m = build()
    d = mj.MjData(m)
    idx = [m.joint(name).qposadr[0] for name in NAMES]
    targets = []
    for body, arms in zip(b, q):
        d.qpos[idx] = pack(body, arms)
        mj.mj_forward(m, d)
        targets.append(pose(d))
    report = dict(source=path, delay_ms=lag.tolist(), frames=len(t), duration_s=t[-1])
    for mode in ('sdk', 'v5'):
        report[mode] = run(m, path, mode, t, (b[0], q[0]), tcp, np.array(targets), dest, lag)
        print(mode, report[mode], flush=True)
        (dest/'report.json').write_text(json.dumps(report, indent=2)+'\n')


if __name__ == '__main__':
    main()
