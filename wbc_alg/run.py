#!/usr/bin/env python3
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import argparse
import csv
import glob
import json
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import fields
from pathlib import Path

import h5py
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from robot import OFFSET, Robot
from collision import SelfCollision
from scheme5_reach import Scheme5
from target_filter import TargetFilter

ROOT = Path(__file__).resolve().parents[1]


def recorded_q(x):
    return np.r_[x[16], x[18], x[17], x[:7], x[8:15]]


def stress_targets(case, initial, robot, hz):
    q = np.asarray(initial, float).copy()
    q[:3] = np.clip(q[:3], robot.lo[:3], robot.hi[:3])
    start = robot.kinematics(q)[0]
    collision = SelfCollision()
    collision.query(q, .08)
    def centre(name):
        return collision.data.geom_xpos[collision.model.geom(name).id].copy()
    goal = start.copy()
    if case == 'right_hand_to_chest': goal[1, :3, 3] = centre('torso3')
    elif case == 'left_hand_to_chest': goal[0, :3, 3] = centre('torso3')
    elif case == 'right_hand_to_head': goal[1, :3, 3] = centre('head2')
    elif case == 'left_hand_to_column':
        goal[0, :3, 3] = centre('column'); goal[0, 2, 3] = start[0, 2, 3]
    elif case == 'hands_together': goal[:, :3, 3] = start[:, :3, 3].mean(axis=0)
    elif case == 'arms_cross':
        goal[0, 1, 3] = start[1, 1, 3] - .25
        goal[1, 1, 3] = start[0, 1, 3] + .25
    t = np.linspace(0, 5, int(5 * (hz or 200)) + 1)
    u = np.where(t < 2, t / 2, np.where(t <= 3, 1, (5-t)/2))
    u = np.clip(u, 0, 1); u = u**3 * (10 - 15*u + 6*u*u)
    targets = np.repeat(start[None], len(t), axis=0)
    targets[:, :, :3, 3] = start[None, :, :3, 3] + u[:, None, None] * (goal - start)[None, :, :3, 3]
    return t, targets, q


def random_targets(episode, initial, robot, hz):
    q = np.asarray(initial, float).copy()
    q[:3] = np.clip(q[:3], robot.lo[:3], robot.hi[:3])
    start = robot.kinematics(q)[0]
    rng = np.random.default_rng(0)
    for _ in range(int(episode) + 1):
        positions = rng.uniform([0., -.5, .5], [.8, .5, 1.6], (4, 2, 3))
        axes = rng.normal(size=(4, 2, 3)); axes /= np.linalg.norm(axes, axis=2, keepdims=True)
        angles = rng.uniform(0, np.pi / 3, (4, 2))
        durations = rng.uniform(.6, 2., 5)
    goals = np.repeat(start[None], 5, axis=0)
    goals[:4, :, :3, 3] = positions
    goals[:4, :, :3, :3] = Rotation.from_rotvec((axes * angles[..., None]).reshape(-1, 3)).as_matrix().reshape(4, 2, 3, 3) @ start[None, :, :3, :3]
    frequency = hz or 200
    durations = np.maximum(1, np.rint(durations * frequency)) / frequency
    ends = np.cumsum(durations)
    t = np.arange(int(round(ends[-1] * frequency)) + 1) / frequency
    targets = np.repeat(start[None], len(t), axis=0)
    previous = start
    begin = 0.
    for goal, end in zip(goals, ends):
        mask = (t >= begin) & (t <= end)
        u = np.clip((t[mask] - begin) / (end - begin), 0, 1); u = np.clip(u**3 * (10 - 15*u + 6*u*u), 0, 1)
        targets[mask, :, :3, 3] = previous[None, :, :3, 3] + u[:, None, None] * (goal - previous)[None, :, :3, 3]
        for h in range(2):
            targets[mask, h, :3, :3] = Slerp([0, 1], Rotation.from_matrix([previous[h, :3, :3], goal[h, :3, :3]]))(u).as_matrix()
        previous = goal; begin = end
    return t, targets, q


def process(job):
    mode, path, initial, settings, out, method, reach, hz, cutoff = job
    devnull = os.open(os.devnull, os.O_WRONLY)
    os.dup2(devnull, 1)
    os.close(devnull)
    w = Robot()
    if mode == 'stress':
        t, targets, q0 = stress_targets(path, initial, w, hz)
    elif mode == 'random':
        t, targets, q0 = random_targets(path, initial, w, hz)
    elif mode == 'hard':
        data = np.load(path, allow_pickle=False)
        t = np.asarray(data['t'], float)
        targets = np.array(data['tcp_mm'], dtype=float)
        targets[:, :, :3, 3] = targets[:, :, :3, 3] / 1000 + OFFSET
        q0 = np.asarray(initial, float)
    else:
        with h5py.File(path, 'r') as f:
            states = f['states/values'][:]
            ts = f['states/timestamp_ns'][:]
        t = (ts - ts[0]) * 1e-9
        q0 = recorded_q(states[0])
        targets = np.array([w.kinematics(recorded_q(row))[0] for row in states])
    if np.any(np.diff(t) <= 0):
        raise ValueError(f'{path}: nonpositive timestep')
    t = t - t[0]
    if hz and mode not in ('stress', 'random'):
        grid = np.arange(0, t[-1], 1 / hz)
        interpolated = np.tile(np.eye(4), (len(grid), 2, 1, 1))
        for h in range(2):
            for k in range(3):
                interpolated[:, h, k, 3] = np.interp(grid, t, targets[:, h, k, 3])
            interpolated[:, h, :3, :3] = Slerp(t, Rotation.from_matrix(targets[:, h, :3, :3]))(grid).as_matrix()
        t, targets = grid, interpolated
    if method == 'wbc-qp':
        from solver import Params, WBC
        controller = WBC(q0, Params(**settings))
    else:
        q0 = q0.copy()
        q0[:3] = np.clip(q0[:3], w.lo[:3], w.hi[:3])
        controller = Scheme5(q0, targets[0], reach if method == 'reach' else None)
    try:
        return evaluate(path, out, t, targets, w, controller, hz, cutoff)
    finally:
        if method != 'wbc-qp':
            controller.close()


def evaluate(path, out, t, targets, w, controller, hz, cutoff):
    n = len(t)
    collision = SelfCollision()
    clearance = np.empty((n, 2)); step_clearance = []
    q = np.empty((n, 17)); qd = np.zeros((n, 17)); errors = np.empty((n, 2, 2))
    errors_total = np.empty_like(errors); hands = np.empty_like(targets)
    filt = TargetFilter(targets[0], cutoff) if cutoff else None
    filtered = targets[0].copy()
    D = np.empty((n, 2)); m = np.empty((n, 2)); acc = []; velocities = []; changes = []; timings = []; segments = 0
    def measure(i):
        poses, J = w.kinematics(controller.q)
        hands[i] = poses
        for dest, target in ((errors, filtered), (errors_total, targets[i])):
            dest[i, :, 0] = np.linalg.norm(poses[:, :3, 3] - target[:, :3, 3], axis=1) * 1000
            dest[i, :, 1] = np.rad2deg(np.linalg.norm(Rotation.from_matrix(target[:, :3, :3] @ poses[:, :3, :3].transpose(0, 2, 1)).as_rotvec(), axis=1))
        D[i] = w.distances() * 1000
        m[i] = w.manipulability(J)[0]
        q[i] = controller.q
        clearance[i] = step_clearance[-1] if step_clearance else collision.minimum(controller.q)
    start_index = 0 if hz or isinstance(controller, Scheme5) else 1
    if start_index:
        measure(0)
    for i in range(start_index, n):
        delta = (1 / hz if hz else (t[i] - t[i-1] if i else (t[1] - t[0] if n > 1 else .005)))
        count = int(np.ceil(delta / 0.0055)) if not hz and not isinstance(controller, Scheme5) else 1
        dt = delta / count; segments += count
        previous = targets[max(0, i-1)]
        rots = [Slerp([0, 1], Rotation.from_matrix(np.stack([previous[h, :3, :3], targets[i, h, :3, :3]]))) for h in range(2)] if count > 1 else None
        prev = filtered.copy() if filt else previous.copy()
        for k in range(1, count + 1):
            if count == 1:
                target = targets[i]
            else:
                alpha = k / count
                target = np.tile(np.eye(4), (2, 1, 1))
                target[:, :3, 3] = (1-alpha)*previous[:, :3, 3] + alpha*targets[i, :, :3, 3]
                for h in range(2): target[h, :3, :3] = rots[h](alpha).as_matrix()
            old = controller.qd_prev.copy(); start = time.perf_counter()
            filtered = filt.step(target, dt) if filt else target
            v = controller.step(filtered, prev, dt)
            timings.append((time.perf_counter() - start) * 1000)
            acc.append((v - old) / dt); velocities.append(v.copy()); changes.append(v * dt); prev = filtered
            step_clearance.append(collision.minimum(controller.q))
        qd[i] = v
        measure(i)
    a = np.asarray(acc).reshape(-1, 17)
    groups = {'lift': slice(0, 1), 'pitch': slice(1, 2), 'yaw': slice(2, 3), 'arms': slice(3, 17)}
    def group_max(x):
        return {key: float(np.max(np.abs(x[:, sl])) * (1000 if key == 'lift' else 180/np.pi)) if len(x) else 0. for key, sl in groups.items()}
    qdd_max = group_max(a)
    qdd_p99 = {key: float(np.percentile(np.max(np.abs(a[:, sl]), axis=1), 99) * (1000 if key == 'lift' else 180/np.pi)) if len(a) else 0. for key, sl in groups.items()}
    def stats(x): return {'mean': float(np.mean(x)), 'p50': float(np.percentile(x, 50)), 'p95': float(np.percentile(x, 95)), 'p99': float(np.percentile(x, 99)), 'max': float(np.max(x))}
    limits = w.acc
    over = {key: float(np.mean(np.any(np.abs(a[:, sl]) > limits[sl] * (1 + 1e-6), axis=1))) if len(a) else 0. for key, sl in groups.items()}
    name = Path(path).parent.name + '__' + Path(path).stem
    if cutoff:
        aligned_p99, delay = min((float(np.percentile(np.linalg.norm(hands[d:, :, :3, 3] - targets[:n-d, :, :3, 3], axis=2) * 1000, 99)), d) for d in range(min(20, n-1) + 1))
        delay_ms = float(np.median(t[delay:] - t[:n-delay]) * 1000) if delay else 0.
    else:
        aligned_p99 = float(np.percentile(errors_total[:, :, 0], 99)); delay_ms = 0.
    np.savez_compressed(Path(out) / (name + '.npz'), t=t, q=q, qd=qd, errors=errors, errors_total=errors_total, D=D, m=m, clearance=clearance)
    return {'body_clearance_min_mm': float(min(clearance[:, 0].min(), np.asarray(step_clearance).reshape(-1, 2)[:, 0].min(initial=.3))*1000), 'hand_clearance_min_mm': float(min(clearance[:, 1].min(), np.asarray(step_clearance).reshape(-1, 2)[:, 1].min(initial=.3))*1000), 'body_below_20mm': int(np.sum(np.asarray(step_clearance).reshape(-1, 2)[:, 0] < .020)), 'body_below_0': int(np.sum(np.asarray(step_clearance).reshape(-1, 2)[:, 0] < 0)), 'hand_below_0': int(np.sum(np.asarray(step_clearance).reshape(-1, 2)[:, 1] < 0)), 'col_active': getattr(controller, 'col_active', 0), 'col_stop': getattr(controller, 'col_stop', 0), 'goal_distance_mm': float(np.max(errors_total[np.argmin(abs(t-3)), :, 0])), 'return_error_mm': float(np.max(errors_total[-1, :, 0])), 'return_error_deg': float(np.max(errors_total[-1, :, 1])), 'episode': name, 'frames': n, 'failed_frames': int(np.sum(np.any((errors[:,:,0] > 1) | (errors[:,:,1] > .5), axis=1))), 'segments': segments,
            'filter_cutoff_hz': cutoff, 'filter_delay_ms': delay_ms, 'filter_aligned_p99_mm': aligned_p99,
            'position_error_total_mm': stats(errors_total[:,:,0]), 'rotation_error_total_deg': stats(errors_total[:,:,1]),
            'position_error_mm': stats(errors[:,:,0]), 'rotation_error_deg': stats(errors[:,:,1]), 'shoulder_wrist_max_mm': float(np.max(D)), 'manipulability_min': float(np.min(m)),
            'arm_frame_change_max_deg': float(np.max(np.abs(np.diff(q[:, 3:], axis=0))) * 180/np.pi) if n > 1 else 0., 'arm_step_change_max_deg': float(np.max(np.abs(np.asarray(changes)[:, 3:])) * 180/np.pi) if changes else 0., 'qd_max': group_max(np.asarray(velocities).reshape(-1, 17)), 'qdd_max': qdd_max, 'qdd_p99': qdd_p99,
            'steps_over_acceleration': int(np.sum(np.any(np.abs(a) > limits * (1 + 1e-6), axis=1))), 'arm_accel_over_limit_fraction': over['arms'], 'accel_over_limit_fraction': over,
            'joint_margin_min_deg': float(np.min(np.minimum(q[:,3:] - w.lo[3:], w.hi[3:] - q[:,3:])) * 180/np.pi),
            'torso_min': q[:,:3].min(axis=0).tolist(), 'torso_max': q[:,:3].max(axis=0).tolist(), 'acc_relaxed': getattr(controller, 'acc_relaxed', 0), 'level1_failures': controller.fail1, 'level2_failures': controller.fail2,
            'step_time_ms': {'mean': float(np.mean(timings)) if timings else 0., 'p99': float(np.percentile(timings, 99)) if timings else 0., 'max': float(np.max(timings)) if timings else 0.}}


def compare(out):
    for mode in ('hard', 'regression', 'stress', 'random'):
        files = sorted(out.glob(f'{mode}_*_summary.json'))
        if not files: continue
        print(f'\n{mode}')
        print('method       frames failed clean wbc pos p50/p99/max mm rot p99/max total pos p50/p99/max mm rot p99/max delay ms aligned p99 mm arm step arm qdd p99/max over fractions (lift/pitch/yaw/arms) acc_relaxed torso qdd p99 (lift/pitch/yaw) time mean/p99/max ms')
        for path in files:
            rows = json.loads(path.read_text())
            if not rows: continue
            print('  clearance body/hand mm:', min(r.get('body_clearance_min_mm', float('nan')) for r in rows), min(r.get('hand_clearance_min_mm', float('nan')) for r in rows), 'below 20/body 0/hand 0:', *(sum(r.get(k, 0) for r in rows) for k in ('body_below_20mm', 'body_below_0', 'hand_below_0')), 'active/stop:', *(sum(r.get(k, 0) for r in rows) for k in ('col_active', 'col_stop')), 'steps over acceleration:', sum(r.get('steps_over_acceleration', 0) for r in rows))
            mx = lambda f: max(f(r) for r in rows)
            total_steps = sum(r['segments'] for r in rows)
            frac = '/'.join(f"{sum(r.get('accel_over_limit_fraction', {}).get(k, r.get('arm_accel_over_limit_fraction', float('nan')) if k == 'arms' else float('nan')) * r['segments'] for r in rows) / total_steps:.4f}" for k in ('lift', 'pitch', 'yaw', 'arms')) if total_steps else '0/0/0/0'
            mean = sum(r['step_time_ms']['mean'] * r['segments'] for r in rows) / total_steps if total_steps else 0
            torso = '/'.join(f"{mx(lambda r: r['qdd_p99'][k]):.1f}" for k in ('lift', 'pitch', 'yaw'))
            total_pos = lambda r: r.get('position_error_total_mm', r['position_error_mm'])
            total_rot = lambda r: r.get('rotation_error_total_deg', r['rotation_error_deg'])
            print(f"{path.stem[len(mode)+1:-8]:12} {sum(r['frames'] for r in rows):7d} {sum(r['failed_frames'] for r in rows):6d} {sum(r['failed_frames']==0 for r in rows):5d} "
                  f"{mx(lambda r: r['position_error_mm'].get('p50', float('nan'))):.2f}/{mx(lambda r: r['position_error_mm']['p99']):.2f}/{mx(lambda r: r['position_error_mm']['max']):.2f} "
                  f"{mx(lambda r: r['rotation_error_deg']['p99']):.2f}/{mx(lambda r: r['rotation_error_deg']['max']):.2f} "
                  f"{mx(lambda r: total_pos(r).get('p50', float('nan'))):.2f}/{mx(lambda r: total_pos(r)['p99']):.2f}/{mx(lambda r: total_pos(r)['max']):.2f} "
                  f"{mx(lambda r: total_rot(r)['p99']):.2f}/{mx(lambda r: total_rot(r)['max']):.2f} {mx(lambda r: r.get('filter_delay_ms', 0)):.2f} {mx(lambda r: r.get('filter_aligned_p99_mm', total_pos(r)['p99'])):.2f} {mx(lambda r: r['arm_step_change_max_deg']):.2f} "
                  f"{mx(lambda r: r['qdd_p99']['arms']):.1f}/{mx(lambda r: r['qdd_max']['arms']):.1f} {frac} {sum(r.get('acc_relaxed', 0) for r in rows)} {torso} "
                  f"{mean:.2f}/{mx(lambda r: r['step_time_ms']['p99']):.2f}/{mx(lambda r: r['step_time_ms']['max']):.2f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['hard', 'regression', 'stress', 'random', 'compare'])
    ap.add_argument('--method', choices=['wbc-qp', 'reach', 'scheme5'], default='wbc-qp')
    ap.add_argument('--tag', default=None)
    ap.add_argument('--collision', action='store_true')
    ap.add_argument('--reach', type=float, default=570.)
    ap.add_argument('--filter', type=float, default=10.)
    ap.add_argument('--hz', type=float, default=200.)
    ap.add_argument('--data', default=None)
    ap.add_argument('--set', action='append', default=[], metavar='name=value')
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--out', default=str(ROOT / 'wbc_alg/out'))
    ap.add_argument('--no-pref', action='store_true'); ap.add_argument('--no-manip', action='store_true'); ap.add_argument('--no-smooth', action='store_true')
    args = ap.parse_args()
    if not np.isfinite(args.filter) or args.filter < 0: ap.error('--filter must be finite and nonnegative')
    if args.hz < 0: ap.error('--hz must be nonnegative')
    if args.mode == 'compare':
        compare(Path(args.out))
        return
    settings = {}
    if args.method == 'wbc-qp':
        from solver import Params
    elif args.set or args.no_pref or args.no_manip or args.no_smooth:
        ap.error('solver options require --method wbc-qp')
    allowed = {f.name for f in fields(Params) if isinstance(getattr(Params(), f.name), (int, float))} if args.method == 'wbc-qp' else set()
    for item in args.set:
        key, value = item.split('=', 1)
        if key not in allowed: ap.error(f'unknown or non-scalar parameter: {key}')
        settings[key] = type(getattr(Params(), key))(float(value))
    if args.collision:
        if args.method != 'wbc-qp': ap.error('--collision requires wbc-qp')
        settings['collision'] = True
    if args.no_pref: settings['k_pref'] = 0.
    if args.no_manip: settings['k_m'] = 0.
    if args.no_smooth: settings.update(w1=0., w2=0.)
    out = Path(args.out).resolve(); out.mkdir(parents=True, exist_ok=True)
    (out / '.gitignore').write_text('*\n')
    name = f'{args.mode}_{args.method}' + (f'_{args.tag}' if args.tag else '')
    if args.tag and (Path(args.tag).name != args.tag or args.tag in ('.', '..')): ap.error('--tag must be a name')
    episode_out = out / name
    episode_out.mkdir(exist_ok=True)
    if args.mode in ('hard', 'stress', 'random'):
        base = Path(args.data) if args.data else ROOT.parent / 'ik_replay_specified'
        with (base / 'initial.csv').open(encoding='utf-8-sig', newline='') as f:
            rows = list(csv.reader(f))[1:]
        if args.mode == 'random':
            jobs = [(args.mode, str(i), list(map(float, rows[0][3:20])), settings, str(episode_out), args.method, args.reach, args.hz, args.filter) for i in range(40)]
        elif args.mode == 'stress':
            jobs = [(args.mode, case, list(map(float, rows[0][3:20])), settings, str(episode_out), args.method, args.reach, args.hz, args.filter) for case in ('right_hand_to_chest', 'left_hand_to_chest', 'arms_cross', 'hands_together', 'right_hand_to_head', 'left_hand_to_column')]
        else:
            jobs = [(args.mode, str(base / row[0]), list(map(float, row[3:20])), settings, str(episode_out), args.method, args.reach, args.hz, args.filter) for row in rows]
    else:
        pattern = args.data or str(ROOT.parent / 'regression_trajectories/*/raw_episode_*.hdf5')
        jobs = [(args.mode, path, None, settings, str(episode_out), args.method, args.reach, args.hz, args.filter) for path in sorted(glob.glob(pattern))]
    if not jobs: ap.error('no episodes found')
    print(f'Running {len(jobs)} episodes with {args.jobs} workers', flush=True)
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(process, jobs))
    (out / f'{name}_summary.json').write_text(json.dumps(results, indent=2) + '\n')
    print(f'{"episode":55} {"frames":>8} {"failed":>8} {"wbc pos/rot max":>19} {"total pos p50/p99/max":>24} {"total rot p99/max":>20} {"delay/aligned p99":>20} {"QP1/2":>9}')
    for r in results:
        p, rot = r['position_error_total_mm'], r['rotation_error_total_deg']
        print(f'{r["episode"]:55} {r["frames"]:8d} {r["failed_frames"]:8d} {r["position_error_mm"]["max"]:.3f}/{r["rotation_error_deg"]["max"]:.3f} {p["p50"]:.3f}/{p["p99"]:.3f}/{p["max"]:.3f} {rot["p99"]:.3f}/{rot["max"]:.3f} {r["filter_delay_ms"]:.3f}/{r["filter_aligned_p99_mm"]:.3f} {r["level1_failures"]:4d}/{r["level2_failures"]:<4d}')
    if args.mode == 'stress':
        for r in results: print(f"{r['episode']}: goal distance {r['goal_distance_mm']:.3f} mm, return error {r['return_error_mm']:.3f} mm, orientation {r['return_error_deg']:.3f} deg, returned {r['return_error_mm'] <= 1.0 and r['return_error_deg'] <= .5}")
    print(f'{"TOTAL":55} {sum(r["frames"] for r in results):8d} {sum(r["failed_frames"] for r in results):8d}')

if __name__ == '__main__': main()
