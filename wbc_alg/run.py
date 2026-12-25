#!/usr/bin/env python3
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import argparse
import csv
import glob
import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import h5py
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from robot import OFFSET, Robot
from scheme5_reach import Scheme5

ROOT = Path(__file__).resolve().parents[1]


def recorded_q(x):
    return np.r_[x[16], x[18], x[17], x[:7], x[8:15]]


def process(job):
    mode, path, initial, out, method, reach, hz = job
    devnull = os.open(os.devnull, os.O_WRONLY)
    os.dup2(devnull, 1)
    os.close(devnull)
    w = Robot()
    if mode == 'hard':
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
    if hz:
        grid = np.arange(0, t[-1], 1 / hz)
        interpolated = np.tile(np.eye(4), (len(grid), 2, 1, 1))
        for h in range(2):
            for k in range(3):
                interpolated[:, h, k, 3] = np.interp(grid, t, targets[:, h, k, 3])
            interpolated[:, h, :3, :3] = Slerp(t, Rotation.from_matrix(targets[:, h, :3, :3]))(grid).as_matrix()
        t, targets = grid, interpolated
    q0 = q0.copy()
    q0[:3] = np.clip(q0[:3], w.lo[:3], w.hi[:3])
    controller = Scheme5(q0, targets[0], reach if method == 'reach' else None)
    try:
        return evaluate(path, out, t, targets, w, controller, hz)
    finally:
        controller.close()


def evaluate(path, out, t, targets, w, controller, hz):
    n = len(t)
    q = np.empty((n, 17)); qd = np.zeros((n, 17)); errors = np.empty((n, 2, 2))
    D = np.empty((n, 2)); m = np.empty((n, 2)); acc = []; velocities = []; changes = []; timings = []; segments = 0
    def measure(i):
        poses, J = w.kinematics(controller.q)
        errors[i, :, 0] = np.linalg.norm(poses[:, :3, 3] - targets[i, :, :3, 3], axis=1) * 1000
        errors[i, :, 1] = np.rad2deg(np.linalg.norm(Rotation.from_matrix(targets[i, :, :3, :3] @ poses[:, :3, :3].transpose(0, 2, 1)).as_rotvec(), axis=1))
        D[i] = w.distances() * 1000
        m[i] = w.manipulability(J)[0]
        q[i] = controller.q
    for i in range(n):
        delta = (1 / hz if hz else (t[i] - t[i-1] if i else (t[1] - t[0] if n > 1 else .005)))
        segments += 1
        old = controller.qd_prev.copy(); start = time.perf_counter()
        v = controller.step(targets[i], targets[max(0, i-1)], delta)
        timings.append((time.perf_counter() - start) * 1000)
        acc.append((v - old) / delta); velocities.append(v.copy()); changes.append(v * delta)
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
    np.savez_compressed(Path(out) / (name + '.npz'), t=t, q=q, qd=qd, errors=errors, D=D, m=m)
    return {'episode': name, 'frames': n, 'failed_frames': int(np.sum(np.any((errors[:,:,0] > 1) | (errors[:,:,1] > .5), axis=1))), 'segments': segments,
            'position_error_mm': stats(errors[:,:,0]), 'rotation_error_deg': stats(errors[:,:,1]), 'shoulder_wrist_max_mm': float(np.max(D)), 'manipulability_min': float(np.min(m)),
            'arm_frame_change_max_deg': float(np.max(np.abs(np.diff(q[:, 3:], axis=0))) * 180/np.pi) if n > 1 else 0., 'arm_step_change_max_deg': float(np.max(np.abs(np.asarray(changes)[:, 3:])) * 180/np.pi) if changes else 0., 'qd_max': group_max(np.asarray(velocities).reshape(-1, 17)), 'qdd_max': qdd_max, 'qdd_p99': qdd_p99,
            'arm_accel_over_limit_fraction': over['arms'], 'accel_over_limit_fraction': over,
            'joint_margin_min_deg': float(np.min(np.minimum(q[:,3:] - w.lo[3:], w.hi[3:] - q[:,3:])) * 180/np.pi),
            'torso_min': q[:,:3].min(axis=0).tolist(), 'torso_max': q[:,:3].max(axis=0).tolist(), 'level1_failures': controller.fail1, 'level2_failures': controller.fail2,
            'step_time_ms': {'mean': float(np.mean(timings)) if timings else 0., 'p99': float(np.percentile(timings, 99)) if timings else 0., 'max': float(np.max(timings)) if timings else 0.}}


def compare(out):
    for mode in ('hard', 'regression'):
        files = sorted(out.glob(f'{mode}_*_summary.json'))
        if not files: continue
        print(f'\n{mode}')
        print('method       frames failed clean pos p50/p99/max mm rot p99/max arm step arm qdd p99/max over fractions (lift/pitch/yaw/arms) torso qdd p99 (lift/pitch/yaw) time mean/p99/max ms')
        for path in files:
            rows = json.loads(path.read_text())
            if not rows: continue
            mx = lambda f: max(f(r) for r in rows)
            total_steps = sum(r['segments'] for r in rows)
            frac = '/'.join(f"{sum(r.get('accel_over_limit_fraction', {}).get(k, r.get('arm_accel_over_limit_fraction', float('nan')) if k == 'arms' else float('nan')) * r['segments'] for r in rows) / total_steps:.4f}" for k in ('lift', 'pitch', 'yaw', 'arms')) if total_steps else '0/0/0/0'
            mean = sum(r['step_time_ms']['mean'] * r['segments'] for r in rows) / total_steps if total_steps else 0
            torso = '/'.join(f"{mx(lambda r: r['qdd_p99'][k]):.1f}" for k in ('lift', 'pitch', 'yaw'))
            print(f"{path.stem[len(mode)+1:-8]:12} {sum(r['frames'] for r in rows):7d} {sum(r['failed_frames'] for r in rows):6d} {sum(r['failed_frames']==0 for r in rows):5d} "
                  f"{mx(lambda r: r['position_error_mm'].get('p50', float('nan'))):.2f}/{mx(lambda r: r['position_error_mm']['p99']):.2f}/{mx(lambda r: r['position_error_mm']['max']):.2f} "
                  f"{mx(lambda r: r['rotation_error_deg']['p99']):.2f}/{mx(lambda r: r['rotation_error_deg']['max']):.2f} {mx(lambda r: r['arm_step_change_max_deg']):.2f} "
                  f"{mx(lambda r: r['qdd_p99']['arms']):.1f}/{mx(lambda r: r['qdd_max']['arms']):.1f} {frac} {torso} "
                  f"{mean:.2f}/{mx(lambda r: r['step_time_ms']['p99']):.2f}/{mx(lambda r: r['step_time_ms']['max']):.2f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['hard', 'regression', 'compare'])
    ap.add_argument('--method', choices=['reach', 'scheme5'], default='reach')
    ap.add_argument('--tag', default=None)
    ap.add_argument('--reach', type=float, default=570.)
    ap.add_argument('--hz', type=float, default=200.)
    ap.add_argument('--data', default=None)
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--out', default=str(ROOT / 'wbc_alg/out'))
    args = ap.parse_args()
    if args.hz < 0: ap.error('--hz must be nonnegative')
    if args.mode == 'compare':
        compare(Path(args.out))
        return
    out = Path(args.out).resolve(); out.mkdir(parents=True, exist_ok=True)
    (out / '.gitignore').write_text('*\n')
    name = f'{args.mode}_{args.method}' + (f'_{args.tag}' if args.tag else '')
    if args.tag and (Path(args.tag).name != args.tag or args.tag in ('.', '..')): ap.error('--tag must be a name')
    episode_out = out / name
    episode_out.mkdir(exist_ok=True)
    if args.mode == 'hard':
        base = Path(args.data) if args.data else ROOT.parent / 'ik_replay_specified'
        with (base / 'initial.csv').open(encoding='utf-8-sig', newline='') as f:
            rows = list(csv.reader(f))[1:]
        jobs = [(args.mode, str(base / row[0]), list(map(float, row[3:20])), str(episode_out), args.method, args.reach, args.hz) for row in rows]
    else:
        pattern = args.data or str(ROOT.parent / 'regression_trajectories/*/raw_episode_*.hdf5')
        jobs = [(args.mode, path, None, str(episode_out), args.method, args.reach, args.hz) for path in sorted(glob.glob(pattern))]
    if not jobs: ap.error('no episodes found')
    print(f'Running {len(jobs)} episodes with {args.jobs} workers', flush=True)
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(process, jobs))
    (out / f'{name}_summary.json').write_text(json.dumps(results, indent=2) + '\n')
    print(f'{"episode":55} {"frames":>8} {"failed":>8} {"pos max mm":>11} {"rot max deg":>11} {"hold/tmo":>9}')
    for r in results:
        print(f'{r["episode"]:55} {r["frames"]:8d} {r["failed_frames"]:8d} {r["position_error_mm"]["max"]:11.3f} {r["rotation_error_deg"]["max"]:11.3f} {r["level1_failures"]:4d}/{r["level2_failures"]:<4d}')
    print(f'{"TOTAL":55} {sum(r["frames"] for r in results):8d} {sum(r["failed_frames"] for r in results):8d} {max(r["position_error_mm"]["max"] for r in results):11.3f} {max(r["rotation_error_deg"]["max"] for r in results):11.3f} {sum(r["level1_failures"] for r in results):4d}/{sum(r["level2_failures"] for r in results):<4d}')

if __name__ == '__main__': main()
