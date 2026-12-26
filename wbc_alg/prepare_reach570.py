"""Prepare repeatable Scheme5 + 570 mm solutions. No ROS imports or hardware I/O."""
import argparse
import hashlib
from pathlib import Path

import h5py
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from robot import Robot
from run import recorded_q
from scheme5_reach import Scheme5
from target_filter import TargetFilter

DT = .005
FILES = {
    'flip71': ('episode_MoveFlipOneNewHome_ep71_recorded.hdf5',
               'd4d01e9a4e915726618f23b022457c6694ffebabefd9e2135d4cf2b1f9fd36fb'),
    '000049': ('raw_episode_000049.hdf5',
               'b46284f7327c7d8b60ce7a62430d2579928342625547c50a72dc491cb1c7f661'),
    '000001': ('raw_episode_000001.hdf5',
               'fe0590dca626f0a5e66fbfb8ef5aa0f4e239c62259858b826a38a4d05eafeaf4')
}


def source(base, name, robot):
    filename, digest = FILES[name]
    path = base / 'data' / filename
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError(f'episode hash mismatch: {path}')
    # Hand-to-hand files have already been cropped at the first action by home702.
    keys = ('action', 'timestamps/action_ns') if name == 'flip71' else ('states/values', 'states/timestamp_ns')
    with h5py.File(path, 'r') as f:
        rows, ts = (f[k][:] for k in keys)
    t = (ts - ts[0]) * 1e-9
    if rows.shape != (len(t), 21) or np.any(np.diff(t) <= 0) or not np.isfinite(rows).all():
        raise ValueError('invalid episode')
    poses = np.array([robot.kinematics(recorded_q(row))[0] for row in rows])
    # The same grid, translation interpolation and rotation SLERP as run.py.
    grid = np.arange(0., t[-1], DT)
    targets = np.tile(np.eye(4), (len(grid), 2, 1, 1))
    for h in range(2):
        for k in range(3):
            targets[:, h, k, 3] = np.interp(grid, t, poses[:, h, k, 3])
        targets[:, h, :3, :3] = Slerp(t, Rotation.from_matrix(poses[:, h, :3, :3]))(grid).as_matrix()
    q0 = recorded_q(rows[0])
    q0[:3] = np.clip(q0[:3], robot.lo[:3], robot.hi[:3])
    return grid, targets, q0


def errors(robot, q, target):
    poses = np.array([robot.kinematics(row)[0] for row in q])
    mm = np.linalg.norm(poses[:, :, :3, 3] - target[:, :, :3, 3], axis=-1) * 1000
    diff = target[:, :, :3, :3] @ poses[:, :, :3, :3].swapaxes(-2, -1)
    deg = np.degrees(Rotation.from_matrix(diff.reshape(-1, 3, 3)).magnitude()).reshape(mm.shape)
    return np.stack([mm, deg], axis=-1)


def solve(base, name):
    robot = Robot()
    t, target, seed = source(base, name, robot)
    filt = TargetFilter(target[0], 10.)
    out = np.empty_like(target)
    q = np.empty((len(t), 17))
    ik = Scheme5(seed, target[0], reach=570.)
    try:
        for i, pose in enumerate(target):
            out[i] = filt.step(pose, DT)
            ik.step(out[i], out[max(0, i-1)], DT)
            q[i] = ik.q
            if ik.fail1 or ik.fail2 or not np.isfinite(q[i]).all():
                raise RuntimeError(f'{name} step {i} IK failure, SDK timeout or non-finite result')
    finally:
        ik.close()
    err = errors(robot, q, out)
    nbad = np.count_nonzero(np.any(err > [1., .5], axis=(1, 2)))
    print(name, 'source steps', len(q), 'failed', nbad, 'peak mm/deg', err.max(axis=(0, 1)),
          'max arm step deg', np.degrees(abs(np.diff(q[:, 3:], axis=0))).max(), flush=True)
    if nbad or not np.isfinite(err).all():
        raise ValueError('unacceptable raw reach solution')
    with (base / (name + '.raw.npz')).open('xb') as f:
        np.savez_compressed(f, t=t, seed=seed, q=q, targets=target, filtered=out,
                            errors=err, source_sha256=FILES[name][1], reach_mm=570., filter_hz=10.)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('base', type=Path)
    p.add_argument('name', choices=FILES)
    a = p.parse_args()
    solve(a.base, a.name)
