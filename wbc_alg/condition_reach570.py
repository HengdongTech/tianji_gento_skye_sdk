"""Prepare the arm commands separately from the author's unmodified reach solutions."""
import argparse
import hashlib
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.interpolate import CubicSpline

from collision import SelfCollision
from prepare_reach570 import DT, FILES, Robot, errors

# 200 Hz source solved at original speed. Subdivide by four for the first trials.
DIV = 4
PAD = 25
SPEED = np.r_[.25, np.radians([75, 55] + [144]*14)]


def smooth_jumps(padded, robot):
    # Keep the short kernel away from high-acceleration sections. Blend the two
    # kernels before upsampling to avoid discontinuities at the boundaries.
    fine = gaussian_filter1d(padded, 1.5, axis=0, mode='nearest')
    coarse = gaussian_filter1d(padded, 4.6, axis=0, mode='nearest')
    ratio = abs(np.diff(fine, n=2, axis=0) / (DT*DIV)**2 / robot.acc).max(axis=1)
    near_jump = maximum_filter1d(np.r_[0., ratio, 0.] > .30, size=45)
    weight = gaussian_filter1d(near_jump.astype(float), 7., mode='nearest')
    return fine + weight[:, None] * (coarse - fine)


def separate(collision, q):
    """Move only near-contact samples, using the model's distance normals, then blend locally."""
    delta = np.zeros_like(q)
    for i, row in enumerate(q):
        ids, d, g = collision.query(row, .026)
        deficit = np.where(collision.hand[ids], .011, .025) - d
        for k in np.argsort(-deficit):
            if deficit[k] <= 0:
                break
            # Preserve the projected trunk and the coupled wrist axes.
            normal = g[k].copy()
            normal[:3] = 0
            normal[[8, 9, 15, 16]] = 0
            norm2 = normal @ normal
            if norm2 < 1e-12:
                raise ValueError('no usable arm clearance gradient')
            delta[i] += normal * (max(0., deficit[k] - normal @ delta[i]) / norm2)
    return gaussian_filter1d(delta, 10., axis=0, mode='nearest')


def limits(q, robot):
    v = np.diff(q, axis=0, prepend=q[:1], append=q[-1:])/DT
    a = np.diff(v, axis=0)/DT
    wrist = (abs(q[:, [8, 15]]) * 1.025 + abs(q[:, [9, 16]])).max()
    print('lift/arm steps mm/deg', abs(v[:, 0]).max()*DT*1000, np.degrees(abs(v[:, 3:]).max()*DT),
          'v fraction', abs(v/SPEED).max(), 'a fraction', abs(a/robot.acc).max(),
          'wrist deg', np.degrees(wrist), 'pos', (q-robot.hi).max(), (robot.lo-q).max(), flush=True)
    if (not np.isfinite(q).all() or (q-robot.hi).max() > 1e-9 or (robot.lo-q).max() > 1e-9
            or wrist > np.radians(109) or abs(q[:, [8, 15]]).max() > np.radians(56.5)
            or abs(v/SPEED).max() > .7 or abs(a/robot.acc).max() > .7):
        raise ValueError('command limit violated')


def condition(base, name):
    raw = base / (name + '.raw.npz')
    robot, collision = Robot(), SelfCollision()
    with np.load(raw, allow_pickle=False) as data:
        if data['source_sha256'].item() != FILES[name][1]:
            raise ValueError('wrong source')
        q, target = data['q'], data['filtered']
    padded = np.pad(q, ((PAD, PAD), (0, 0)), mode='edge')
    smooth = smooth_jumps(padded, robot)
    plan = smooth.copy()
    for _ in range(3):
        plan += separate(collision, plan)
    adjust = plan - smooth
    print(name, 'max geometric adjustment deg', np.degrees(abs(adjust)).max(), flush=True)
    if abs(adjust).max() > np.radians(3):
        raise ValueError('excessive clearance adjustment')
    x = np.arange(len(plan))
    tick = np.arange((len(plan)-1)*DIV+1) / DIV
    cmd = CubicSpline(x, plan, axis=0, bc_type='clamped')(tick)
    # Only absorb spline roundoff at the flat pitch and lift bounds.
    if np.max(cmd - robot.hi) > 1e-9:
        raise ValueError('interpolation overshoot')
    cmd = np.minimum(cmd, robot.hi)
    limits(cmd, robot)
    err = errors(robot, cmd[PAD*DIV:-PAD*DIV:DIV], target)
    nbad = np.any(err > [1., .5], axis=(1, 2)).sum()
    print(name, 'peak command vs filtered goal mm/deg', err.max(axis=(0, 1)),
          'over tracking threshold at source ticks', nbad, '/', len(err), flush=True)
    with (base / (name + '.planned.npz')).open('xb') as f:
        np.savez_compressed(f, q=cmd, source_step=np.clip(tick-PAD, 0, len(q)-1),
                            smoothed=smooth, adjustment=adjust, errors=err, over=nbad, divider=DIV, pad=PAD)
    # The native runner independently checks every actual 5 ms command.
    with (base / (name + '.plan')).open('xb') as f:
        f.write(f'reach570-v1 {name} {len(cmd)} {PAD*DIV} {DIV}\n'.encode())
        f.write(np.asarray(cmd, dtype='<f8', order='C').tobytes())
    with (base / (name + '.sha256')).open('x') as out:
        for suffix in ['.raw.npz', '.planned.npz', '.plan']:
            p = base / (name + suffix)
            print(hashlib.sha256(p.read_bytes()).hexdigest(), ' ' + p.name, file=out)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('base', type=Path)
    p.add_argument('name', choices=FILES)
    a = p.parse_args()
    condition(a.base, a.name)
