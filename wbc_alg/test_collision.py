#!/usr/bin/env python3
"""Finite-difference and recorded-pose collision checks."""
import glob
from pathlib import Path
import h5py
import mujoco as mj
import numpy as np
from collision import SelfCollision
from robot import Robot

rng = np.random.default_rng(832)
c = SelfCollision(); robot = Robot()
checked = skipped = attempts = 0
while checked + skipped < 200 and attempts < 3000:
    attempts += 1
    q = rng.uniform(robot.lo, robot.hi)
    ids, d, grad = c.query(q, .08)
    mj.mj_comPos(c.model, c.data)  # needed by mj_jac below
    for pair, distance_value, actual in zip(ids, d, grad):
        points = np.zeros(6)
        mj.mj_geomDistance(c.model, c.data, c.ga[pair], c.gb[pair], .08, points)
        diff = points[3:] - points[:3]; norm = np.linalg.norm(diff)
        expected = np.zeros(17)
        if norm > 1e-9:
            normal = diff / norm * (-1 if distance_value < 0 else 1)
            ja = np.zeros((3, c.model.nv)); jb = np.zeros_like(ja)
            mj.mj_jac(c.model, c.data, ja, None, points[:3], c.model.geom_bodyid[c.ga[pair]])
            mj.mj_jac(c.model, c.data, jb, None, points[3:], c.model.geom_bodyid[c.gb[pair]])
            expected = normal @ (jb[:, c.dofs] - ja[:, c.dofs])
        np.testing.assert_allclose(actual, expected, atol=1e-9, rtol=0)
    eligible = np.flatnonzero((d > .001) & (d < .08))
    if not len(eligible): continue
    k = rng.choice(eligible); idx = ids[k]; h = 1e-6
    def distance(x):
        c.data.qpos[c.qpos] = x
        mj.mj_kinematics(c.model, c.data); mj.mj_comPos(c.model, c.data)
        return mj.mj_geomDistance(c.model, c.data, c.ga[idx], c.gb[idx], 1., None)
    fd = np.empty(17); left = np.empty(17); right = np.empty(17)
    for j in range(17):
        dq = np.zeros(17); dq[j] = h
        left[j] = (d[k] - distance(q-dq))/h
        right[j] = (distance(q+dq)-d[k])/h
        fd[j] = (left[j] + right[j]) / 2
    if np.max(np.abs(left-right)) > 1e-3:
        skipped += 1
        print('nearest feature switch:', idx)
        continue
    np.testing.assert_allclose(grad[k], fd, rtol=1e-3, atol=1e-3)
    bigids, bigd, _ = c.query(q, .3)
    lookup = dict(zip(bigids, bigd))
    np.testing.assert_allclose(d, [lookup[i] for i in ids], atol=1e-7)
    checked += 1
assert checked + skipped == 200 and skipped <= 10, (checked, skipped, attempts)
root = Path(__file__).resolve().parents[2]
for path in sorted(glob.glob(str(root / 'regression_trajectories/*/raw_episode_*.hdf5'))):
    with h5py.File(path) as f: states = f['states/values'][::100]
    for x in states:
        q = np.r_[x[16], x[18], x[17], x[:7], x[8:15]]
        assert c.minimum(q)[0] > .025, (path, c.minimum(q))
print(f'Collision tests passed: {checked} gradients, {skipped} feature switches')
