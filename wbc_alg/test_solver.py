#!/usr/bin/env python3
import numpy as np
from scipy.spatial.transform import Rotation
from solver import WBC, Params, braking_bound

rng = np.random.default_rng(42)
q0 = np.r_[.54, -.3, 0., np.tile([.2, -.5, .4, -.8, .3, .2, -.3], 2)]
w = WBC(q0)
# Advance the random generator as in the original shared kinematics checks.
for _ in range(5):
    rng.uniform(-.1, .1, 17)

for i in range(120):
    target, _ = w.kinematics(); target[:, :3, 3] += rng.normal(0, .08, (2, 3))
    old = w.q.copy(); lo, hi, d = w.bounds()
    v = w.step(target, target, .005)
    assert np.max(np.abs(w.task_J @ (v - w.qd1))) < 1e-6
    assert np.all(v >= lo - 2e-7) and np.all(v <= hi + 2e-7), (i, v-lo, hi-v, w.fail1, w.fail2)
    assert np.all(w.C @ v <= d + 2e-7)
    assert np.all(w.q >= w.lo - 1e-8) and np.all(w.q <= w.hi + 1e-8)
    assert np.all(w.C @ w.q <= w.wrist_limit + 1e-8)
target, _ = w.kinematics(); target[:, :3, 3] += 100
v = w.step(target, target, .005)
assert np.all(np.isfinite(v)) and np.all(np.abs(v) <= w.speed + 2e-7)
# Fast targets exercise the acceleration box and position limits.
w = WBC(q0)
for i in range(400):
    target, _ = w.kinematics()
    target[:, :3, 3] += rng.normal(0, .3, (2, 3))
    target[:, :3, :3] = Rotation.from_rotvec(rng.normal(0, .5, (2, 3))).as_matrix() @ target[:, :3, :3]
    prev, relaxed = w.qd_prev.copy(), w.acc_relaxed
    v = w.step(target, target, .005)
    if relaxed == w.acc_relaxed:
        assert np.all(np.abs(v - prev) <= w.acc * .005 * (1 + 1e-6) + 1e-10)
    assert np.all(w.q >= w.lo - 1e-8) and np.all(w.q <= w.hi + 1e-8)
    assert np.all(w.C @ w.q <= w.wrist_limit + 1e-8)

# Approach both ends of each joint's range using the bound on its own.
for j in range(17):
    for direction in (-1, 1):
        distance = w.hi[j] - w.lo[j]
        speed = 0.
        for _ in range(10000):
            bound = min(w.speed[j], braking_bound(distance, w.acc[j], w.p.gamma))
            new = min(speed + w.acc[j] * .005, bound)
            assert speed - new <= w.acc[j] * .005 * 1.1 + 1e-10, (j, direction, distance, speed, new)
            distance -= new * .005
            assert distance >= -1e-10
            speed = new
            if distance < 1e-8:
                break

w = WBC(q0, Params(acc_scale=0))
target, _ = w.kinematics(); target[:, :3, 3] += 1
v = w.step(target, target, .005)
assert np.any(np.abs(v) > np.r_[1.5, np.deg2rad([400, 400]), np.tile(np.deg2rad(w.p.arm_acc_deg), 2)] * .005)
assert w.acc_relaxed == 0
print('All solver tests passed')
