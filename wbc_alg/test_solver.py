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
# Disabling collision rows reproduces the collision-disabled controller.
a = WBC(q0, Params(collision=False)); b = WBC(q0, Params(collision=True))
b.collision.query = lambda q, distmax: (np.empty(0, int), np.empty(0), np.empty((0, 17)))
for i in range(20):
    target, _ = a.kinematics(); target[:, 0, 3] += .02 * np.sin(i / 10)
    va = a.step(target, target, .005); vb = b.step(target, target, .005)
    np.testing.assert_array_equal(va, vb)
    np.testing.assert_array_equal(a.q, b.q)

# Fixed chest trajectory, including return, tests both controller settings.
import csv
from pathlib import Path
from run import stress_targets, random_targets
from robot import Robot
from collision import SelfCollision
with (Path(__file__).resolve().parents[2] / 'ik_replay_specified/initial.csv').open(encoding='utf-8-sig', newline='') as f:
    rows = list(csv.reader(f))
initial = np.array(list(map(float, rows[1][3:20])))
t, targets, initial = stress_targets('right_hand_to_chest', initial, Robot(), 200)
for enabled in (True, False):
    w = WBC(initial, Params(collision=enabled)); c = SelfCollision(); minimum = 1.
    for i in range(1, len(t)):
        v = w.step(targets[i], targets[i-1], .005)
        assert np.isfinite(v).all() and np.isfinite(w.q).all()
        minimum = min(minimum, c.minimum(w.q)[0])
    print('chest collision', enabled, 'minimum', minimum)
    assert minimum >= .015 if enabled else minimum < 0

# Clearance and acceleration during two collision scenarios and seeded episodes.
for case in ('right_hand_to_chest', 'hands_together', '0', '1', '7'):  # 7: two fast hands far apart
    if case.isdigit():
        t, targets, qstart = random_targets(case, initial, Robot(), 200)
    else:
        t, targets, qstart = stress_targets(case, initial, Robot(), 200)
    w = WBC(qstart, Params(collision=True)); c = SelfCollision()
    for i in range(1, len(t)):
        prev, relaxed = w.qd_prev.copy(), w.acc_relaxed
        v = w.step(targets[i], targets[i-1], .005)
        assert np.isfinite(v).all() and np.isfinite(w.q).all()
        if relaxed == w.acc_relaxed:
            assert np.all(np.abs(v - prev) <= w.acc * .005 * (1 + 1e-6) + 1e-10)
        body, hand = c.minimum(w.q)
        assert body >= w.p.d_stop - .0005, (case, i, body)
        assert hand >= w.p.d_stop_hand - .0005, (case, i, hand)

from target_filter import TargetFilter

# Release from a reach through the middle, with fixed hand orientations.
def m5(u):
    u = np.clip(u, 0, 1)
    return u**3 * (10 - 15*u + 6*u**2)

for enabled in (False, True):
    controller = WBC(initial, Params(collision=enabled))
    start, _ = controller.kinematics()
    left, right = start[:, :3, 3].copy()
    mid = (left + right) / 2
    back = left + [-.05, .25, .10]
    filt = TargetFilter(start, 10)
    filtered = start.copy()
    history = [controller.q.copy()]
    previous_acc = np.zeros(17)
    reversals = 0
    minimum = float('inf')
    for i in range(1, 1801):
        t = i * .005
        target = start.copy()
        target[0, :3, 3] = left + m5(t / 1.5) * (mid - left) + m5((t - 3.5) / .5) * (back - mid)
        target[1, :3, 3] = right + m5((t - .3) / 1.8) * (mid + [0, .05, 0] - right)
        previous = filtered
        filtered = filt.step(target, .005)
        old_velocity = controller.qd_prev.copy()
        velocity = controller.step(filtered, previous, .005)
        history.append(controller.q.copy())
        if enabled:
            acceleration = (velocity - old_velocity) / .005
            reversals += int(np.any((acceleration > .5 * controller.acc) & (previous_acc < -.5 * controller.acc) | (acceleration < -.5 * controller.acc) & (previous_acc > .5 * controller.acc)))
            assert np.all(np.abs(acceleration) <= controller.acc * (1 + 1e-6))
            previous_acc = acceleration
            minimum = min(minimum, controller.collision.minimum(controller.q)[1])
    if enabled:
        print('release collision reversals', reversals, 'hand clearance', minimum)
        assert reversals < 30 and minimum >= .0029
    else:
        torso = np.array(history)[:, 1:3]
        swings = [np.ptp(torso[i:i+161], axis=0) - np.abs(torso[i+160] - torso[i]) for i in range(1201, len(torso) - 160)]
        maximum = np.max(swings)
        print('release maximum torso swing, deg', np.rad2deg(maximum))
        assert maximum < np.deg2rad(1.5)

print('All solver tests passed')
