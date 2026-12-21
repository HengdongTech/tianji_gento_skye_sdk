"""Scheme 6: bounded-lookahead, SDK-based whole-body IK. No ROS dependencies."""

from __future__ import annotations

import configparser
from dataclasses import dataclass
import time

import numpy as np
from replay_tcp_ik_realtime import ARM_SLICES
from replay_tcp_ik_realtime import SHOULDER
from replay_tcp_ik_realtime import WRIST_TO_FLANGE_MM
from replay_wholebody_ik_realtime import WholeBody
from replay_wholebody_ik_realtime import action_to_body
from replay_wholebody_ik_realtime import body_into_action

DT = 0.005
LOOKAHEAD = 8
BODY_STEP = np.array([3.0, 1.5, 1.5])  # mm, deg, deg
FINE = (-0.5, 0.5, -1, 1, -2, 2, -3, 3, -5, 5)
COARSE = (-10, 10, -20, 20, -45, 45, -90, 90, -135, 135, 180)


def unit(v):
    length = np.linalg.norm(v)
    if not np.isfinite(length) or length < 1e-8:
        raise ValueError("degenerate shoulder-wrist axis or elbow direction")
    return v / length


def transport(axis, direction, new_axis):
    """Minimal rotation between unit axes, then remove numerical axial drift."""
    dot = np.clip(axis @ new_axis, -1.0, 1.0)
    if dot < -0.999999:
        raise ValueError("ambiguous shoulder-wrist reversal")
    projected = direction - (direction @ new_axis) / (1 + dot) * (axis + new_axis)
    return unit(projected)


def arm_angles(action):
    return np.degrees(np.stack([action[sl] for sl in ARM_SLICES]))


def limits(ini):
    """21-D command units per second and per second². Never exceed the arm INI."""
    cfg = configparser.ConfigParser(interpolation=None)
    with open(ini, encoding="utf-8-sig") as f:
        cfg.read_file(f)
    vel = np.full(21, 1.5)  # previous test: 0.05 rad per 1/30 s
    acc = np.full(21, 5.0)
    for arm, sl in enumerate(ARM_SLICES):
        sections = [cfg[f"R.A{arm}.L{i}.BASIC"] for i in range(7)]
        vel[sl] = np.minimum(vel[sl], 0.8 * np.radians([s.getfloat("VelMax") for s in sections]))
        acc[sl] = 0.8 * np.radians([s.getfloat("AccMax") for s in sections])
    vel[16:], acc[16:] = [0.08, 0.7, 0.7, 0.8, 0.8], [0.3, 2, 2, 3, 3]
    vel[[7, 15]], acc[[7, 15]] = 6, 60
    if not np.isfinite([vel, acc]).all() or min(vel.min(), acc.min()) <= 0:
        raise ValueError("invalid velocity/acceleration limits")
    return vel, acc


@dataclass
class ArmState:
    q: np.ndarray
    dq: np.ndarray
    axis: np.ndarray
    direction: np.ndarray
    cost: float


class Planner:
    def __init__(self, args, initial, first):
        self.wb = WholeBody(args)
        self.arms = self.wb.arms
        self.min_gap = args.min_flange_gap_mm
        self.min_z = args.min_flange_z_mm
        self.body = np.clip(action_to_body(initial), self.wb.lo, self.wb.hi)
        self.check_path(initial[None, :], start=True)
        self.states = []
        bases = self.wb.bases(self.body)
        targets = self.targets(first)
        lengths = []
        for arm, base in enumerate(bases):
            local = np.linalg.inv(base) @ targets[arm]
            q = arm_angles(initial)[arm]
            phi, seed = self.arms.start_phi(arm, local, q)
            if np.max(np.abs(seed - q)) > 5:
                raise ValueError("first IK solution too far from start")
            v, w = self.arms.basis(local)
            self.states.append(ArmState(q, np.zeros(7), np.cross(v, w), np.cos(phi) * v + np.sin(phi) * w, 0))
            lengths.append(float(np.linalg.norm(local[:3, 3] - SHOULDER)))
        status = self.wb.robot.set_skye_body_condition(self.body.tolist(), [1.0] * 3, lengths[0], 1.0, lengths[1], 1.0)
        if status != 0:
            raise RuntimeError(f"SDK body configuration failed: {status}")

    def targets(self, action):
        return self.wb.hands(action_to_body(action), *arm_angles(action))

    def check_path(self, path, *, start=False):
        if not np.isfinite(path).all():
            raise ValueError("non-finite command")
        if np.any(abs(np.degrees(path[:, 19:])) > [30, 20]):
            raise ValueError("head outside replay envelope")
        if np.any(path[:, [7, 15]] < -1e-10) or np.any(path[:, [7, 15]] > 1 + 1e-10):
            raise ValueError("gripper outside [0, 1]")
        # NewHome feedback may sit a fraction of a degree above nominal zero.
        tolerance = np.array([0, 0.1, 0]) if start else 1e-8
        body = action_to_body(path)
        if np.any(body < self.wb.lo - tolerance) or np.any(body > self.wb.hi + tolerance):
            raise ValueError("torso outside operational envelope")
        for arm, sl in enumerate(ARM_SLICES):
            q = np.degrees(path[:, sl])
            wrist = np.abs(q[:, 6]) + 1.025 * np.abs(q[:, 5])
            if (
                np.any(q > self.arms.hi[arm])
                or np.any(q < self.arms.lo[arm])
                or np.any(wrist > 110.5 - self.arms.margin)
            ):
                raise ValueError(f"arm {arm} limit violation on interpolated path")
        if self.min_gap is not None or self.min_z is not None:
            # Operational guards in the world frame, not a link collision model.
            for cmd in path:
                left, right = (t[:3, 3] for t in self.targets(cmd))
                if not np.isfinite([left, right]).all():
                    raise ValueError("non-finite FK")
                if self.min_gap is not None and np.linalg.norm(left - right) < self.min_gap:
                    raise ValueError("flanges too close")
                if self.min_z is not None and min(left[2], right[2]) < self.min_z:
                    raise ValueError("flange below workspace floor")

    def track(self, arm, local):
        prev = self.states[arm]
        axis = unit(local[:3, 3] - WRIST_TO_FLANGE_MM * local[:3, 2] - SHOULDER)
        direction = transport(prev.axis, prev.direction, axis)
        v, w = self.arms.basis(local)
        center = np.arctan2(direction @ w, direction @ v)
        best = None
        for offsets in ((0,), FINE, COARSE):
            for off in offsets:
                phi = center + np.radians(off)
                q = self.arms.solve(arm, local, prev.q, phi)
                if q is None or not np.isfinite(q).all():
                    continue
                dq = q - prev.q
                step = np.max(np.abs(dq))
                if step > self.arms.step_limit:
                    continue
                margin = min(
                    np.min(self.arms.hi[arm] - q),
                    np.min(q - self.arms.lo[arm]),
                    110.5 - self.arms.margin - abs(q[6]) - 1.025 * abs(q[5]),
                )
                cost = step + 0.5 * np.max(np.abs(dq - prev.dq)) + 0.035 * abs(off) + 1 / (margin + 0.5)
                if best is None or cost < best.cost:
                    best = ArmState(q, dq, axis, np.cos(phi) * v + np.sin(phi) * w, cost)
            if best is not None and (offsets is FINE or best.cost < 1.4):
                break
        return best

    def solve(self, action):
        targets = self.targets(action)
        raw = self.wb.robot.skye_body_inverse_kinematics_with_ref(
            self.body.tolist(), *(target[:3, 3].tolist() for target in targets)
        )
        if isinstance(raw, int) or not np.isfinite(raw).all():
            raise RuntimeError(f"body IK failed: {raw}")
        delta = 0.3 * (np.clip(raw, self.wb.lo, self.wb.hi) - self.body)
        want = self.body + np.clip(delta, -BODY_STEP, BODY_STEP)
        best = None
        # Evaluate both arms together. Expand the search only for difficult frames.
        candidates = [want, self.body, (self.body + want) / 2]
        candidates.extend(want + sign * d for d in np.diag(BODY_STEP * 0.4) for sign in (-1, 1))
        for idx, candidate in enumerate(candidates):
            if idx == 2 and best is not None and best[0] < 3.5:
                break
            if np.any(np.abs(candidate - self.body) > BODY_STEP + 1e-8):
                continue
            body = np.clip(candidate, self.wb.lo, self.wb.hi)
            states = []
            for arm, base in enumerate(self.wb.bases(body)):
                state = self.track(arm, np.linalg.inv(base) @ targets[arm])
                if state is None:
                    break
                states.append(state)
            if len(states) != 2:
                continue
            costs = [s.cost for s in states]
            score = max(costs) + 0.3 * sum(costs) + 2 * np.linalg.norm((body - want) / BODY_STEP)
            if best is None or score < best[0]:
                best = score, body, states
        if best is None:
            raise RuntimeError("no simultaneous solution within hard joint-step and position limits")
        _, self.body, self.states = best
        cmd = np.array(action, dtype=np.float64)
        body_into_action(cmd, self.body)
        for sl, state in zip(ARM_SLICES, self.states, strict=True):
            cmd[sl] = np.radians(state.q)
        actual = self.targets(cmd)
        pos = max(np.linalg.norm(x[:3, 3] - y[:3, 3]) for x, y in zip(actual, targets, strict=True))
        rot = max(
            np.degrees(np.arccos(np.clip(((x[:3, :3] * y[:3, :3]).sum() - 1) / 2, -1, 1)))
            for x, y in zip(actual, targets, strict=True)
        )
        if not np.isfinite([pos, rot]).all() or pos > 1 or rot > 0.5:
            raise RuntimeError("world-frame FK verification failed")
        return cmd, pos, rot


def retime(points, ticks, initial_velocity, vel, acc):
    """C1 monotone Hermite segments. Check analytic extrema, not just keyframes."""
    delta = np.diff(points, axis=0)
    ticks = np.maximum(ticks, np.ceil(np.max(abs(delta) / vel, axis=1) / DT)).astype(int)
    for _ in range(12):
        t = ticks[:, None] * DT
        s = delta / t
        v = np.zeros_like(points)
        v[0] = initial_velocity
        # Bound tangents by 1.5 times each adjacent secant for monotonicity.
        a, b = s[:-1], s[1:]
        v[1:-1] = np.where(
            a * b > 0, np.sign(a) * np.minimum((abs(a) + abs(b)) / 2, 1.5 * np.minimum(abs(a), abs(b))), 0
        )
        if np.any(abs(v[0]) > 1.5 * abs(s[0]) + 1e-10) or np.any(v[0] * s[0] < -1e-12):
            return None
        # v(u) = v0 + B*u + C*u²; acceleration is linear in u.
        linear = 6 * s - 4 * v[:-1] - 2 * v[1:]
        quadratic = 3 * (v[:-1] + v[1:] - 2 * s)
        u = np.clip(np.divide(-linear, 2 * quadratic, out=np.zeros_like(linear), where=quadratic != 0), 0, 1)
        peak_v = np.maximum(np.maximum(abs(v[:-1]), abs(v[1:])), abs(v[:-1] + u * (linear + u * quadratic)))
        peak_a = np.maximum(abs(linear), abs(linear + 2 * quadratic)) / t
        scale = np.max(np.maximum(peak_v / vel, np.sqrt(peak_a / acc)), axis=1)
        if scale.max() <= 1 + 1e-9:
            return ticks, v
        ticks = np.maximum(ticks, np.ceil(ticks * scale).astype(int))
    return None


def interpolate(start, end, v0, v1, ticks):
    u = np.arange(1, ticks + 1)[:, None] / ticks
    path = start + (end - start) * u**2 * (3 - 2 * u) + ticks * DT * u * (1 - u) * ((1 - u) * v0 - u * v1)
    path[-1] = end
    return path


def segments(args, initial, actions, deadlines):
    """Only a small rolling window is planned. Every committed endpoint is exact."""
    initial = np.asarray(initial, dtype=np.float64)
    actions = np.asarray(actions, dtype=np.float64)
    planner = Planner(args, initial, actions[0])
    vel, acc = limits(args.arm_ini)
    planned_ticks = np.diff(np.rint(deadlines / DT).astype(int), prepend=-1)
    points, info = [initial], []
    velocity = np.zeros(21)
    previous = None
    for i in range(len(actions)):
        while len(info) < LOOKAHEAD and i + len(info) < len(actions):
            j = i + len(info)
            t0 = time.perf_counter()
            try:
                cmd, pos, rot = planner.solve(actions[j])
            except Exception as exc:
                raise RuntimeError(f"IK frame {j}: {exc}") from exc
            points.append(cmd)
            info.append(((time.perf_counter() - t0) * 1000, pos, rot))
        ticks = np.maximum(1, planned_ticks[i : i + len(info)])
        plan = retime(np.stack(points), ticks, velocity, vel, acc)
        if plan is None:
            # Previous suffix is feasible and ends at rest. Do not invalidate an
            # already committed boundary velocity when adding a new waypoint.
            if previous is None or not len(previous[0]):
                raise RuntimeError(f"no feasible timing at frame {i}")
            old_ticks, old_v = previous
            if len(old_ticks) < len(info):
                extra = retime(np.stack(points[-2:]), ticks[-1:], old_v[-1], vel, acc)
                if extra is None:
                    raise RuntimeError(f"cannot extend trajectory at frame {i}")
                plan = np.r_[old_ticks, extra[0]], np.vstack((old_v, extra[1][1:]))
            else:
                plan = previous
        durations, v = plan
        path = interpolate(points[0], points[1], v[0], v[1], durations[0])
        planner.check_path(path, start=(i == 0))
        yield i, path, info.pop(0)
        previous = durations[1:], v[1:]
        velocity = v[1]
        points.pop(0)
