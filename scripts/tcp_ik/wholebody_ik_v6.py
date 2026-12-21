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
VELOCITY_EPS = 1e-10  # Roundoff when intersecting reachable knot velocities.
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


def _reachable(delta, ticks, boundary, vel, acc):
    """Project a feasible velocity interval across a cubic, in either direction.

    The quadratic velocity has Bezier controls x, 3s-x-y, y, where x and y
    are endpoint velocities and s is the secant. Splitting it at 1/2 gives
    inner controls (3s-y)/2 and (3s-x)/2 and their mean. Bounding these and
    x,y to the signed speed range ensures monotone travel over the entire tick span.
    """
    duration = ticks * DT
    s = delta / duration
    h = acc * duration / 2
    signed_limit = np.sign(s) * vel
    low, high = np.minimum(0, signed_limit), np.maximum(0, signed_limit)
    low, high = np.maximum(low, 3 * s - 2 * high), np.minimum(high, 3 * s - 2 * low)
    xmin = np.maximum(low, boundary[0])
    xmax = np.minimum(high, boundary[1])
    # Acceleration is linear: |3s-2x-y| and |3s-x-2y| must both be <= h.
    # Eliminate x in [xmin,xmax]. The inequalities are symmetric in x,y.
    ymin = np.maximum(np.maximum(low, s - h), np.maximum((3 * s - h - xmax) / 2, 3 * s - h - 2 * xmax))
    ymax = np.minimum(np.minimum(high, s + h), np.minimum((3 * s + h - xmin) / 2, 3 * s + h - 2 * xmin))
    return np.where(xmin > xmax + VELOCITY_EPS, np.inf, ymin), ymax


def retime(points, ticks, initial_velocity, vel, acc, previous_ticks):
    """Shorten a rolling window on ONE clock and commit only its first segment.

    Reuse the uncommitted, feasible suffix. Each newly appended segment can
    always start and end at rest (peak speed 1.5|s|, acceleration 6|s|/T).
    """
    delta = np.diff(points, axis=0)
    travel = np.max(abs(delta) / vel, axis=1)
    minimum = np.maximum(ticks, np.ceil(travel / DT).astype(int))
    rest_time = np.maximum(1.5 * travel, np.sqrt(6 * np.max(abs(delta) / acc, axis=1)))
    durations = np.maximum(minimum, np.ceil(rest_time / DT).astype(int))
    durations[: len(previous_ticks)] = previous_ticks

    # Prefix reachability for the current (unshortened) durations.
    prefix = [(initial_velocity, initial_velocity)]
    for j in range(len(delta) - 1):
        prefix.append(_reachable(delta[j], durations[j], prefix[-1], vel, acc))

    # From a stoppable window end, shorten each segment only if every channel
    # can still join the prefix. Test all integer tick counts in parallel.
    zero = np.zeros_like(initial_velocity)
    suffix = (zero, zero)
    for j in reversed(range(len(delta))):
        candidates = np.arange(minimum[j], durations[j] + 1)
        lo, hi = _reachable(delta[j], candidates[:, None], suffix, vel, acc)
        feasible = np.all(np.maximum(lo, prefix[j][0]) <= np.minimum(hi, prefix[j][1]) + VELOCITY_EPS, axis=1)
        if not feasible.any():
            raise RuntimeError(f"no synchronized timing for window segment {j}")
        index = int(feasible.argmax())
        durations[j] = candidates[index]
        if j:
            suffix = lo[index], hi[index]

    # The knot must be reachable from the committed velocity AND still allow
    # the remaining segments to stop. Prefer smooth through-motion on each axis.
    lo, hi = _reachable(delta[0], durations[0], prefix[0], vel, acc)
    lo, hi = np.maximum(lo, suffix[0]), np.minimum(hi, suffix[1])
    if np.any(lo > hi + VELOCITY_EPS):
        raise RuntimeError("inconsistent boundary velocity")
    s = delta[0] / (durations[0] * DT)
    following = delta[1] / (durations[1] * DT) if len(delta) > 1 else zero
    preferred = np.divide(2 * s * following, s + following, out=zero.copy(), where=s * following > 0)
    return durations, np.clip(preferred, lo, hi)


def verify_motion(delta, ticks, v0, v1, vel, acc):
    """Independently verify continuous extrema before committing a segment."""
    duration = ticks * DT
    s = delta / duration
    linear = 6 * s - 4 * v0 - 2 * v1
    quadratic = 3 * (v0 + v1 - 2 * s)
    u = np.clip(np.divide(-linear, 2 * quadratic, out=np.zeros_like(linear), where=quadratic != 0), 0, 1)
    peak_v = np.maximum(np.maximum(abs(v0), abs(v1)), abs(v0 + u * (linear + u * quadratic)))
    peak_a = np.maximum(abs(linear), abs(linear + 2 * quadratic)) / duration
    if not (np.all(peak_v <= vel + 1e-8) and np.all(peak_a <= acc + 1e-8)):
        raise RuntimeError("continuous velocity or acceleration bound violated")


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
    previous_ticks = np.empty(0, dtype=int)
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
        try:
            durations, v_next = retime(np.stack(points), ticks, velocity, vel, acc, previous_ticks)
            verify_motion(points[1] - points[0], durations[0], velocity, v_next, vel, acc)
            path = interpolate(points[0], points[1], velocity, v_next, durations[0])
            if not np.array_equal(path[-1], points[1]):
                raise RuntimeError("interpolation missed the shared target")
            planner.check_path(path, start=(i == 0))
        except (ValueError, RuntimeError) as exc:
            raise RuntimeError(f"trajectory frame {i}: {exc}") from exc
        yield i, path, info.pop(0)
        previous_ticks = durations[1:]
        velocity = v_next
        points.pop(0)
