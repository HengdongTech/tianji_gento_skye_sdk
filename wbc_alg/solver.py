"""Two-level velocity WBC in model-world coordinates."""
from dataclasses import dataclass

import daqp
import numpy as np
from robot import Robot, pose_error


@dataclass
class Params:
    collision: bool = False  # Self-collision avoidance.
    d_act: float = 0.15  # Pairs closer than this enter the QP, m.
    d_safe: float = 0.020  # Safe distance, m.
    d_safe_hand: float = 0.005  # Safe distance between the two hands, m.
    d_stop: float = 0.010  # Final guard distance, m.
    d_stop_hand: float = 0.003  # Final guard distance between the two hands, m.
    col_push: float = 5.0  # Push-out gain below the safe distance, 1/s.
    col_push_speed: float = 0.02  # Largest push-out speed, m/s.
    kp: float = 40.0  # Pose feedback gain, 1/s.
    gamma: float = 20.0  # Position and wrist CBF gain, 1/s.
    pos_scale: float = 10.0  # Position task row scale.
    rot_scale: float = 1.0  # Rotation task row scale.
    passes: int = 2  # Linearizations per step.
    pass_tol: float = 1e-6  # Skip further passes below this pose error, m or rad.
    eps: float = 1e-6  # Level-one regularization.
    w1: float = 0.01  # Level-one velocity smoothing.
    w1_far: float = 10.0  # The same when a hand is held far from its target (blocked or out of reach).
    w2: float = 1.0  # Level-two velocity smoothing.
    k_pref: float = 2.0  # Preferred posture gain, 1/s.
    k_m: float = 1.0  # Manipulability gradient gain.
    m_ref: float = 0.04  # Manipulability gradient normalization.
    m_low: float = 0.015  # Full manipulability gradient below this value.
    m_high: float = 0.030  # Zero manipulability gradient above this value.
    svd_tol: float = 1e-6  # Relative singular value cutoff.
    relax: float = 1e-7  # Level-two constraint relaxation.
    acc_scale: float = 1.0  # Zero disables acceleration limits.
    ramp_time: float = 0.1  # Time to build acceleration from zero to its limit in gentle mode, s; zero disables.
    guard_hold: float = 0.2  # Gentle mode fades out over this time after collision avoidance last acted, s.
    still_lin: float = 0.01  # Targets slower than this are treated as still, m/s.
    still_rot: float = 0.05  # Targets slower than this are treated as still, rad/s.
    arm_acc_deg: tuple = (450., 450., 900., 900., 900., 900., 900.)
    lift_acc: float = 1.5
    brake_scale: float = 0.9  # Plan braking below the limit; one 5 ms step needs up to 5% more than the continuous formula.
    pitch_acc_deg: float = 400.0
    yaw_acc_deg: float = 400.0
    a_fb_lin: float = 2.0
    a_fb_rot: float = 6.0
    v_fb_lin: float = 0.3  # Largest catch-up speed, m/s.
    v_fb_rot: float = 1.0  # Largest catch-up speed, rad/s.
    arm_speed_deg: float = 144.0  # Arm speed limit, deg/s.
    lift_speed: float = 0.25  # Lift speed limit, m/s.
    pitch_speed_deg: float = 75.0  # Pitch speed limit, deg/s.
    yaw_speed_deg: float = 55.0  # Yaw speed limit, deg/s.
    arm_margin_deg: float = 1.5  # Arm position-limit margin, deg.
    wrist_limit_deg: float = 110.5  # Unshrunk wrist coupling limit, deg.
    wrist_margin_deg: float = 1.5  # Wrist coupling margin, deg.
    wrist_ratio: float = 1.025  # J6 coefficient in wrist coupling.
    lift_min: float = 0.430  # Minimum lift position, m.
    lift_max: float = 0.665  # Maximum lift position, m.
    pitch_min_deg: float = -60.0  # Minimum pitch, deg.
    pitch_max_deg: float = 0.0  # Maximum pitch, deg.
    yaw_min_deg: float = -28.0  # Minimum yaw, deg.
    yaw_max_deg: float = 28.0  # Maximum yaw, deg.
    arm_min_deg: tuple = (-170., -98., -170., -145., -170., -60., -90.)  # Arm lower limits, deg.
    arm_max_deg: tuple = (170., 98., 170., 60., 170., 60., 90.)  # Arm upper limits, deg.
    lift_weight: float = 12.0  # Lift posture metric weight.
    torso_weight: float = 1.0  # Pitch and yaw posture metric weight.
    arm_weight: float = 0.1  # Arm posture metric weight.
    det_guard: float = 1e-16  # Determinant cutoff for gradient evaluation.


def braking_bound(h, a, gamma):
    """Maximum velocity toward a limit at distance h."""
    h = np.asarray(h)
    return np.where(h <= a / gamma**2, gamma * h,
                    np.sqrt(2 * a * np.maximum(h - a / (2 * gamma**2), 0)))


def qp(H, f, A, upper, lower):
    a = lambda x: np.ascontiguousarray(x, dtype=np.float64)
    try:
        x, _, flag, _ = daqp.solve(a(H), a(f), a(A), a(upper), a(lower), primal_tol=1e-9, dual_tol=1e-9)
        return x if flag == 1 and np.all(np.isfinite(x)) else None
    except (ValueError, RuntimeError):
        return None


class WBC(Robot):
    def __init__(self, q0, params=None):
        self.p = params if params is not None else Params()
        p = self.p
        super().__init__()
        self.det_guard = p.det_guard
        self.lo = np.r_[p.lift_min, np.deg2rad([p.pitch_min_deg, p.yaw_min_deg]), np.tile(np.deg2rad(np.array(p.arm_min_deg) + p.arm_margin_deg), 2)]
        self.hi = np.r_[p.lift_max, np.deg2rad([p.pitch_max_deg, p.yaw_max_deg]), np.tile(np.deg2rad(np.array(p.arm_max_deg) - p.arm_margin_deg), 2)]
        self.speed = np.r_[p.lift_speed, np.deg2rad([p.pitch_speed_deg, p.yaw_speed_deg]), np.full(14, np.deg2rad(p.arm_speed_deg))]
        self.acc = p.acc_scale * np.r_[p.lift_acc, np.deg2rad([p.pitch_acc_deg, p.yaw_acc_deg]), np.tile(np.deg2rad(p.arm_acc_deg), 2)]
        self.weights = np.r_[p.lift_weight, p.torso_weight, p.torso_weight, np.full(14, p.arm_weight)]
        self.C = np.zeros((8, 17))
        for arm in range(2):
            for k, (a, b) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
                self.C[4 * arm + k, 3 + 7 * arm + 5:3 + 7 * arm + 7] = [a * p.wrist_ratio, b]
        self.wrist_limit = np.deg2rad(p.wrist_limit_deg - p.wrist_margin_deg)
        self.q = np.array(q0, dtype=float, copy=True)
        self.q[:3] = np.clip(self.q[:3], self.lo[:3], self.hi[:3])
        self.q_pref = self.q.copy()
        self.qd_prev = np.zeros(17)
        self.a_prev = np.zeros(17)  # Last executed acceleration as a fraction of self.acc.
        self.guard = 0.
        self.near_singular = 0.
        self.fail1 = self.fail2 = self.acc_relaxed = 0
        self.qd1 = np.zeros(17)
        self.col_active = self.col_stop = 0
        if p.collision:
            from collision import SelfCollision
            self.collision = SelfCollision()

    def kinematics(self, q=None):
        return super().kinematics(self.q if q is None else q)

    def bounds(self):
        p = self.p
        if p.acc_scale > 0:
            lo = np.clip(-braking_bound(self.q - self.lo, p.brake_scale * self.acc, p.gamma), -self.speed, self.speed)
            hi = np.clip(braking_bound(self.hi - self.q, p.brake_scale * self.acc, p.gamma), -self.speed, self.speed)
            d = braking_bound(self.wrist_limit - self.C @ self.q, np.deg2rad(900) * p.brake_scale * p.acc_scale, p.gamma)
        else:
            lo = np.clip(p.gamma * (self.lo - self.q), -self.speed, self.speed)
            hi = np.clip(p.gamma * (self.hi - self.q), -self.speed, self.speed)
            d = p.gamma * (self.wrist_limit - self.C @ self.q)
        return lo, hi, d

    def step(self, target, target_prev, dt):
        p = self.p
        assert dt > 0 and p.gamma * dt <= 1
        poses, J = self.kinematics()
        e0 = np.array([pose_error(poses[i], target_prev[i]) for i in range(2)])
        fb = min(p.kp, 1 / dt) * e0
        if p.acc_scale > 0:
            for hand in range(2):
                for sl, a_fb, v_fb in ((slice(0, 3), p.a_fb_lin, p.v_fb_lin), (slice(3, 6), p.a_fb_rot, p.v_fb_rot)):
                    norm = np.linalg.norm(e0[hand, sl])
                    if norm:
                        fb[hand, sl] *= min(1., min(np.sqrt(2 * a_fb * norm), v_fb) / np.linalg.norm(fb[hand, sl])) if np.linalg.norm(fb[hand, sl]) else 1.
        r = (e0 - dt * fb).ravel()
        far = np.clip((max(np.linalg.norm(e0[:, :3], axis=1).max() / .02, np.linalg.norm(e0[:, 3:], axis=1).max() / .2) - .5) / .5, 0, 1)
        self.smooth = p.w1 + (max(p.w1_far, p.w1) - p.w1) * far
        ff = np.array([pose_error(target_prev[i], target[i]) / dt for i in range(2)])
        v = (ff + fb).ravel()
        base_lo, base_hi, d = self.bounds()
        wrist_C = self.C
        if p.collision:
            self.guard = max(0, self.guard - dt / p.guard_hold)
            ids, distances, gradients = self.collision.query(self.q, p.d_act)
            hand = self.collision.hand[ids]
            h = distances - np.where(hand, p.d_safe_hand, p.d_safe)
            bound = np.where(h > 0, p.gamma * h, np.maximum(p.col_push * h, -p.col_push_speed))
            stop_mask = (h > 0) & (p.acc_scale > 0)
            if p.acc_scale > 0:
                accel = p.brake_scale * self.acc
                stop_rows = -gradients[stop_mask] * (dt + np.abs(self.qd_prev) / accel)
                stop_bound = h[stop_mask] - gradients[stop_mask] @ (self.qd_prev * np.abs(self.qd_prev) / (2 * accel))
                # The same stopping-distance rows for the wrist coupling, so stop_safe rarely has to brake the whole body for it.
                stop_rows = np.vstack((stop_rows, wrist_C * (dt + np.abs(self.qd_prev) / accel)))
                stop_bound = np.r_[stop_bound, self.wrist_limit - wrist_C @ self.q + wrist_C @ (self.qd_prev * np.abs(self.qd_prev) / (2 * accel))]
            else:
                stop_rows = np.empty((0, 17)); stop_bound = np.empty(0)
            wrist_d = d.copy()
            self.C = np.vstack((wrist_C, -gradients, stop_rows))
            d = np.r_[wrist_d, bound, stop_bound]
        lo, hi = base_lo.copy(), base_hi.copy()
        if p.acc_scale > 0:
            # Gentle mode needs still targets and hands that have arrived or are at full stretch; a hand catching up keeps full acceleration.
            still = max(1 - far, self.near_singular) * np.clip(2 - max(np.linalg.norm(ff[:, :3], axis=1).max() / p.still_lin, np.linalg.norm(ff[:, 3:], axis=1).max() / p.still_rot), 0, 1)
            gentle = max(self.guard, still)
            up = down = 1
            if p.ramp_time > 0 and gentle > 0:
                inc = dt / p.ramp_time + 2 * (1 - gentle)
                stop = -np.clip(self.qd_prev / (self.acc * dt), -1, 1)
                # Full braking to zero always remains inside the acceleration box.
                up = np.minimum(np.maximum.reduce([self.a_prev + inc, stop, np.zeros(17)]), 1)
                down = np.minimum(np.maximum.reduce([-self.a_prev + inc, -stop, np.zeros(17)]), 1)
            lo = np.maximum(lo, self.qd_prev - down * self.acc * dt)
            hi = np.minimum(hi, self.qd_prev + up * self.acc * dt)
            empty = lo > hi
            self.acc_relaxed += int(np.count_nonzero(empty))
            # Limits ask for harder braking than allowed: brake as hard as the acceleration limit permits.
            lo[empty] = hi[empty] = np.clip(np.clip(self.qd_prev, base_lo, base_hi), self.qd_prev - self.acc * dt, self.qd_prev + self.acc * dt)[empty]
        g = self.manip_push(J)
        qd = None
        fallback = False
        stopped = False
        for k in range(p.passes):
            if k:
                poses, J = self.kinematics(self.q + dt * qd)
                e = np.concatenate([pose_error(poses[i], target[i]) for i in range(2)])
                if np.abs(e - r).max() < p.pass_tol:
                    break
                v = J.reshape(12, 17) @ qd + (e - r) / dt
            new = self.solve_levels(J, v, lo, hi, d, g, exact_box=p.acc_scale > 0 and not fallback)
            if new is None and (p.acc_scale > 0 or p.collision) and not fallback:
                if p.collision:
                    keep = stop_bound >= 0
                    self.C = np.vstack((wrist_C, -gradients, stop_rows[keep]))
                    d = np.r_[wrist_d, np.maximum(bound, 0), stop_bound[keep]]
                    new = self.solve_levels(J, v, lo, hi, d, g, exact_box=True)
                    if new is None:
                        self.fail1 += 1
                        qd = self.full_brake(dt)
                        self.col_stop += 1
                        self.guard = 1.
                        stopped = True
                        break
                    qd = new
                    continue
                fallback = True
                self.acc_relaxed += 1
                lo, hi = base_lo, base_hi
                new = self.solve_levels(J, v, lo, hi, d, g)
            if new is None:
                self.fail1 += 1
                break
            qd = new
        if p.collision:
            if qd is not None and len(d) > len(wrist_C) and np.any(self.C[len(wrist_C):] @ qd >= d[len(wrist_C):] - 1e-6):
                self.col_active += 1
                self.guard = 1.
            self.C = wrist_C
        if qd is None:
            self.qd1 = np.zeros(17); self.qd_prev = self.qd1.copy()
            self.a_prev = np.zeros(17)
            return self.qd1.copy()
        if p.collision:
            if not stopped and not self.stop_safe(qd, dt, ids, distances):
                qd = self.full_brake(dt)
                self.col_stop += 1
                self.guard = 1.
        self.q += dt * qd
        if p.acc_scale > 0:
            self.a_prev = (qd - self.qd_prev) / (self.acc * dt)
        self.qd_prev = qd.copy()
        return qd

    def full_brake(self, dt):
        """Next velocity on the braking path stop_safe checked. Do not clip it: joint limits already leave room for this braking."""
        return np.sign(self.qd_prev) * np.maximum(np.abs(self.qd_prev) - self.p.brake_scale * self.acc * dt, 0)

    def stop_safe(self, qd, dt, ids, current):
        """Take qd for one step, then brake every joint: do all pairs keep their distance and all joints stay within limits?"""
        p = self.p
        # Every pair counts, however far apart it is now: two fast hands need more room to stop than any fixed radius.
        threshold = np.where(self.collision.hand, p.d_stop_hand, p.d_stop)
        threshold[ids] = np.minimum(threshold[ids], current)
        pairs = np.arange(len(threshold)); look = .05
        margin = lambda q, i: self.collision.distances(q, i, max(p.d_stop, p.d_stop_hand) + look) - threshold[i]
        q1 = self.q + dt * qd
        if p.acc_scale > 0:
            # Exactly the braking steps that would be executed: after k of them joint j has moved k*v - k(k+1)/2*a*dt.
            step = p.brake_scale * self.acc * dt
            count = np.floor(np.abs(qd) / step)
            k = np.minimum(np.arange(int(count.max()) + 1)[:, None], count)
            moved = dt * (k * np.abs(qd) - k * (k + 1) / 2 * step)
            limit = np.r_[.007, np.full(16, np.deg2rad(2))]
            picks = [0]
            while picks[-1] < len(moved) - 1:
                near = np.flatnonzero(np.all(moved - moved[picks[-1]] <= limit, axis=1))
                picks.append(max(near[-1], picks[-1] + 1))
            path = q1 + np.sign(qd) * moved
            # Joint and wrist limits along the same path: one wrist joint can stop first and let the coupled angle grow.
            limits = np.vstack((np.eye(17), -np.eye(17), self.C)); bound = np.r_[self.hi, -self.lo, np.full(len(self.C), self.wrist_limit)]
            if np.any(path @ limits.T > np.maximum(bound, limits @ self.q) + 1e-9):
                return False
            left = 0; m_left = margin(path[0], pairs)
            if m_left.min() < -1e-12:
                return False
            for right in picks[1:]:
                m_right = margin(path[right], pairs)
                if m_right.min() < -1e-12:
                    return False
                close = np.flatnonzero(np.minimum(m_left, m_right) < look)
                # Pairs that are close at either end: look at every step in between.
                if len(close) and any(margin(path[i], close).min() < -1e-12 for i in range(left + 1, right)):
                    return False
                left, m_left = right, m_right
            return True
        return margin(q1, pairs).min() >= -1e-12

    def manip_push(self, J):
        p = self.p
        ms, grad = self.manipulability(J)
        s = np.clip((p.m_high - ms) / (p.m_high - p.m_low), 0, 1)
        s = s * s * (3 - 2 * s)
        self.near_singular = s.max()
        return grad * np.r_[np.zeros(3), np.repeat(s, 7)] * (p.k_m / p.m_ref)

    def solve_levels(self, J, v, lo, hi, d, g, exact_box=False):
        p = self.p
        scale = np.tile([p.pos_scale] * 3 + [p.rot_scale] * 3, 2)
        A = J.reshape(12, 17) * scale[:, None]; v = v * scale
        q1 = qp(A.T @ A + (p.eps + self.smooth) * np.eye(17), -A.T @ v - self.smooth * self.qd_prev, self.C, np.r_[hi, d], np.r_[lo, np.full(len(d), -np.inf)])
        if q1 is None:
            return None
        self.qd1 = q1.copy(); self.task_J = A
        _, sv, vh = np.linalg.svd(A, full_matrices=True)
        N = vh[np.count_nonzero(sv > p.svd_tol * sv[0]):].T
        if not N.shape[1]:
            return q1
        # A nearly straight arm cannot follow the posture pull and would bounce at full stretch.
        pref = p.k_pref * (1 - self.near_singular) * (self.q_pref - self.q)
        H = N.T @ ((1 + p.w2) * self.weights[:, None] * N)
        f = N.T @ (self.weights * ((1 + p.w2) * q1 - pref - p.w2 * self.qd_prev) - g)
        B = np.vstack((N, self.C @ N))
        box_relax = 0 if exact_box else p.relax
        z = qp(H, f, B, np.r_[hi - q1 + box_relax, d - self.C @ q1 + p.relax], np.r_[lo - q1 - box_relax, np.full(len(d), -np.inf)])
        if z is None:
            self.fail2 += 1
            return q1
        return q1 + N @ z
