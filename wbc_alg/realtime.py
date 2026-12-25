"""Streaming, model-frame hand pose controller; independent of ROS."""
import numpy as np
from scipy.spatial.transform import Rotation
from robot import Robot
from solver import Params, WBC
from target_filter import TargetFilter

DT = .005

def blend(a, b, u):
    u = float(np.clip(u, 0, 1))
    out = a.copy()
    out[:, :3, 3] = a[:, :3, 3] * (1-u) + b[:, :3, 3] * u
    delta = Rotation.from_matrix(b[:, :3, :3] @ a[:, :3, :3].transpose(0, 2, 1)).as_rotvec()
    out[:, :3, :3] = Rotation.from_rotvec(u * delta).as_matrix() @ a[:, :3, :3]
    return out

def validate(target):
    t = np.asarray(target, dtype=float)
    if t.shape != (2, 4, 4) or not np.isfinite(t).all():
        raise ValueError('target must be finite (2,4,4)')
    r = t[:, :3, :3]
    if not np.allclose(t[:, 3, :], [0, 0, 0, 1], atol=1e-6) or not np.allclose(r.transpose(0,2,1) @ r, np.eye(3), atol=1e-5) or not np.allclose(np.linalg.det(r), 1, atol=1e-5):
        raise ValueError('target contains an invalid rotation or transform')
    return t.copy()

def distance(a, b):
    return (np.linalg.norm(a[:, :3, 3]-b[:, :3, 3], axis=1).max(),
            np.linalg.norm(Rotation.from_matrix(b[:, :3, :3] @ a[:, :3, :3].transpose(0,2,1)).as_rotvec(), axis=1).max())

class Controller:
    def __init__(self, q_measured17, collision=False, cutoff=0.):  # cutoff in Hz; 0 is raw, no input filter
        q = np.asarray(q_measured17, dtype=float)
        if q.shape != (17,) or not np.isfinite(q).all(): raise ValueError('invalid measured joints')
        p = Params(collision=collision)
        lo = np.r_[p.lift_min, np.deg2rad([p.pitch_min_deg,p.yaw_min_deg]), np.tile(np.deg2rad(p.arm_min_deg),2)]
        hi = np.r_[p.lift_max, np.deg2rad([p.pitch_max_deg,p.yaw_max_deg]), np.tile(np.deg2rad(p.arm_max_deg),2)]
        tol = np.r_[.005, np.deg2rad([1,1]), np.zeros(14)]
        if np.any(q < lo-tol) or np.any(q > hi+tol): raise ValueError('start joints outside limits')
        self.w = WBC(q, p)
        self.w.q[:] = q
        self.acc = np.r_[p.lift_acc, np.deg2rad([p.pitch_acc_deg,p.yaw_acc_deg]), np.tile(np.deg2rad(p.arm_acc_deg),2)]
        self.speed = np.r_[p.lift_speed, np.deg2rad([p.pitch_speed_deg,p.yaw_speed_deg]), np.full(14,np.deg2rad(p.arm_speed_deg))]
        self.start = Robot().kinematics(q)[0]
        self.filtered = self.start.copy(); self.filter = TargetFilter(self.start, cutoff) if cutoff else None
        self.accepted = self.start.copy(); self.a = self.start.copy(); self.b = self.start.copy()
        self.arrival = None; self.begin = 0.; self.duration = .005
        self.stale = self.expired = False
        self.approach_duration = 0.; self.approach_start = None

    def approach(self, first_target):
        t = validate(first_target); d, angle = distance(self.start, t)
        if d > .30 or angle > np.deg2rad(60): raise ValueError('first target too far from start')
        self.a = self.start.copy(); self.b = t; self.accepted = t.copy()
        self.approach_duration = max(3., d/.08, angle/np.deg2rad(20))
        self.approach_start = None
        return self.approach_duration

    def interpolated(self, now):
        if self.approach_duration:
            if self.approach_start is None: self.approach_start = now
            u = np.clip((now-self.approach_start)/self.approach_duration, 0, 1)
            return blend(self.a, self.b, u**3*(10-15*u+6*u*u))
        return blend(self.a, self.b, (now-self.begin)/self.duration)

    def set_target(self, target, now):
        t = validate(target)
        d, angle = distance(self.accepted, t)
        if d > .25 or angle > np.deg2rad(60): raise ValueError('target jump too large')
        if not np.isfinite(now) or (self.arrival is not None and now <= self.arrival): raise ValueError('target time must increase')
        current = self.interpolated(now)
        interval = .005 if self.arrival is None else np.clip(now-self.arrival, .005, .2)
        self.a, self.b, self.begin, self.duration = current, t, now, interval
        self.accepted = t.copy(); self.arrival = now; self.approach_duration = 0.

    def step(self, now):
        if self.arrival is not None:
            self.stale = now-self.arrival > .2; self.expired = now-self.arrival > 2.
        target = self.interpolated(now)
        previous = self.filtered.copy(); self.filtered = self.filter.step(target, DT) if self.filter else target
        before = self.w.q.copy(); velocity = self.w.qd_prev.copy()
        try:
            self.w.step(self.filtered, previous, DT)
        except Exception:
            self.w.q[:] = before; self.w.qd_prev[:] = velocity
            raise
        v = (self.w.q-before)/DT
        if not np.isfinite(self.w.q).all() or np.any(np.abs(v) > self.speed+1e-7) or np.any(np.abs(v-velocity) > self.acc*DT+1e-6):
            self.w.q[:] = before; self.w.qd_prev[:] = velocity
            raise RuntimeError('solver exceeded joint motion limits')
        return self.w.q.copy()

    def brake(self):
        v = self.w.qd_prev.copy()
        if np.max(np.abs(v)) < 1e-12: return None
        v = np.sign(v)*np.maximum(0, np.abs(v)-.9*self.acc*DT)
        self.w.q[:] += v*DT; self.w.qd_prev[:] = v
        return self.w.q.copy()
