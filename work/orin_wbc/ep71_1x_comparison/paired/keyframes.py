"""Controlled approximation of Scheme 5 at 30 Hz. Emit JSON only.
.venv/bin/python -B work/orin_wbc/ep71_1x_comparison/paired/keyframes.py
"""
import json
import os
import sys
from types import SimpleNamespace

sys.dont_write_bytecode = True
from compare import HERE, Robot, Scheme5, Rotation, load, np, measure
from scipy.spatial.transform import Slerp
from replay_interp_200hz import publish_keyframe

RATE = 30.
CONTROL = 200.
LIMITS = np.r_[.01, np.full(16, .05)]


def lerp(t, source, dest):
    return np.column_stack([np.interp(dest, t, axis) for axis in source.T])


def sample(t, target, grid):
    result = np.tile(np.eye(4), (len(grid), 2, 1, 1))
    for side in (0, 1):
        result[:, side, :3, 3] = lerp(t, target[:, side, :3, 3], grid)
        slerp = Slerp(t, Rotation.from_matrix(target[:, side, :3, :3]))
        result[:, side, :3, :3] = slerp(grid).as_matrix()
    return result


def solve(q0, goals):
    solver = Scheme5(q0, goals[0], reach=None)
    q = []
    try:
        for i, goal in enumerate(goals):
            solver.step(goal, goals[max(i-1, 0)], 1/RATE)
            q.append(solver.q.copy())
        return np.array(q), dict(ik_failed=solver.fail1, sdk_timeouts=solver.fail2)
    finally:
        solver.close()


class NumericalSink:
    """No ROS. Reproduce the componentwise clamp in ReplayClient.publish_action."""
    def __init__(self, seed):
        self.args = SimpleNamespace(max_angular_step=.05, max_lift_step=.01, max_gripper_step=.2)
        self.previous = seed.copy()
        self.times, self.raw, self.limited, self.clipped = [], [], [], []

    def capture_time(self, _node, time, _halt):
        self.times.append(time)
        return True

    def publish_action(self, q):
        step = np.r_[self.args.max_lift_step, np.full(16, self.args.max_angular_step)]
        delta = q - self.previous
        self.raw.append(q.copy())
        self.clipped.append(abs(delta) > step + 1e-12)
        self.previous = self.previous + np.clip(delta, -step, step)
        self.limited.append(self.previous.copy())


def summarize(model, q, targets):
    # Only score TCP in this branch; 5 ms nominal joint derivatives do not apply.
    out = measure(model, q, targets)[0]
    return dict(tcp=out["tcp"], over_1mm_or_0p5deg=out["ticks_over_1mm_or_0p5deg"])


def main():
    os.chdir(HERE)
    t, cmd, targets, info = load()
    t -= t[0]
    grid = np.arange(int(t[-1]*RATE)+1) / RATE
    goals = sample(t, targets, grid)
    q, solver = solve(cmd[0], goals)
    sink = NumericalSink(cmd[0])
    for i, now in enumerate(grid):
        # Each interpolated target starts from the previous *unclamped* IK result;
        # component limits are applied from the previous individually clamped sample.
        if not publish_keyframe(sink, sink.capture_time, [False], q[i-1] if i else cmd[0],
                                q[i], grid[i-1] if i else 0., now, CONTROL):
            raise RuntimeError("Numerical interpolation stopped early")
    steps = round(CONTROL / RATE)
    stamps = np.array(sink.times)
    raw, limited, clipped = map(np.asarray, [sink.raw, sink.limited, sink.clipped])
    assert steps == 7 and len(stamps) == (len(grid)-1)*steps + 1
    assert np.allclose(stamps[::steps], grid) and np.allclose(raw[::steps], q)
    assert np.all(abs(np.diff(limited, axis=0)) <= LIMITS/steps + 1e-12)
    assert np.allclose(lerp(stamps, raw, t), lerp(grid, q, t))
    model = Robot()
    delta = abs(np.diff(q, axis=0))
    report = dict(
        input_sha256=info["sha256"], playback_ticks=len(t), grid_hz=RATE, keyframes=len(grid),
        steps_per_interval=steps, virtual_samples=len(raw), trailing_hold_ms=(t[-1]-grid[-1])*1000,
        solver=solver,
        max_key_step=dict(arm_deg=float(np.degrees(delta[:, 3:]).max()),
                          arm_rad=float(delta[:, 3:].max()), lift_mm=float(delta[:, 0].max()*1000),
                          pitch_yaw_deg=float(np.degrees(delta[:, 1:3]).max())),
        limits=dict(angular_rad=.05, lift_m=.01,
                    excessive_key_deltas=int(np.any(delta > LIMITS + 1e-12, axis=1).sum()),
                    affected_intervals=int(clipped[1:].reshape(len(grid)-1,-1).any(axis=1).sum()),
                    clipped_samples=int(clipped.any(axis=1).sum()), clipped_axis_events=int(clipped.sum()),
                    clipped_samples_per_axis=clipped.sum(axis=0).tolist(),
                    maximum_joint_difference_deg=float(np.degrees(abs(limited[:,1:]-raw[:,1:])).max())),
        key_ik=summarize(model, q, goals),
        key_limited=summarize(model, limited[::steps], goals),
        before=summarize(model, lerp(stamps, raw, t), targets),
        after=summarize(model, lerp(stamps, limited, t), targets),
        notes=[
            "同一组 10 Hz 滤后双手目标，时间从首个正式拍起。位置线性、姿态 SLERP 采样至 30 Hz，末尾不足一帧时保持。",
            "按 WBC 首拍 cmd 选初始肘平面，使用 Scheme5(reach=None)，保留 602.2 mm 预检查及 200 ms SDK 超时。原实机脚本为 15 ms。",
            "复用原版 publish_keyframe 做内存插值，首点直接计一次，余段各 7 个子步。仅模拟 17 个关节的位置限步，忽略头、夹爪。",
            "before 和 after 均在原 WBC 目标时刻线性重采样关节，再按相同 URDF 正解。忽略调度、传输、碰撞和伺服响应。并非旧方案五实机数据。"
        ])
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
