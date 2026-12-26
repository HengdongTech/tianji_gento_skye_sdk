"""Offline, paired kinematics only. From repository root run
.venv/bin/python -B work/orin_wbc/ep71_1x_comparison/paired/compare.py
"""
import hashlib
import json
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
SOURCE = HERE.parent / "data/trial._q14jw69"
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "wbc_alg"))
os.environ["OPENBLAS_NUM_THREADS"] = "1"

import numpy as np
from scipy.spatial.transform import Rotation
from scheme5_reach import Scheme5
from robot import Robot

DT = 0.005   # Per-step model used by the C++ solver. Not wall-clock feedback.
SCALE = np.r_[1000., np.full(16, 180 / np.pi)]
GROUPS = {"lift_mm": slice(0, 1), "pitch_deg": slice(1, 2), "yaw_deg": slice(2, 3),
          "left_arm_deg": slice(3, 10), "right_arm_deg": slice(10, 17),
          "arms_deg": slice(3, 17)}


def stats(x):
    return dict(mean=float(np.mean(x)), p95=float(np.percentile(x, 95)),
                p99=float(np.percentile(x, 99)), max=float(np.max(x)))


def load():
    path = SOURCE / "live.csv"
    metadata = dict(x.split("=", 1) for x in (SOURCE / "live.csv.result.txt").read_text().splitlines())
    rows = np.genfromtxt(path, names=True, delimiter=",", dtype=float)
    assert len(rows) == int(metadata["samples"]) and metadata["reason"] == "completed"
    first, last = (int(np.argmin(abs(rows["time_s"] - float(metadata[key]))))
                   for key in ("playback_start_s", "final_target_s"))
    assert 0 <= first < last < len(rows)
    rows = rows[first:last+1]
    t = rows["time_s"]
    assert np.all(np.diff(t) > 0) and np.all(rows["flags"] == 0)
    cmd = np.column_stack([rows[f"cmd{i}"] for i in range(17)])
    target = np.tile(np.eye(4), (len(rows), 2, 1, 1))
    for h in range(2):
        # cpp/main.cpp::write_csv serializes 3x4 in row-major order.
        target[:, h, :3, :] = np.column_stack(
            [rows[f"target{h}_{k}"] for k in range(12)]).reshape(-1, 3, 4)
    R = target[:, :, :3, :3]
    assert np.allclose(R @ R.swapaxes(-1, -2), np.eye(3), atol=1e-8)
    assert np.allclose(np.linalg.det(R), 1) and np.all(np.isfinite(cmd))
    info = dict(input=str(path.relative_to(ROOT)), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                first_zero_based=first, last_zero_based=last, count=len(rows),
                start_s=float(t[0]), end_s=float(t[-1]), source_metadata=metadata,
                sent_interval_ms=stats(np.diff(rows["sent_s"]) * 1000))
    return t, cmd, target, info


def solve_s5(q0, target):
    solver = Scheme5(q0.copy(), target[0], reach=None)
    q = np.empty((len(target), 17))
    fails = np.zeros((len(q), 2), dtype=int)
    try:
        init = np.abs((solver.q - q0) * SCALE)
        for i, goal in enumerate(target):
            previous = np.array([solver.fail1, solver.fail2])
            solver.step(goal, target[max(0, i-1)], DT)
            q[i] = solver.q
            fails[i] = [solver.fail1, solver.fail2] - previous
        assert np.isfinite(q).all()
        return q, fails, dict(ik_failed_ticks=int(solver.fail1), sdk_timeouts=int(solver.fail2),
                              init_max_arm_difference_deg=float(init[3:].max()),
                              init_body_difference_mm_deg_deg=init[:3].tolist())
    finally:
        solver.close()


def measure(model, q, target):
    hands = np.array([model.kinematics(joints)[0] for joints in q])
    mm = np.linalg.norm(hands[:, :, :3, 3] - target[:, :, :3, 3], axis=-1) * 1000
    relative = target[:, :, :3, :3] @ hands[:, :, :3, :3].swapaxes(-1, -2)
    deg = np.degrees(Rotation.from_matrix(relative.reshape(-1, 3, 3)).magnitude()).reshape(-1, 2)
    failed = np.any((mm > 1) | (deg > .5), axis=1)
    out = dict(ticks_over_1mm_or_0p5deg=int(failed.sum()), tcp={}, joints={})
    for units, values in [("mm", mm), ("deg", deg)]:
        out["tcp"][units] = dict(left=stats(values[:, 0]), right=stats(values[:, 1]),
                                worst_hand=stats(values.max(axis=1)))
    x = q * SCALE
    step = np.abs(np.diff(x, axis=0))
    acc = np.abs(np.diff(x, n=2, axis=0)) / DT**2
    over = acc > model.acc * SCALE * (1 + 1e-6)
    for name, group in GROUPS.items():
        out["joints"][name] = dict(
            span_per_axis=np.ptp(x[:, group], axis=0).tolist(),
            travel_sum_abs=float(step[:, group].sum()),
            step_max_axis=stats(step[:, group].max(axis=1)),
            acc_max_axis_per_s2=stats(acc[:, group].max(axis=1)),
            acc_over_limit_ticks=int(np.any(over[:, group], axis=1).sum()))
    return out, mm, deg, failed, np.r_[np.nan, step[:, 3:].max(axis=1)], np.r_[np.nan, np.nan, acc[:, 3:].max(axis=1)]


def main():
    os.chdir(HERE)
    t, cmd, target, info = load()
    s5, failures, details = solve_s5(cmd[0], target)
    model = Robot()
    report = dict(source=info, scheme5_solver=details,
                  notes=[
                      "同一批正式播放时间戳及已滤波双手目标，端点按 time_s 最近值，含首末拍。未二次滤波。",
                      "WBC 使用日志 cmd，方案五以首拍 cmd 为种子，由 start_phi 重新选肘平面，两者用同一 WBC URDF 正解。均为指令侧误差，未比较真实跟踪。",
                      "方案五使用 scheme5_reach.Scheme5(reach=None)，无 570 mm 投影，保留 602.2 mm 可达性预检和 200 ms SDK 超时。旧实机脚本用 15 ms 超时，在关键帧求解再插值，未在本次运行。",
                      "按每拍两手中较大误差统计 worst_hand。超差拍与求解器失败分别统计。WBC 的 qp_fail 由全程退出摘要提供。",
                      "每步变化取组内最大绝对值。总行程为各轴绝对差求和。平滑性按模型 5 ms 标称周期二阶差分，去掉首两拍，非实际发送或测得加速度。超限参考 robot.Robot.acc。",
                      "方案五没有复现 WBC 的碰撞约束；该对照不能推断实机安全性、实际时延或全程完成率。"
                  ])
    cols = dict(log_index=np.arange(info["first_zero_based"], info["last_zero_based"]+1),
                time_s=t, elapsed_s=t-t[0], s5_ik_fail=failures[:, 0], s5_sdk_timeout=failures[:, 1])
    for key, q in [("wbc_cmd", cmd), ("scheme5", s5)]:
        report[key], mm, deg, bad, step, acc = measure(model, q, target)
        cols.update({f"{key}_q{i}": q[:, i] for i in range(17)})
        for i, side in enumerate(["left", "right"]):
            cols[f"{key}_{side}_mm"] = mm[:, i]
            cols[f"{key}_{side}_deg"] = deg[:, i]
        cols[f"{key}_tcp_failed"] = bad
        cols[f"{key}_arm_step_deg"] = step
        cols[f"{key}_arm_acc_deg_s2"] = acc
    report["same_tick_joint_abs_delta"] = {k: stats(abs((cmd-s5)*SCALE)[:, idx]) for k, idx in GROUPS.items()}
    np.savetxt("paired.csv", np.column_stack(list(cols.values())), delimiter=",",
               header=",".join(cols), comments="", fmt="%.14g")
    Path("paired.json").write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)+"\n")
    print(info["count"], details)
    for key in ["wbc_cmd", "scheme5"]:
        item = report[key]
        print(key, "TCP failed", item["ticks_over_1mm_or_0p5deg"])
        for unit in ["mm", "deg"]:
            print(unit, item["tcp"][unit]["worst_hand"])
        for name in ["lift_mm", "pitch_deg", "yaw_deg", "arms_deg"]:
            group = item["joints"][name]
            print(name, "total travel", round(group["travel_sum_abs"], 3), "max step", round(group["step_max_axis"]["max"], 4),
                  "p99 acc", round(group["acc_max_axis_per_s2"]["p99"], 1), "over", group["acc_over_limit_ticks"])


if __name__ == "__main__":
    main()
