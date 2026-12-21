"""Skye 双手搬运：速度级全身控制的离线算例。仅用 SDK 做 FK，不连接机器人。"""

import numpy as np
from pydrake.solvers import ClarabelSolver, MathematicalProgram
from PYTHON_SDK.GentoRobot import GentoRobot

# 沿用讲义第 4 节的手填 CCS 模型。数值不是设备标定或控制器参数。
DH = [
    [0, 0, 174.5, 0], [90, 0, 0, 0], [-90, 0, 287, 0],
    [90, 18, 0, 180], [90, 18, 314, 180], [90, 0, 0, 90],
    [90, 0, 0, 90], [90, 0, 95, 90],
]
PNVA = [
    [170, -170, 180, 450], [120, -120, 180, 450],
    [170, -170, 180, 900], [60, -145, 180, 900],
    [170, -170, 180, 900], [60, -60, 180, 900],
    [90, -90, 180, 900], [0, 0, 0, 0],
]
BOUND = [[0, -1.025, 110], [0, 1.025, 110],
         [0, -1.025, -110], [0, 1.025, -110]]

# 内部一律用 m、rad、s。19 轴顺序：升降、腰俯仰、腰旋转、左 7、右 7、头 2。
Q0 = np.r_[0.080, np.deg2rad([
    0, 0, 17.470, -43.308, 11.804, -79.761, -10.700, -2.874, 9.134,
    -17.470, -43.308, -11.804, -79.761, 10.700, -2.874, -9.134, 0, 0,
])]
DT, STEPS = 0.02, 100
# 教学用局部活动窗口与限速；不代表实机行程。头保持初始角度。
ARM_LO = np.asarray(PNVA[:7])[:, 1]
ARM_HI = np.asarray(PNVA[:7])[:, 0]
LOW = np.r_[0.04, np.deg2rad(np.r_[-10, -10, ARM_LO, ARM_LO, -10, -10])]
HIGH = np.r_[0.15, np.deg2rad(np.r_[0, 10, ARM_HI, ARM_HI, 10, 10])]
VMAX = np.r_[0.05, 0.15, 0.15, np.full(14, 0.4), 0.2, 0.2]
AMAX = 4 * VMAX


def init_model(robot):
    tool = np.eye(4)
    tool[2, 3] = 100.0  # mm
    for i in (0, 1):
        rc = robot.init_single_arm_manual(
            i, 1017, DH, PNVA, BOUND, [0] * 3, [0] * 7,
            [[0] * 3 for _ in range(7)], [[0] * 6 for _ in range(7)],
        )
        if rc != 0 or robot.set_tool(i, tool.tolist()) != 0:
            raise RuntimeError(f"arm {i}: 模型或工具初始化失败")


def fk(robot, q):
    body = [1000 * q[0], *np.rad2deg(q[1:3])]
    mounts = robot.skye_body_forward_kinematics(body)
    if not isinstance(mounts, tuple) or len(mounts) != 2:
        raise RuntimeError(f"机身 FK 失败: {mounts}")
    poses = []
    for i, start in enumerate((3, 10)):
        arm = robot.forward_kinematics(i, np.rad2deg(q[start:start + 7]).tolist())
        if np.shape(arm) != (4, 4):
            raise RuntimeError(f"arm {i}: FK 失败: {arm}")
        T = np.asarray(mounts[i]) @ arm
        if not np.isfinite(T).all():
            raise RuntimeError("FK 出现非有限值")
        T[:3, 3] *= 0.001
        poses.append(T)
    return np.stack(poses)


def difference(target, actual):
    """每个 TCP 的位置差和空间旋转向量，可同时处理两手。只用于局部跟踪。"""
    R = target[..., :3, :3] @ actual[..., :3, :3].swapaxes(-1, -2)
    skew = (R - R.swapaxes(-1, -2)) / 2
    w = skew[..., [2, 0, 1], [1, 2, 0]]
    s = np.linalg.norm(w, axis=-1, keepdims=True)
    c = (np.trace(R, axis1=-2, axis2=-1)[..., None] - 1) / 2
    if np.any(c <= 0):
        raise ValueError("姿态差达到 90°，超出本局部跟踪示例范围")
    scale = np.divide(np.arctan2(s, c), s, out=np.ones_like(s), where=s > 1e-12)
    return np.concatenate((target[..., :3, 3] - actual[..., :3, 3], w * scale), axis=-1)


def jacobian(robot, q):
    # 直接差分整条 FK 链，避免混淆肩原点、腕心与 TCP。头不在手臂链上。
    J = np.zeros((12, 19))
    for j in range(17):
        h = 1e-5 if j == 0 else 1e-4
        dq = np.zeros(19)
        dq[j] = h
        delta = difference(fk(robot, q + dq), fk(robot, q - dq))
        J[:, j] = delta.ravel() / (2 * h)
    return J


def solve_velocity(J, command, q, previous, fixed):
    """归一化速度 u 的最小范数 QP。双手任务不可行时拒绝本帧。"""
    lo = np.maximum.reduce([-VMAX, (LOW - q) / DT, previous - AMAX * DT])
    hi = np.minimum.reduce([VMAX, (HIGH - q) / DT, previous + AMAX * DT])
    held = [0, 1, 2, 17, 18] if fixed else [17, 18]
    lo[held] = np.maximum(lo[held], 0)
    hi[held] = np.minimum(hi[held], 0)
    if np.any(lo > hi):
        raise RuntimeError("位置、速度、加速度或保持约束冲突")

    prog = MathematicalProgram()
    u = prog.NewContinuousVariables(19, "u")
    prog.AddQuadraticCost(np.eye(19), np.zeros(19), u)
    prog.AddBoundingBoxConstraint(lo / VMAX, hi / VMAX, u)
    prog.AddLinearEqualityConstraint(J * VMAX, command, u)
    # 手填模型的腕部边界：1.025 |J6| + |J7| ≤ 110°。写成四个半平面。
    for j6 in (8, 15):
        M = np.array([[a, b] for a in (-1.025, 1.025) for b in (-1, 1)])
        wrist = slice(j6, j6 + 2)
        prog.AddLinearConstraint(
            M * (DT * VMAX[wrist]), np.full(4, -np.inf),
            np.deg2rad(110) - M @ q[wrist], u[wrist],
        )
    result = ClarabelSolver().Solve(prog)
    if not result.is_success():
        raise RuntimeError(f"双手速度任务不可行或求解失败: {result.get_solution_result()}")
    v = VMAX * result.GetSolution(u)
    # 锁定轴恰好在位置边界时，连 1e-18 的积分漂移也会让下一帧边界矛盾。
    if not np.all(np.abs(v[held]) <= 1e-7):
        raise RuntimeError("锁定轴速度残差超限")
    v[held] = 0.0
    if (not np.isfinite(v).all() or np.any(v < lo - 1e-7) or np.any(v > hi + 1e-7)
            or np.max(np.abs(J @ v - command)) > 1e-7):
        raise RuntimeError("速度或任务等式残差超限")
    return v


def check_state(q):
    if not np.isfinite(q).all() or np.any(q < LOW - 1e-8) or np.any(q > HIGH + 1e-8):
        raise RuntimeError("候选状态无效或越界")
    for j in (8, 15):
        if 1.025 * abs(q[j]) + abs(q[j + 1]) > np.deg2rad(110) + 1e-8:
            raise RuntimeError("手腕 J6/J7 超出耦合边界")


def run(robot, displacement_mm, fixed):
    q, v = Q0.copy(), np.zeros(19)
    check_state(q)
    start = actual = fk(robot, q)
    relative = np.linalg.inv(start[0]) @ start[1]
    worst = np.zeros(2)
    phase = np.linspace(0, 1, STEPS + 1)
    path = 10 * phase**3 - 15 * phase**4 + 6 * phase**5
    offset = np.asarray(displacement_mm) / 1000
    goal = start.copy()
    for s0, s1 in zip(path[:-1], path[1:]):
        cmd = 8 * difference(goal, actual)
        cmd[:, :3] += (s1 - s0) * offset / DT
        v = solve_velocity(jacobian(robot, q), cmd.ravel(), q, v, fixed)
        candidate = q + DT * v
        check_state(candidate)
        actual = fk(robot, candidate)
        goal[:, :3, 3] = start[:, :3, 3] + s1 * offset
        errors = np.vstack([
            difference(goal, actual),
            difference(relative, np.linalg.inv(actual[0]) @ actual[1]),
        ])
        peak = np.linalg.norm(errors.reshape(3, 2, 3), axis=2).max(axis=0)
        if not np.isfinite(peak).all() or peak[0] > 1e-4 or peak[1] > np.deg2rad(0.01):
            raise RuntimeError("双手绝对或相对位姿误差超限")
        worst = np.maximum(worst, peak)
        q = candidate
    delta = np.r_[1000 * (q[0] - Q0[0]), np.rad2deg(q[1:] - Q0[1:])]
    print("固定" if fixed else "联合", displacement_mm, "mm",
          "机身变化(mm,°,°):", delta[:3].round(4),
          "最大臂关节变化(°):", round(float(max(abs(delta[3:17]))), 4),
          f"全程最大误差: {1000 * worst[0]:.6g} mm, {np.rad2deg(worst[1]):.6g}°")
    return q, worst


if __name__ == "__main__":
    model = GentoRobot()
    try:
        init_model(model)
        run(model, [0, 0, 20], fixed=True)
        run(model, [0, 0, 20], fixed=False)
        run(model, [20, 10, 20], fixed=False)
    finally:
        model.cleanup()
