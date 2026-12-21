# Gento Skye 双臂逆运动学：固定机身，让两只夹爪一起上移 20 mm

> 适用范围：Skye、每臂 7 轴、CCS 腕，参考本地 SDK `00040701`。本文只做离线运动学计算，不连接控制器，不下发运动指令。算例采用 SDK 的演示模型，不是实机标定数据。

假设两只手已经抓住箱子两侧。现在腰不转、升降柱不动，要把箱子竖直抬高 20 mm，夹爪朝向保持不变。该把什么填进 `inverse_kinematics`？左右臂要不要同时解？如果每只手都到得了，箱子就一定抬得起来吗？

**固定机身后，给定两只手各自的完整目标位姿，可以分别求两次七轴 IK。** 左臂用自己的安装坐标系和参考关节角，右臂也一样。搬同一件物体时，两手目标要从同一个物体位姿生成；两次 IK 只是求出一对候选关节角，还要一起检查这对解和中间路径。

想先看数字，读第 2 节；想直接运行，跳到第 4 节；想知道 SDK 怎样把一个矩阵拆成七个关节角，读第 6 节。

要让升降柱和腰也参与搬运，见独立讲义：[Skye 全身控制（WBC）](./skye_whole_body_control_zh.md)。

## 1. 先决定哪些关节可以动

实机配置是腰 2 轴、升降 1 轴、头 2 轴、左右臂各 7 轴。底盘固定。本题把腰和升降锁在当前值，头也不动。头部关节不在从机身到夹爪的运动链上；若目标来自头部相机，头部姿态会影响相机到机身的坐标变换。

机身状态按 `skye_body_forward_kinematics` 的输入顺序写成

<!-- TeX: b=[\text{升降量 (mm)},\ \text{腰部俯仰 (°)},\ \text{腰部旋转 (°)}]. -->

<p align="center"><i>b</i> = [升降量（mm），腰部俯仰（°），腰部旋转（°）]</p>

这里的 <i>b</i> 是已知量。身体固定不等于 <i>b</i> = [0, 0, 0]。即使腰已经弯了，只要求解和运动期间保持不变，仍然只需要机身**正解**。

未知量是两组关节角。下文统一按左臂在前、右臂在后排列：

<!-- TeX:
\begin{gathered}
q_L=[q_{L1},\ldots,q_{L7}]^T,\qquad
q_R=[q_{R1},\ldots,q_{R7}]^T,\\[5pt]
q=\begin{bmatrix}q_L\\q_R\end{bmatrix}\in\mathbb R^{14}.
\end{gathered}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/joints.svg" alt="左右臂关节向量与 14 维联合关节向量"></p>

每只手的位置占 3 个自由度，朝向占 3 个。两手完整位姿通常给出 12 个独立约束。若两臂都不在奇异位形，局部还剩两个自由度，直观上就是左肘和右肘各有一点摆放余地。它们不是两根可以随便转动的指定关节。

只给两组 XYZ 还不够填 SDK 的 `TargetTCP`。如果任务是“平移，不转动”，就把各自当前正解的旋转部分保留下来。若朝向真的任意，则应把它作为可选变量，不能默认用单位矩阵代替“任意朝向”。

## 2. 两手都向上，为什么一边要减、另一边要加？

### 2.1 把两条运动链放在同一坐标系里

<sup>A</sup><i>T</i><sub>C</sub> 表示**从 C 系到 A 系**的坐标变换。读这个符号时，先看右下标 C（从哪里来），再看左上标 A（到哪里去）。

看矩阵的前三行：前三列给出 C 系三根轴在 A 系中的方向，最后一列给出 C 系原点在 A 系中的位置。

下标 <i>i</i> 表示手臂：左臂用 L（`arm_idx=0`），右臂用 R（`arm_idx=1`）。

- **公共基座** <i>B</i>：本文的“向上”指 +<i>Z</i><sub>B</sub>。
- **手臂安装基座** <i>S</i><sub>L</sub>、<i>S</i><sub>R</sub>：也叫“肩坐标系”。安装原点与几何解中的 J2 肩点不同。
- **腕心** <i>W</i><sub>i</sub>、**法兰** <i>F</i><sub>i</sub>、**工具中心点** <i>C</i><sub>i</sub>：沿着手臂向外依次经过这三个坐标系。TCP 坐标系 <i>C</i><sub>i</sub> 的原点可以选在夹爪两指之间。
- **物体** <i>O</i>：固定在箱子上的坐标系。

机身正解给出两块矩阵：

<!-- TeX:
({}^{B}T_{S_L},{}^{B}T_{S_R})=\operatorname{BodyFK}(b).
-->

<p align="center"><img src="./skye_dual_arm_ik_math/mounts.svg" alt="机身正解返回左右臂的安装变换"></p>

若每臂工具已经设置好，单臂正解返回 <sup><i>S</i><sub>i</sub></sup><i>T</i><sub><i>C</i><sub>i</sub></sub> = FK<sub>i</sub>(<i>q</i><sub>i</sub>)。因此，两手在同一个基座系下的实际位姿分别是

<!-- TeX:
\begin{aligned}
{}^{B}T_{C_L}&={}^{B}T_{S_L}\operatorname{FK}_L(q_L),\\[3pt]
{}^{B}T_{C_R}&={}^{B}T_{S_R}\operatorname{FK}_R(q_R).
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/fk.svg" alt="两只手在公共基座系下的正解"></p>

左臂的方程不含 <i>q</i><sub>R</sub>，右臂的方程不含 <i>q</i><sub>L</sub>。这就是固定机身、已知两手目标时能分开求解的原因。把安装变换移到等号另一侧，得到实际要填进两个 `TargetTCP` 的矩阵：

<!-- TeX:
\boxed{
\begin{aligned}
{}^{S_L}T_{C_L}^{*}&=({}^{B}T_{S_L})^{-1}\,{}^{B}T_{C_L}^{*},\\
{}^{S_R}T_{C_R}^{*}&=({}^{B}T_{S_R})^{-1}\,{}^{B}T_{C_R}^{*}.
\end{aligned}}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/targets.svg" alt="将两手的目标位姿分别变换到各自的臂基座系"></p>

星号表示目标。如果目标已经在各自的臂基座系下，就跳过这一步。如果目标来自相机 <i>K</i>，先用标定和当前关节状态求 <sup>B</sup><i>T</i><sub>K</sub>，再算 <sup>B</sup><i>T</i><sub><i>C</i><sub>i</sub></sub><sup>∗</sup> = <sup>B</sup><i>T</i><sub>K</sub> <sup>K</sup><i>T</i><sub><i>C</i><sub>i</sub></sub><sup>∗</sup>。不能直接把相机系的数值当成机身系的数值。

### 2.2 一次可以用纸笔检查的换系

取演示状态 `b = [80, 0, 0]`。本地 SDK 机身正解返回以下结果，平移单位为 mm：

<!-- TeX:
{}^BT_{S_L}=
\begin{bmatrix}
1&0&0&0\\
0&0&1&56\\
0&-1&0&513.5\\
0&0&0&1
\end{bmatrix},
\qquad
{}^BT_{S_R}=
\begin{bmatrix}
1&0&0&0\\
0&0&-1&-56\\
0&1&0&513.5\\
0&0&0&1
\end{bmatrix}.
-->

<p align="center"><img src="./skye_dual_arm_ik_math/frames.svg" alt="机身状态为 80、0、0 时左右臂的安装矩阵"></p>

只看第二列：左臂的 +<i>Y</i><sub><i>S</i><sub>L</sub></sub> 指向机身的下方，右臂的 +<i>Y</i><sub><i>S</i><sub>R</sub></sub> 指向机身的上方。于是同一个向上的位移 Δ<i>p</i><sub>B</sub> = [0, 0, 20]ᵀ，换到两侧得到

<!-- TeX:
\begin{aligned}
\Delta p_{S_L}&=({}^BR_{S_L})^T\Delta p_B=[0,-20,0]^T,\\[3pt]
\Delta p_{S_R}&=({}^BR_{S_R})^T\Delta p_B=[0,+20,0]^T.
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/lift.svg" alt="同一上移量在左臂系为负 Y，在右臂系为正 Y"></p>

所以，给两个**局部**矩阵都加 20 mm 的 Y，会让左手下降、右手上升。更稳妥的办法是先在 <i>B</i> 系给两个目标的 Z 都加 20 mm，再各自换系。机身俯仰或旋转改变后也能沿用这段代码，无需记左右符号。

注意区分**位移**和**点**。位移只需旋转；绝对位置还要减去安装原点。设安装变换为 (<i>R</i><sub>i</sub>, <i>t</i><sub>i</sub>)，目标为 (<i>R</i><sup>∗</sup>, <i>p</i><sup>∗</sup>)，则

<!-- TeX:
{}^{S_i}R_{C_i}^*=R_i^T R^*,\qquad
{}^{S_i}p_{C_i}^*=R_i^T(p^*-t_i).
-->

<p align="center"><img src="./skye_dual_arm_ik_math/pose.svg" alt="目标旋转和位置的换系公式"></p>

本例左手目标在 <i>B</i> 系约为 [587.352, 165.626, 271.536]ᵀ，在左臂系约为 [587.352, 241.964, 109.626]ᵀ。能算出这个数，就能区分“左乘安装变换的逆”和“只减去肩的位置”。

## 3. 双臂 IK 到底调用几次？

对同一时刻的机身状态、左右臂反馈和目标，按以下顺序求一次：

1. 读取 <i>b</i>, <i>q</i><sub>L,ref</sub>, <i>q</i><sub>R,ref</sub>。第一帧用两臂各自的当前关节角。离线规划下一帧时，用上一帧**整对通过校验**的解作参考。
2. 计算一次机身 FK，取出两个安装变换。将两个目标按第 2 节分别换系。
3. 新建两份 `FX_InvKineSolverParams`。每份写入自己的 `m_Input_IK_RefJoint`（7 个角，度）、`m_Input_IK_TargetTCP`（4 × 4 矩阵按行展开成 16 个数）和 `m_Input_IK_ZSPType`（本例取 `0`）。
4. 分别调用 `inverse_kinematics(0, left_params)` 和 `inverse_kinematics(1, right_params)`。两次函数调用可以先后执行；这和两只手是否同步运动是两个问题。
5. 两边都要检查返回类型、诊断标记、关节角和 FK 残差。任一侧失败，这一帧都不接收。不要拿上一次的右臂解去配这一次的左臂解。

**工具只计算一次。** `set_tool(i, T_F_C)` 设置的是从法兰到 TCP 的安装变换 <sup><i>F</i><sub>i</sub></sup><i>T</i><sub><i>C</i><sub>i</sub></sub>。如果已经设置，就传夹爪 TCP 的目标，让 SDK 自己换算法兰。若按单位工具求法兰 IK，才需要自己先把 TCP 目标右乘 (<sup><i>F</i><sub>i</sub></sup><i>T</i><sub><i>C</i><sub>i</sub></sub>)<sup>−1</sup>。左右夹具的安装方向也可能不同。

## 4. 可运行的离线 Python 算例

本例用 [C++ 双臂示例](../SDK/00040701/C_EXAMPLE/example_kine_DualArm_BasicKinematics.cpp) 的 `dh_ccsm6`、关节范围、腕部边界和两组参考关节角。另设一个沿法兰 +<i>Z</i> 伸出 100 mm 的虚拟工具。重力、质量、质心和惯量填零只为运动学初始化，不能用于动力学或实机控制。

在 Linux 下激活已安装 NumPy 的 Python 3 环境，从本仓库根目录执行。若 `SDK/00040701/PYTHON_SDK/libGentoSDKPY.so` 缺失，可用 [SDK 编译脚本](../SDK/00040701/linux_auto_compile.sh) 生成；该脚本会写入 SDK 目录，已有匹配版本的库时可跳过编译。

```bash
SDK="SDK/00040701"
test -f "$SDK/PYTHON_SDK/libGentoSDKPY.so" || bash "$SDK/linux_auto_compile.sh"
export PYTHONPATH="$PWD/$SDK${PYTHONPATH:+:$PYTHONPATH}"
```

把下面唯一的 Python 代码块保存为 `skye_dual_ik_demo.py`，在同一终端运行 `python -B skye_dual_ik_demo.py`。代码没有 `link()`，也没有运动接口。先给两只手做一次零位移回代，再算上移 20 mm。第二次仍以相同的初始姿态为基准。

**为什么代码里多了一个 `NativeIK`？** 本地 `00040701` 的 [FXType.h](../SDK/00040701/C_SDK/Common/FXType.h) 把 `FX_BOOL` 定义为 1 字节的 `unsigned char`，而 Python 封装在 IK 结果中用了 4 字节的 `c_int`。在本机 Linux 上按 [C++ 头文件](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.h) 实测，结构体大小为 992 字节，Python 原结构为 1032 字节。七个返回角的位置相同，但 `m_Output_JntExdTags` 的起始偏移分别是 852 和 876。直接读 Python 原标记会将正常解误判为超限。

因此调用仍用 SDK 原参数类型，成功后才按本地 C++ 布局复制并读取结果。这里的布局仅针对这份源码编译的库；换 SDK 版本或平台时须重新核对，不能靠忽略标记来解决误报。

```python
import ctypes as ct
import numpy as np
from PYTHON_SDK.GentoRobot import GentoRobot, FX_InvKineSolverParams

FLAG_TYPES = {
    "m_Output_IsOutRange": ct.c_ubyte,
    "m_Output_IsDeg": ct.c_ubyte * 7,
    "m_Output_JntExdTags": ct.c_ubyte * 7,
    "m_Output_IsJntExd": ct.c_ubyte,
}


class NativeIK(ct.Structure):
    _fields_ = [(name, FLAG_TYPES.get(name, typ))
                for name, typ in FX_InvKineSolverParams._fields_]


if (ct.sizeof(NativeIK) != 992 or NativeIK.m_Output_RetJoint.offset != 272
        or NativeIK.m_Output_IsDeg.offset != 845
        or NativeIK.m_Output_JntExdTags.offset != 852
        or NativeIK.m_Output_IsJntExd.offset != 872):
    raise RuntimeError("请先核对本机 SDK 的 C++ 结构体布局")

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
REF = [
    [17.470, -43.308, 11.804, -79.761, -10.700, -2.874, 9.134],
    [-17.470, -43.308, -11.804, -79.761, 10.700, -2.874, -9.134],
]
BODY = [80, 0, 0]  # mm, deg, deg


def pose(value):
    T = np.asarray(value, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError(f"无效位姿或 SDK 错误码: {value}")
    R = T[:3, :3]
    if (not np.allclose(T[3], [0, 0, 0, 1], atol=1e-8, rtol=0)
            or not np.allclose(R.T @ R, np.eye(3), atol=1e-6, rtol=0)
            or abs(np.linalg.det(R) - 1) > 1e-6):
        raise ValueError("目标不是刚体变换")
    return T


def residual(target, actual):
    dp = np.linalg.norm(actual[:3, 3] - target[:3, 3])
    dR = target[:3, :3].T @ actual[:3, :3]
    angle = np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))
    return dp, angle


def solve_pair(robot, mounts, targets, refs):
    # 任何一侧抛出异常，调用者都收不到部分结果。
    pair = []
    for i in (0, 1):
        ref = np.asarray(refs[i], dtype=float)
        if ref.shape != (7,) or not np.isfinite(ref).all():
            raise ValueError(f"arm {i}: 参考关节角无效")
        B_T_S, B_T_goal = pose(mounts[i]), pose(targets[i])
        S_T_goal = pose(np.linalg.inv(B_T_S) @ B_T_goal)
        p = FX_InvKineSolverParams()
        p.m_Input_IK_RefJoint[:] = ref.tolist()
        p.m_Input_IK_TargetTCP[:] = S_T_goal.ravel(order="C").tolist()
        p.m_Input_IK_ZSPType = 0
        out = robot.inverse_kinematics(i, p)
        if not isinstance(out, FX_InvKineSolverParams):
            raise RuntimeError(f"arm {i}: IK 返回 {out}")
        out = NativeIK.from_buffer_copy(out)
        if (out.m_Output_IsOutRange or out.m_Output_IsJntExd
                or any(out.m_Output_JntExdTags) or any(out.m_Output_IsDeg)):
            raise RuntimeError(f"arm {i}: 越界、超限或退化，拒绝整对解")
        q = np.array(out.m_Output_RetJoint[:])
        limits = np.asarray(PNVA[:7])
        if (not np.isfinite(q).all() or np.any(q > limits[:, 0])
                or np.any(q < limits[:, 1])):
            raise RuntimeError(f"arm {i}: 非有限值或超出演示模型关节范围")
        # 10° 只是本例小位移的筛查阈值，不是实机速度限制。
        if np.max(np.abs(q - ref)) > 10:
            raise RuntimeError(f"arm {i}: 本次关节变化过大")
        B_T_actual = pose(B_T_S @ pose(robot.forward_kinematics(i, q.tolist())))
        dp, da = residual(B_T_goal, B_T_actual)
        if not np.isfinite([dp, da]).all() or dp > 0.1 or da > 0.01:
            raise RuntimeError(f"arm {i}: FK 残差 {dp} mm, {da} deg")
        pair.append((q, B_T_actual, dp, da))
    return pair


def main():
    robot = GentoRobot()
    try:
        tool = np.eye(4)
        tool[2, 3] = 100.0
        for i in (0, 1):
            rc = robot.init_single_arm_manual(
                i, 1017, DH, PNVA, BOUND, [0] * 3, [0] * 7,
                [[0] * 3 for _ in range(7)], [[0] * 6 for _ in range(7)],
            )
            if rc != 0:
                raise RuntimeError(f"arm {i}: 初始化失败 {rc}")
            rc = robot.set_tool(i, tool.tolist())
            if rc != 0:
                raise RuntimeError(f"arm {i}: 设置工具失败 {rc}")

        raw = robot.skye_body_forward_kinematics(BODY)
        if not isinstance(raw, tuple) or len(raw) != 2:
            raise RuntimeError(f"机身 FK 返回 {raw}")
        mounts = [pose(T) for T in raw]
        start = [pose(mounts[i] @ pose(robot.forward_kinematics(i, REF[i])))
                 for i in (0, 1)]
        rel0 = np.linalg.inv(start[0]) @ start[1]
        for dz in (0.0, 20.0):
            goals = [T.copy() for T in start]
            for T in goals:
                T[2, 3] += dz  # 在公共基座系平移，保持各自朝向
            pair = solve_pair(robot, mounts, goals, REF)
            rel = np.linalg.inv(pair[0][1]) @ pair[1][1]
            dr, ar = residual(rel0, rel)
            if not np.isfinite([dr, ar]).all() or dr > 0.1 or ar > 0.01:
                raise RuntimeError(f"双手相对位姿偏差 {dr} mm, {ar} deg")
            print(f"上移 {dz:g} mm；双手相对误差 {dr:.6g} mm, {ar:.6g} deg")
            for i, (q, actual, dp, da) in enumerate(pair):
                print("LR"[i], "q(deg) =", q.round(5), "TCP(mm) =", actual[:3, 3].round(3))
                print(f"  FK 残差 {dp:.6g} mm, {da:.6g} deg")
    finally:
        robot.cleanup()


if __name__ == "__main__":
    main()
```

## 5. 怎样读结果，怎样判断解对不对？

上移 20 mm 后，本地离线算例的两组关节角约为（单位：度，顺序 J1 到 J7）：

```text
L   12.75203  -42.20286   15.22383  -82.35093  -13.52744  -2.02132   8.81681
R  -12.75203  -42.20286  -15.22383  -82.35093   13.52744  -2.02132  -8.81681
```

这里有对称性，是因为演示模型、参考姿态和目标都对称。**不能把左臂某几个角取负，当作右臂的通用 IK。** 改一下右侧工具长度或参考肘向，右臂结果就可能不同。

左右 TCP 的 Z 都从约 251.536 mm 变成 271.536 mm。左手 Y 约为 +165.626 mm，右手约为 −165.626 mm。判断每只手有没有到目标，要把解代回原来的运动链：

<!-- TeX:
{}^BT_{C_i}^{\rm act}={}^BT_{S_i}\operatorname{FK}_i(q_i^{\rm sol}).
-->

<p align="center"><img src="./skye_dual_arm_ik_math/verify.svg" alt="将关节解代回正运动学"></p>

在同一坐标系比较目标和实际结果。位置误差是两点距离；朝向误差是使两组坐标轴重合所需的最小转角：

<!-- TeX:
\begin{aligned}
e_p&=\|p_{\rm act}-p^*\|_2,\\[3pt]
e_R&=\arccos\!\left(
\operatorname{clip}\!\left(
\frac{\operatorname{tr}((R^*)^T R_{\rm act})-1}{2},-1,1
\right)\right).
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/residual.svg" alt="位置误差和旋转角误差"></p>

`arccos` 返回弧度，代码转成度再判断。`clip` 防止舍入误差让输入略超出 [−1, 1]。不要直接相减两组 RPY：例如 179° 与 −179° 只差 2°，逐项作差却会得到 358°。

本例上移后每侧位置残差约 6.9 × 10⁻⁶ mm，朝向残差约 0.00057°。代码用 0.1 mm、0.01° 作为这次离线回代的容差。它们不是实机定位精度，也不是夹持任务的安全阈值。

零位移时优先检查 TCP 是否回到原处，不要求七个关节角逐项完全相同。同一个末端位姿可以对应多个肘部构型。反过来，即使 FK 与 IK 一致，若两者共用了错误的工具长度或错误的安装标定，实机仍会偏离目标。

## 6. 一个 4 × 4 矩阵怎样解出七个角？

下面只推左臂，右臂在自己的 <i>S</i><sub>R</sub> 系下做相同的运算。源码入口是 [FXKinematics.cpp](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp) 中的 `FX_Robot_Kine_IK`。型号 `1017` 进入 Pilot CCS 路径。下面按普通、非退化位形解释，所有反三角函数的角度结果均换算为度。

### 6.1 从夹爪退回腕心

给定的是工具目标，解肘角要用腕心。先消掉工具，再消掉法兰安装变换：

<!-- TeX:
\begin{aligned}
{}^ST_F&={}^ST_C^*({}^FT_C)^{-1},\\[3pt]
{}^ST_W&={}^ST_F({}^WT_F)^{-1}.
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/wrist.svg" alt="从 TCP 目标反推法兰和腕心"></p>

这里是**右乘**，因为去掉的是运动链最末端的零件。第 2 节换基座用的是左乘，因为改变的是整条链的表达坐标系。

记 <i>A</i> 为 J2 肩点，<i>W</i> 为腕心，<i>d</i> = ‖<i>W</i> − <i>A</i>‖。用同一坐标系计算距离即可。为了和第 5 节的数对应，这一次在 <i>B</i> 系手算。演示模型左侧 J2 距安装原点沿局部 Z 轴 174.5 mm，故

<!-- TeX:
A=(0,\ 56+174.5,\ 513.5)^T=(0,\ 230.5,\ 513.5)^T.
-->

<p align="center"><img src="./skye_dual_arm_ik_math/shoulder.svg" alt="左侧 J2 肩点的位置"></p>

在本例的直装工具下，腕心到法兰的 95 mm 和工具的 100 mm 都沿同一轴。左手目标旋转矩阵的第三列约为 (0.776150, −0.563168, −0.283606)ᵀ。从 TCP 沿这根轴退回 195 mm：

<!-- TeX:
\begin{gathered}
W\simeq
\begin{bmatrix}587.352\\165.626\\271.536\end{bmatrix}
-195\begin{bmatrix}0.776150\\-0.563168\\-0.283606\end{bmatrix}
\simeq\begin{bmatrix}436.003\\275.444\\326.839\end{bmatrix}
\ \text{mm},\\[4pt]
d\simeq476.404\ \text{mm}.
\end{gathered}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/distance.svg" alt="由夹爪目标求腕心位置与肩腕距"></p>

若夹具有侧向偏置或安装旋转，就必须用前面的完整矩阵公式。即使 TCP 位置不动，旋转夹爪也会改变腕心位置，从而改变可达性。

### 6.2 用余弦定理解 J4：正负号从哪里来？

这套 CCS 模型的两段几何长度都带有 18 mm 偏置：

<!-- TeX:
\begin{aligned}
a&=\sqrt{287^2+18^2}\simeq287.564,\\[3pt]
c&=\sqrt{314^2+18^2}\simeq314.516\quad(\text{mm}).
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/lengths.svg" alt="计入 18 mm 偏置的两段有效臂长"></p>

三角形存在的必要条件是 |<i>a</i> − <i>c</i>| ≤ <i>d</i> ≤ <i>a</i> + <i>c</i>。在伸直端，源码还会拒绝 <i>d</i> + 0.001 ≥ <i>a</i> + <i>c</i> 的目标。产品规格中的 696 mm 是另一种工作半径口径，不能代替这里的肩腕距上限 <i>a</i> + <i>c</i> ≃ 602.079 mm。

由 <i>d</i>² = <i>a</i>² + <i>c</i>² − 2<i>ac</i> cos θ，得到三角形内角和关节零位修正：

<!-- TeX:
\begin{aligned}
\theta&=\arccos\frac{a^2+c^2-d^2}{2ac},\\[3pt]
\theta_0&=180^\circ-\operatorname{atan2}(18,287)-\operatorname{atan2}(18,314).
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/elbow.svg" alt="余弦定理和关节零位修正"></p>

SDK 形成的两个 J4 角度候选是

<!-- TeX:
q_4^{(1)}=\theta_0-\theta,\qquad
q_4^{(2)}=\theta_0+\theta-360^\circ.
-->

<p align="center"><img src="./skye_dual_arm_ik_math/branches.svg" alt="肘关节 J4 的两支候选角"></p>

代入肩腕距 476.404 mm，得到三角形内角 θ ≈ 104.519°，零位修正角 θ₀ ≈ 173.130°。演示模型的 J4 范围为 **−145° 至 +60°**。

- 第一支：θ₀ − θ ≈ **+68.612°**，超过上限。
- 第二支：θ₀ + θ − 360° ≈ **−82.351°**，在范围内，也接近参考角 −79.761°。

下式用未舍入的角度计算，最后才保留三位小数。选中的第二支对应第 5 节结果的第四列。

<!-- TeX:
\begin{aligned}
q_4^{(1)}&=\theta_0-\theta \simeq +68.612^\circ,\\[3pt]
q_4^{(2)}&=\theta_0+\theta-360^\circ \simeq -82.351^\circ.
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/j4-values.svg" alt="J4 正角候选超限，负角候选为 −82.351°"></p>

这里的加减是肘部几何构型的分支，不是左右手的符号约定，也不是把 <i>θ</i> 简单地取正或取负。两支都在范围内时，还要比较整条手臂的构型。

### 6.3 为什么还要给 `q_ref`？肘部平面怎么选？

把肩点和腕心固定，想象上臂和前臂组成的三角形绕肩腕连线转。三条边长度都不变，但肘部可以朝外、朝下或靠近躯干。这就是七轴臂多出来的那个自由度。

设肩腕单位方向为 <i>u</i> = (<i>W</i> − <i>A</i>)/<i>d</i>，再取一个参考方向 <i>v</i>。SDK 的两次叉乘等价于把 <i>v</i> 投影到垂直于 <i>u</i> 的平面并归一化：

<!-- TeX:
v_\perp=v-u(u^Tv),\qquad
e_x=\frac{v_\perp}{\|v_\perp\|},\quad e_y=u\times e_x.
-->

<p align="center"><img src="./skye_dual_arm_ik_math/plane.svg" alt="把参考方向投影到垂直于肩腕连线的平面"></p>

<i>u</i> 和 <i>e</i><sub>x</sub> 张成肘部平面。如何得到 <i>v</i>？

- `m_Input_IK_ZSPType = 0`：用参考关节角的前三轴做正解，取所得旋转矩阵的第一列。两臂各自使用自己的参考方向。
- `m_Input_IK_ZSPType = 1`：用 `m_Input_IK_ZSPPara[:3]` 指定参考方向。它表达在该臂的基座系中，是方向，不是肘部目标位置。若从 <i>B</i> 系给方向，只乘 <i>R</i><sub>i</sub>ᵀ，不减平移。

当 <i>v</i> 与 <i>u</i> 几乎平行时，投影接近零，方向对噪声很敏感。此时应换一个稳定的参考方向，或沿用上一帧有效平面重新投影。改变参考方向会改变肘部位置，未必改变 TCP 目标。

`q_ref` 有两个用途：默认模式下用它定肘平面；得到多个离散候选后，再用它判断哪一组关节角更接近当前姿态。

### 6.4 从肘平面求肩部 J1、J2、J3

有了肩腕方向、肘平面和 J4 分支，源码在平面内补偿两段 18 mm 偏置，调用 `FX_SolveTrange2D` 求两条轴线的交点。把交点记为 <i>P</i>。以其中一个分支为例：

<!-- TeX:
\begin{aligned}
z_{123}&=\frac{P-A}{\|P-A\|},\\[3pt]
y_{123}&=\frac{z_{123}\times e_x}{\|z_{123}\times e_x\|},\\[3pt]
x_{123}&=y_{123}\times z_{123}.
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/basis.svg" alt="用交点和肘平面构造肩部的三根单位轴"></p>

把三根轴按列放进矩阵 <i>M</i><sub>123</sub> = [<i>x</i><sub>123</sub> <i>y</i><sub>123</sub> <i>z</i><sub>123</sub>]，就得到了前三个关节应实现的朝向。类似地，用 <i>W</i> − <i>P</i> 的方向构造前臂基准矩阵 <i>M</i><sub>567</sub>。这里的交点是轴线构造得到的几何点，不能忽略偏置后直接把理想三角形的顶点当作它。

对 <i>M</i><sub>123</sub> = (<i>m</i><sub>ij</sub>) 作 ZYZ 分解，下标从 1 开始。普通位形的一组解为

<!-- TeX:
\begin{aligned}
\alpha&=\operatorname{atan2}(m_{23},m_{13}),\\[3pt]
\beta&=\operatorname{atan2}(\sqrt{m_{31}^2+m_{32}^2},m_{33}),\\[3pt]
\gamma&=\operatorname{atan2}(m_{32},-m_{31}).
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/zyz.svg" alt="肩部 ZYZ 分解的三个角"></p>

**肩部的两组解**。按这套关节正方向，第一组的 J2 取 −β。换到另一组时，J2 反号，J1、J3 各加 180°：

<!-- TeX:
\begin{aligned}
(q_1,q_2,q_3)_{\rm A}&=(\alpha,-\beta,\gamma),\\[4pt]
(q_1,q_2,q_3)_{\rm B}&=(\alpha+180^\circ,\ \beta,\ \gamma+180^\circ).
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/shoulder-branches.svg" alt="肩部两支解：第一支为 α、−β、γ，第二支为 α 加 180°、β、γ 加 180°"></p>

例如 α = 20°、β = 40°、γ = 30° 时，第一组是 (20°, −40°, 30°)，第二组按 360° 周期折回后是 (−160°, 40°, −150°)。两组给出相同的肩部朝向，选解还要看限位和参考姿态。

- **β = 0°**：只能分辨和 α + γ。源码在相应退化分支保留参考 J1，再用总角度补出 J3。
- **β = 180°**：只能分辨差 α − γ。这是一般 ZYZ 的另一处奇异，不代表本机 J2 可以转到 180°。

两种情况都是万向节锁：第一次和第三次旋转的轴共线。同向时两个角相加，反向时相减。

### 6.5 从剩余旋转求 CCS 腕部 J5、J6、J7

上臂和前臂已经贡献了一部分旋转，腕部只需补上剩下的部分。设 <i>R</i><sub>F</sub> 是法兰在臂基座系下的旋转，先求

<!-- TeX:
D=M_{567}^T R_F.
-->

<p align="center"><img src="./skye_dual_arm_ik_math/relative.svg" alt="前臂到法兰的剩余旋转"></p>

对 <i>D</i> = (<i>d</i><sub>ij</sub>) 做 ZYX 分解。注意这里分解的不是原始 TCP 旋转矩阵：

<!-- TeX:
\begin{aligned}
\alpha&=\operatorname{atan2}(d_{21},d_{11}),\\[3pt]
\beta&=\operatorname{atan2}(-d_{31},\sqrt{d_{11}^2+d_{21}^2}),\\[3pt]
\gamma&=\operatorname{atan2}(d_{32},d_{33}).
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/zyx.svg" alt="CCS 腕部 ZYX 分解的三个角"></p>

CCS 的关节结果为 (<i>q</i><sub>5</sub>, <i>q</i><sub>6</sub>, <i>q</i><sub>7</sub>) = (<i>α</i>, −<i>β</i>, <i>γ</i>)。J6 的负号来自这套关节定义。`atan2` 同时使用两个分量来确定象限，不需要先猜偏航或滚转的正负。

这个 ZYX 分解在 <i>β</i> = ±90° 处奇异。演示模型的 J6 限位是 ±60°，并不意味着手臂就没有其他奇异位形。还要区分三件事：欧拉角分解不唯一、机械臂雅可比掉秩，以及选择肘平面时投影退化。

**本版 CCS 的实现细节：** 普通分支调用 `FX_Matrix2ZYX` 后，没有用其布尔返回值判断成功与否，并把对应腕部退化标志置为假。不要把旁边 SRS 腕的处理照搬过来，假定 CCS 会自动尝试另一组腕角，或只凭 `m_Output_IsDeg` 全零就判定可用。仍须检查限位和 FK。

### 6.6 SDK 怎样决定最终返回哪一组？

对候选关节角，`FX_MinDif_Circle` 按最短圆周角差比较，选解时用到的距离可概括为

<!-- TeX:
D(q,q_{\rm ref})=\sum_{j=1}^7
\left|\operatorname{wrap}_{180^\circ}(q_j-q_{{\rm ref},j})\right|.
-->

<p align="center"><img src="./skye_dual_arm_ik_math/score.svg" alt="七个关节的最短圆周角差绝对值之和"></p>

源码按肩、肘、腕组合比较候选，再检查关节限位和 J6/J7 耦合边界。不要假定最近的一组超限后，库一定会自动改用下一组合格解。圆周距离近也不代表有限行程关节可以跨过机械止挡，所以算例另外检查了实际关节数值的跳变。

`m_Output_RetJoint` 是选中解。`m_OutPut_Result_Num` 和 `m_OutPut_AllJoint` 用于查看当前冗余方向下的候选；Python 中后者是 64 个数，可按 `np.asarray(out.m_OutPut_AllJoint).reshape(8, 8)[:out.m_OutPut_Result_Num, :7]` 取出各行的前七个角。候选不一定合法，也不是七轴臂连续解集的全部。

## 7. 两只手抓同一件物体，怎样保证它们不互相拉扯？

第 4 节只是共同平移。更一般的任务是让箱子沿轨迹 <sup>B</sup><i>T</i><sub>O</sub>(<i>t</i>) 运动。假设两侧都是刚性抓取、没有滑动，在抓稳时刻 <i>t</i><sub>0</sub> 记录两只手相对箱子的固定变换：

<!-- TeX:
\begin{aligned}
G_L&=({}^BT_O(t_0))^{-1}{}^BT_{C_L}(t_0),\\[3pt]
G_R&=({}^BT_O(t_0))^{-1}{}^BT_{C_R}(t_0).
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/grasp.svg" alt="两只手相对于箱子的抓取变换"></p>

以后只规划一个箱子的位姿，每个时刻生成一对目标：

<!-- TeX:
\begin{aligned}
{}^BT_{C_L}^*(t)&={}^BT_O(t)G_L,\\[3pt]
{}^BT_{C_R}^*(t)&={}^BT_O(t)G_R.
\end{aligned}
-->

<p align="center"><img src="./skye_dual_arm_ik_math/object.svg" alt="从箱子位姿生成左右手的同步目标"></p>

把两式相除，可以消掉箱子的运动，得到整个搬运过程都应保持的量：

<!-- TeX:
({}^BT_{C_L}^*(t))^{-1}{}^BT_{C_R}^*(t)=G_L^{-1}G_R.
-->

<p align="center"><img src="./skye_dual_arm_ik_math/constraint.svg" alt="刚性抓取时两手相对变换保持不变"></p>

这就是代码中 `rel0` 和 `rel` 的由来。相对位姿要用两侧 **FK 回代后的结果** 检查。只比较两手距离会漏掉夹爪相对扭转；只比较相对位姿又会漏掉两只手一起偏离目标的情况。因此代码做了两种检查。

举个反例：箱子绕中心旋转 90° 时，两个抓点通常沿不同圆弧运动。如果只把两只手各自原地旋转 90°，两手间距虽然不变，抓点却没有跟着箱子走。

规划整条轨迹时，每个采样时刻都需要：

1. 从同一个物体位姿产生左右目标，用上一对通过检查的角度做参考。
2. 分别求 IK，校验两侧绝对位姿和两手相对位姿。任一侧失败就停止接收新帧，重新选择肘向、抓点或物体路径。
3. 检查两臂之间、手臂与躯干、物体与环境的碰撞和间隙；按统一时间轴检查关节位置、速度、加速度和插值段。单独对两侧端点做关节插值，一般不能保持中间的刚性抓取关系。
4. 实机还要处理负载、夹持力、同步误差和内力。几何 IK 不会计算两只手互相挤压的力，也不能保证抓得住箱子。

## 8. 什么时候要把 14 个关节放在一起解？

若左右目标固定，且没有跨臂约束，两次单臂 IK 最直接。如果左臂的最近解会撞到右肘，或要求两臂共同避障，就要比较**整对**候选，必要时做联合优化。

用几何雅可比可以看清楚这种区别。设两侧速度都表达在 <i>B</i> 系，并在各自 TCP 处取线速度。这里按 <i>V</i><sub>i</sub> = [<i>v</i><sub>i</sub>; <i>ω</i><sub>i</sub>] 排列，使用统一的长度单位，关节角速度用 rad/s。固定机身时有

<!-- TeX:
\begin{bmatrix}V_L\\V_R\end{bmatrix}
=
\underbrace{\begin{bmatrix}J_L&0\\0&J_R\end{bmatrix}}_{J\in\mathbb R^{12\times14}}
\begin{bmatrix}\dot q_L\\\dot q_R\end{bmatrix}.
-->

<p align="center"><img src="./skye_dual_arm_ik_math/jacobian.svg" alt="固定机身时的 12 行 14 列分块雅可比矩阵"></p>

其中 <i>J</i><sub>i</sub> 是 6 × 7。如果 <i>J</i> 满行秩，零空间维数是 14 − 12 = 2。在没有其他约束的瞬时速度问题中，

<!-- TeX:
\dot q=J^\dagger V+(I_{14}-J^\dagger J)z.
-->

<p align="center"><img src="./skye_dual_arm_ik_math/nullspace.svg" alt="两臂的关节速度和零空间项"></p>

第一项实现两手速度，第二项可以用来让关节远离限位、让两肘分开。它只在一阶近似下不改变 TCP 速度，积分后仍要回代。若刚性物体的角速度为 <i>ω</i><sub>O</sub>，两抓点的线速度应满足 <i>v</i><sub>i</sub> = <i>v</i><sub>O</sub> + <i>ω</i><sub>O</sub> × (<i>p</i><sub>i</sub> − <i>p</i><sub>O</sub>)，而不是总让两手线速度相等。

SDK 的 `ZSPType` 是在几何 IK 里选择肘平面；上式是用雅可比做微分 IK。两种方法都利用冗余，但并非相同算法。需要硬性关节限位、避碰距离和速度上限时，可以将约束放进同一个优化问题，见[全身控制讲义](./skye_whole_body_control_zh.md)第 3 节的速度级二次规划（示例未实现避碰）。

如果固定机身找不到合格的双臂构型，或想减少两臂关节的运动量，可以放开腰和升降。此时同一个 <i>b</i> 同时影响两肩，不能让左臂挑一套腰角、右臂挑另一套。[全身控制讲义](./skye_whole_body_control_zh.md)继续推导这 17 个变量怎样一起求解。

## 9. 求解失败时，按什么顺序排查？

先看 [Python 封装](../SDK/00040701/PYTHON_SDK/GentoRobot.py) 的实际返回值。此版 `inverse_kinematics` 成功返回更新后的结构体，出错可能返回负整数。不能用 `if out:` 判断成功，因为 Python 中负整数也是真值。

- **`-1000`**：先确认两臂都已完成运动学初始化，模型和臂编号正确。
- **`-1010`**：检查目标是否不可达或接近奇异。先做零位移测试，再查 mm/m、左右安装变换、工具是否扣了两次、肩腕距和肘平面方向。失败时输出区可能仍有参考角，不能把它当解。
- **`-1011`**：检查关节超限和腕部干涉。J6、J7 单独看都在范围内，也可能违反耦合边界。不要把超限角直接截断后继续使用。
- **只有右臂失败**：查 `arm_idx`、右臂自己的参考角和安装矩阵。可以在离线代码中只给 `goals[1][0, 3]` 额外加 3000 mm，确认右侧报错后没有返回整对结果。
- **两侧都成功，实物却对不齐**：核对机型、机械零位、工具标定、相机外参和状态时间戳。FK 回代只能检验同一模型内的一致性。

特别注意模型差异：[控制器 V3.0 默认配置样例](../控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini) 中 J2 是 ±98°，而本讲义复用的 C++ 手填示例是 ±120°。实机轴数正确，并不意味着样例的限位、安装参数和工具偏置也与实机相同。用于实机前应以匹配该台设备的参数和标定为准。

## 10. 对照 SDK 继续读

1. [双臂基础运动学 Python 示例](../SDK/00040701/PYTHON_EXAMPLE/example_kine_arms_BasicKinematics.py)：看左右臂如何分别传参考关节角。原示例包含连接控制器的步骤，不是本文的离线脚本。
2. [带 Skye 机身的 Python 示例](../SDK/00040701/PYTHON_EXAMPLE/example_kine_BasicKinematics_withGentoSkyeBody.py)：重点读步骤 13–15 的目标换系、单臂 IK 和 FK 验证。固定机身时无需重新求机身逆解。
3. [机身运动学实现](../SDK/00040701/C_SDK/Kinematics/SkyeBodyKinematics/FXSkyeBodyKinematics.cpp)：查 `OnKineLR`，看机身变换如何分别乘左右安装矩阵。
4. [手臂解析 IK](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp)：查 `FX_InvKine_Pilot`、`m_InvTool`、`Jv3`、`ref_vx`、`A_M123`、`A_M567_tran` 和 `m_Output_IsJntExd`，对应第 6 节各步。
5. [旋转矩阵分解](../SDK/00040701/C_SDK/FXUtility/FXMath/FXMatrix.cpp) 与[圆周角差](../SDK/00040701/C_SDK/FXUtility/FXMath/FXMath.cpp)：查 `FX_Matrix2ZYZ_DGR`、`FX_Matrix2ZYX`、`FX_MinDif_Circle`。

相关讲义：[Skye 全身控制](./skye_whole_body_control_zh.md) · [UMI 到 Gento 全身逆解流程](../docs/UMI到Gento全身逆解流程.md)。厂商资料：[Skye 规格](https://docs.gentorobotics.ai/zh-CN/skye/specifications/) · [下载中心](https://docs.gentorobotics.ai/zh-CN/resources/downloads/)。
