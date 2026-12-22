# Gento Skye 双臂逆运动学

> 适用范围：Skye、每臂 7 轴、CCS 腕，参考本地 SDK `00040701`。本文使用 SDK 演示模型进行离线运动学计算，不连接控制器。

两只夹爪已经抓住箱子两侧。保持机身和夹爪朝向固定，让两只夹爪沿公共基座的竖直方向上移 20 mm。

**固定机身时，每只手的完整目标位姿都可以用一次单臂 IK 求解。** 左右臂各自使用自己的安装坐标系、工具变换和参考关节角。两只手抓同一个物体时，从同一个物体位姿生成两手目标，并一起校验关节解和运动路径。

**目录**

- [1. 任务与约束](#1-任务与约束)
- [2. 坐标系与目标位姿](#2-坐标系与目标位姿)
- [3. SDK 双臂求解流程](#3-sdk-双臂求解流程)
- [4. 离线算例：双臂上移 20 mm](#4-离线算例双臂上移-20-mm)
- [5. 故障排查](#5-故障排查)
- [6. 刚性抓取与联合求解](#6-刚性抓取与联合求解)
- [7. CCS 单臂逆解原理](#7-ccs-单臂逆解原理)
- [8. M6 单臂逆解算例](#8-m6-单臂逆解算例)
- [附录 A. 演示模型与关节正轴](#附录-a-演示模型与关节正轴)
- [附录 B. RViz 回放](#附录-b-rviz-回放)
- [参考资料](#参考资料)

## 1. 任务与约束

实机配置是腰 2 轴、升降 1 轴、头 2 轴、左右臂各 7 轴。底盘固定。本题把腰和升降锁在当前值，头也不动。头部关节不在从机身到夹爪的运动链上；若目标来自头部相机，头部姿态会影响相机到机身的坐标变换。

按 `skye_body_forward_kinematics` 的输入顺序记录当前机身状态。

*b* = [升降量（mm），腰部俯仰（°），腰部旋转（°）]

机身状态 *b* 是已知量，可以包含非零的升降量和腰角。只要 *b* 在求解和运动期间保持固定，机身部分只需要计算**正运动学（FK）**。

未知量是两组关节角。下文统一按左臂在前、右臂在后排列：

![左右臂关节向量与 14 维联合关节向量](./skye_dual_arm_ik_math/joints.svg)

每只手的位置占 3 个自由度，朝向占 3 个。两手完整位姿通常给出 12 个独立约束。若两臂都不在奇异位形，局部还剩两个自由度，直观上就是左肘和右肘各有一点摆放余地。它们不是两根可以随便转动的指定关节。

SDK 的 `TargetTCP` 需要每只夹爪工具中心点（TCP）的完整位姿。仅做平移时，保留各臂当前正解的旋转部分。若朝向真的任意，则应把它作为可选变量，不能默认用单位矩阵代替“任意朝向”。

## 2. 坐标系与目标位姿

### 2.1 变换记号与坐标系

![^A T_C](./skye_dual_arm_ik_math/inline-transform.svg) 表示**从 C 系到 A 系**的坐标变换。读这个符号时，先看右下标 C（从哪里来），再看左上标 A（到哪里去）。

看矩阵的前三行：前三列给出 C 系三根轴在 A 系中的方向，最后一列给出 C 系原点在 A 系中的位置。

下标 *i* 表示手臂：左臂用 L（`arm_idx=0`），右臂用 R（`arm_idx=1`）。

- **公共基座** *B*：本文的“向上”指 +![Z_B](./skye_dual_arm_ik_math/inline-z-b.svg)。
- **手臂安装基座** ![S_L](./skye_dual_arm_ik_math/inline-s-l.svg)、![S_R](./skye_dual_arm_ik_math/inline-s-r.svg)：也叫“肩坐标系”。安装原点与几何解中的 J2 肩点不同。
- **腕心** ![W_i](./skye_dual_arm_ik_math/inline-w-i.svg)、**法兰** ![F_i](./skye_dual_arm_ik_math/inline-f-i.svg)、**工具中心点** ![C_i](./skye_dual_arm_ik_math/inline-c-i.svg)：沿着手臂向外依次经过这三个坐标系。TCP 坐标系 ![C_i](./skye_dual_arm_ik_math/inline-c-i.svg) 的原点可以选在夹爪两指之间。
- **物体** *O*：固定在箱子上的坐标系。

### 2.2 从公共基座换到手臂安装系

机身正解给出两块矩阵：

![机身正解返回左右臂的安装变换](./skye_dual_arm_ik_math/mounts.svg)

设置好工具后，单臂正解 ![FK_i(q_i)](./skye_dual_arm_ik_math/inline-fk.svg) 返回夹爪 TCP 系 ![C_i](./skye_dual_arm_ik_math/inline-c-i.svg) 相对手臂安装系 ![S_i](./skye_dual_arm_ik_math/inline-s-i.svg) 的位姿。左乘对应的安装矩阵，就得到两只手在公共基座系 B 中的实际位姿：

![两只手在公共基座系下的正解](./skye_dual_arm_ik_math/fk.svg)

左臂的方程不含 ![q_R](./skye_dual_arm_ik_math/inline-q-r.svg)，右臂的方程不含 ![q_L](./skye_dual_arm_ik_math/inline-q-l.svg)。这就是固定机身、已知两手目标时能分开求解的原因。把安装变换移到等号另一侧，得到实际要填进两个 `TargetTCP` 的矩阵：

![将两手的目标位姿分别变换到各自的臂基座系](./skye_dual_arm_ik_math/targets.svg)

星号表示目标。如果目标已经在各自的臂基座系下，就跳过这一步。如果目标来自相机 *K*，先用标定和当前关节状态求出相机到公共基座的变换，再用它左乘相机系中的夹爪目标位姿：

![将相机系 K 中的夹爪目标位姿变换到公共基座系 B](./skye_dual_arm_ik_math/camera-target.svg)

不能直接把相机系的数值当成机身系的数值。

### 2.3 左右臂安装矩阵

取演示状态 `b = [80, 0, 0]`。本地 SDK 机身正解返回以下结果，平移单位为 mm：

![机身状态为 80、0、0 时左右臂的安装矩阵](./skye_dual_arm_ik_math/frames.svg)

上图左边的矩阵把左臂安装系 ![S_L](./skye_dual_arm_ik_math/inline-s-l.svg) 中的坐标换到公共基座系 B。单独看这张矩阵：

![左臂安装矩阵，安装原点为 (0, 56, 513.5) mm](./skye_dual_arm_ik_math/left-mount.svg)

左上角 3×3 旋转矩阵的三列，分别是左臂安装系 ![S_L](./skye_dual_arm_ik_math/inline-s-l.svg) 的三根轴在公共基座系 B 中的方向：

- 第一列 [1, 0, 0]ᵀ：左臂的 +![X_{S_L}](./skye_dual_arm_ik_math/inline-x-sl.svg) 与 +![X_B](./skye_dual_arm_ik_math/inline-x-b.svg) 同向。
- 第二列 [0, 0, −1]ᵀ：左臂的 +![Y_{S_L}](./skye_dual_arm_ik_math/inline-y-sl.svg) 沿 −![Z_B](./skye_dual_arm_ik_math/inline-z-b.svg)，指向下方。
- 第三列 [0, 1, 0]ᵀ：左臂的 +![Z_{S_L}](./skye_dual_arm_ik_math/inline-z-sl.svg) 沿 +![Y_B](./skye_dual_arm_ik_math/inline-y-b.svg)，指向左侧。

第四列的前三个数 [0, 56, 513.5]ᵀ 是左臂安装原点 ![S_L](./skye_dual_arm_ik_math/inline-s-l.svg) 在 B 系中的位置，单位为 mm。最后一行 [0, 0, 0, 1] 是齐次坐标的固定写法。

右臂矩阵按同样的方法读。第二列是 [0, 0, 1]ᵀ，所以 +![Y_{S_R}](./skye_dual_arm_ik_math/inline-y-sr.svg) 沿 +![Z_B](./skye_dual_arm_ik_math/inline-z-b.svg)，指向上方。第三列是 [0, −1, 0]ᵀ，所以 +![Z_{S_R}](./skye_dual_arm_ik_math/inline-z-sr.svg) 沿 −![Y_B](./skye_dual_arm_ik_math/inline-y-b.svg)。右臂的局部 Y 轴和 Z 轴都与左臂相反，两边仍然都是右手坐标系。右臂安装原点 ![S_R](./skye_dual_arm_ik_math/inline-s-r.svg) 在 B 系中的位置是 [0, −56, 513.5]ᵀ mm。

下图按 `b = [80, 0, 0]` 画，从后方沿 `+X_B` 看，左边是机器人左侧。水平间距已拉开，便于看清轴向；数值仍是讲义里的安装位置。两边高度相同，都是 `Z = 513.5 mm`。

![左右臂安装系后视示意图：左臂正 Y 朝下，右臂正 Y 朝上](./skye_dual_arm_ik_math/mirrored-mounts.svg)

### 2.4 上移 20 mm 的局部位移

由于 +![Y_{S_L}](./skye_dual_arm_ik_math/inline-y-sl.svg) 朝下、+![Y_{S_R}](./skye_dual_arm_ik_math/inline-y-sr.svg) 朝上，同一个向上的位移 ![Δp_B = [0, 0, 20]ᵀ](./skye_dual_arm_ik_math/inline-lift.svg) 换到两侧得到：

![同一上移量在左臂系为负 Y，在右臂系为正 Y](./skye_dual_arm_ik_math/lift.svg)

位移只改变方向的表示，换系时乘旋转矩阵的转置。左臂旋转矩阵的转置乘上向上的位移：

![上移 20 mm 在左臂安装系下为 (0, −20, 0) mm](./skye_dual_arm_ik_math/left-lift.svg)

右臂对应的计算是：

![上移 20 mm 在右臂安装系下为 (0, 20, 0) mm](./skye_dual_arm_ik_math/right-lift.svg)

所以，给两个**局部**矩阵都加 20 mm 的 Y，会让左手下降、右手上升。更稳妥的办法是先在 *B* 系给两个目标的 Z 都加 20 mm，再各自换系。机身俯仰或旋转改变后也能沿用这段代码，无需记左右符号。

### 2.5 左手目标位置的换算

注意区分**位移**和**点**。位移只需旋转；绝对位置还要减去安装原点。设安装变换为 ![(R_i, t_i)](./skye_dual_arm_ik_math/inline-mount.svg)，目标为 ![(R\*, p\*)](./skye_dual_arm_ik_math/inline-target.svg)，则

![目标旋转和位置的换系公式](./skye_dual_arm_ik_math/pose.svg)

![蓝色是公共基座系，绿色是左臂安装系。橙色目标点 P 在安装原点下方 241.964 mm，因此沿左臂向下的正 Y 轴读数为正 241.964 mm。](./skye_dual_arm_ik_math/left-tcp-frames.svg)

橙色的 P 是上抬后的左手 TCP 目标。沿绿色折线从安装原点读到 P，依次是左臂的 **+X、+Z、+Y** 三个分量。折线只是为了量出坐标，不是夹爪的运动轨迹。写成坐标时，仍按 **X、Y、Z** 排列。

为什么图里左臂的 Y 是正数，前面却说上抬要减 20 mm？**241.964 mm 是位置，−20 mm 是位移。** 左手原来在安装原点下方 `513.5 − 251.536 = 261.964 mm`。上抬后仍在原点下方，距离缩短到 `513.5 − 271.536 = 241.964 mm`。所以左臂的 Y 坐标变化了 `241.964 − 261.964 = −20 mm`。

把 B 系中的目标点换回左臂安装坐标系，用左臂安装矩阵的逆：

![左臂安装矩阵的逆，从公共基座系 B 换到左臂安装系](./skye_dual_arm_ik_math/left-mount-inverse.svg)

对这个目标点，先减去安装原点：

![目标点减去安装原点得到 (587.352, 109.626, −241.964) mm](./skye_dual_arm_ik_math/left-target-offset.svg)

再乘左臂旋转矩阵的转置：

![左手目标在左臂安装系中的位置为 (587.352, 241.964, 109.626) mm](./skye_dual_arm_ik_math/left-target-local.svg)

结果就是左手目标在左臂安装坐标系中的位置 [587.352, 241.964, 109.626]ᵀ mm。直接用上面的 4×4 逆矩阵乘齐次坐标 [587.352, 165.626, 271.536, 1]ᵀ，得到相同的三个数。

## 3. SDK 双臂求解流程

### 3.1 设置工具与选择目标

法兰 ![F_i](./skye_dual_arm_ik_math/inline-f-i.svg) 是手臂末端用来安装夹爪的坐标系，TCP ![C_i](./skye_dual_arm_ik_math/inline-c-i.svg) 是夹爪上作为控制目标的点。夹爪固定在法兰上，两者之间有一个固定的安装变换。`set_tool(i, T_F_C)` 设置的就是从法兰到 TCP 的这个变换 ![^{F_i}T_{C_i}](./skye_dual_arm_ik_math/inline-tool.svg)。

正解由法兰位姿得到 TCP 位姿：

![正解：TCP 位姿等于法兰位姿右乘工具变换](./skye_dual_arm_ik_math/flange-fk.svg)

逆解要把这个工具变换去掉，从 TCP 目标退回法兰目标：

![逆解：法兰目标位姿等于 TCP 目标位姿右乘工具变换的逆](./skye_dual_arm_ik_math/flange-ik.svg)

如果已经调用 `set_tool(i, T_F_C)` 设置了工具，就把夹爪 TCP 的目标传给 `inverse_kinematics`。SDK 内部会右乘工具变换的逆，换算出对应的法兰目标，再继续求腕心和关节角。

如果工具保持单位矩阵，SDK 会把传入的目标当作法兰目标。这时若手中的目标描述的是夹爪 TCP，就要自己先把 TCP 目标右乘 ![(^{F_i}T_{C_i})^{-1}](./skye_dual_arm_ik_math/inline-tool-inverse.svg)，换成法兰目标。

每条臂只应用一次工具变换。若两只夹具的安装方向或偏移不同，分别设置各自的工具变换。

### 3.2 构造参数与调用逆解

使用同一时刻的机身状态、左右臂反馈和目标。

1. 读取 *b*, ![q_L,ref](./skye_dual_arm_ik_math/inline-q-l-ref.svg), ![q_R,ref](./skye_dual_arm_ik_math/inline-q-r-ref.svg)。第一帧用两臂各自的当前关节角。离线规划下一帧时，用上一帧**整对通过校验**的解作参考。
2. 计算一次机身 FK，取出两个安装变换。按第 2.2 节将两个目标分别换到各自的手臂安装系。
3. 新建两份 `FX_InvKineSolverParams`。每份写入自己的 `m_Input_IK_RefJoint`（7 个角，度）、`m_Input_IK_TargetTCP`（4 × 4 矩阵按行展开成 16 个数）和 `m_Input_IK_ZSPType`（本例取 `0`）。
4. 分别调用 `inverse_kinematics(0, left_params)` 和 `inverse_kinematics(1, right_params)`。函数可以先后调用。执行运动时，两臂共用时间轴。
5. 两边都要检查返回类型、诊断标记、关节角和 FK 残差。只有两侧都通过校验，才接收这一帧的整对关节解。

## 4. 离线算例：双臂上移 20 mm

### 4.1 初始姿态与演示参数

下图画的是**上抬前**的姿态。机身固定在 `[80 mm, 0°, 0°]`，左右臂各用一组参考关节角做正解。从机身向外看，手臂从安装原点 S 经过肩点 A 和肘部 J4，到达腕心 W。蓝色实线通向法兰 F，紫色虚线从法兰延伸到夹爪的工具中心点 C（TCP）。

![上图为双臂初始姿态的俯视投影，两肘朝外，两手朝前内侧。下图为末端侧视图：腕心 W 到法兰 F 为 95 mm，法兰沿自身正 Z 轴到 TCP 为 100 mm，两段共 195 mm。](./skye_dual_arm_ik_math/ccsm6-reference-tool.svg)

工具矩阵的 `tool[2, 3]` 取 100 mm。腕心到法兰的 95 mm 已经写在 `DH` 的最后一行。`set_tool()` 只需要法兰到 TCP 的那一段，对应图中的紫色虚线。两段在本例中同轴，第 7.1 节从 TCP 反推腕心时才把它们相加。若把 195 mm 填进工具矩阵，正解就会把腕心到 TCP 的距离算成 `95 + 195 = 290 mm`。

这里的 **+Z 是法兰自己的轴**，会随手腕转动。看俯视图，两侧工具都向前、向内伸，图上看不到高度变化。抬箱子时要增加的 20 mm 则沿公共基座系的 +Z 方向，改的是两手的目标高度，工具长度始终不变。

离线脚本使用 SDK 的演示参数。 [C++ 双臂示例](../SDK/00040701/C_EXAMPLE/example_kine_DualArm_BasicKinematics.cpp)

- `DH`（`dh_ccsm6`）：定义连杆长度、关节轴方向和偏移，决定各关节怎样连接。各列和关键尺寸见[附录 A](#附录-a-演示模型与关节正轴)。
- `REF`：左、右臂各 7 个角，单位为度。正解用它们算出图中的初始姿态，逆解用它们选择肘部构型和关节解。
- `PNVA`：每个关节的位置上限、位置下限、速度上限和加速度上限。算出一个满足角度范围的终点，不代表运动过程满足速度和加速度限制。
- `BOUND`：限制腕部 J6 和 J7 能同时取哪些角度。即使两个角分别在各自的范围内，组合起来仍可能发生机械干涉。

本例只计算运动学，初始化时将重力、质量、质心和惯量填零。估算搬运力矩时需要对应的动力学参数。实机求解应使用匹配设备的几何标定、关节限制、左右工具变换和实时反馈。

### 4.2 准备环境与运行脚本

在 Linux 下进入仓库根目录 `tianji_gento_skye_sdk/`，使用已安装 NumPy 的 Python 3。下面的命令在共享库缺失时编译 SDK，并为当前终端设置 `PYTHONPATH`。编译产物写入 SDK 目录。 [SDK 编译脚本](../SDK/00040701/linux_auto_compile.sh)

```bash
SDK="SDK/00040701"
test -f "$SDK/PYTHON_SDK/libGentoSDKPY.so" || bash "$SDK/linux_auto_compile.sh"
export PYTHONPATH="$PWD/$SDK${PYTHONPATH:+:$PYTHONPATH}"
```

将下面的代码保存为 `skye_dual_ik_demo.py`，在同一终端运行 `python3 -B skye_dual_ik_demo.py`。脚本先做一次零位移回代，再从同一初始姿态计算上移 20 mm。代码中的 `NativeIK` 用于读取当前 SDK 版本的诊断标记，布局说明见[第 5.2 节](#52-python-诊断标记的结构体布局)。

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

### 4.3 关节角与 TCP 位置

上移 20 mm 后，本地离线算例的两组关节角约为（单位：度，顺序 J1 到 J7）：

```text
L   12.75203  -42.20286   15.22383  -82.35093  -13.52744  -2.02132   8.81681
R  -12.75203  -42.20286  -15.22383  -82.35093   13.52744  -2.02132  -8.81681
```

演示模型、参考姿态和目标都对称，因此本例的 J1、J3、J5、J7 左右反号，J2、J4、J6 左右同号。

关节角的正负取决于各臂的关节轴和安装方向，见[附录 A](#附录-a-演示模型与关节正轴)。例如零位时，左臂 J7 加 10° 会使 TCP 的 Z 增加，右臂 J7 加 10° 会使 TCP 的 Z 减少。

右臂 IK 仍然用右臂自己的目标位姿和参考角。改一下右侧工具长度或参考肘向，右臂结果就可能不再是左臂对应角取负。

左右 TCP 的 Z 都从约 251.536 mm 变成 271.536 mm。左手 Y 约为 +165.626 mm，右手约为 −165.626 mm。

### 4.4 用 FK 校验两侧结果

把每侧关节解代回原来的运动链，再在公共基座系比较目标 TCP 与实际 TCP。

![将关节解代回正运动学](./skye_dual_arm_ik_math/verify.svg)

位置误差取两点距离，朝向误差取使两组坐标轴重合所需的最小转角。

![位置误差和旋转角误差](./skye_dual_arm_ik_math/residual.svg)

`arccos` 返回弧度，代码转成度再判断。`clip` 防止舍入误差让输入略超出 [−1, 1]。不要直接相减两组 RPY：例如 179° 与 −179° 只差 2°，逐项作差却会得到 358°。

本例上移后每侧位置残差约 6.9 × 10⁻⁶ mm，朝向残差约 0.00057°。脚本对单臂目标和双手相对位姿都使用 0.1 mm、0.01° 作为离线回代容差。

零位移时优先检查 TCP 是否回到原处，不要求七个关节角逐项完全相同。同一个末端位姿可以对应多个肘部构型。反过来，即使 FK 与 IK 一致，若两者共用了错误的工具长度或错误的安装标定，实机仍会偏离目标。

两手相对位姿的计算见[第 6.1 节](#61-从物体位姿生成双手目标)。起点和终点的姿态可在[附录 B 的 RViz 回放](#附录-b-rviz-回放)中查看。

## 5. 故障排查

### 5.1 按返回值和症状排查

先看 [Python 封装](../SDK/00040701/PYTHON_SDK/GentoRobot.py) 的实际返回值。此版 `inverse_kinematics` 成功返回更新后的结构体，出错可能返回负整数。不能用 `if out:` 判断成功，因为 Python 中负整数也是真值。

- `-1000`：先确认两臂都已完成运动学初始化，模型和臂编号正确。
- `-1010`：检查目标是否不可达或接近奇异。先做零位移测试，再查 mm/m、左右安装变换、工具是否扣了两次、肩腕距和肘平面方向。失败时输出区可能仍有参考角，不能把它当解。
- `-1011`：检查关节超限和腕部干涉。J6、J7 单独看都在范围内，也可能违反耦合边界。不要把超限角直接截断后继续使用。
- **只有右臂失败**：查 `arm_idx`、右臂自己的参考角和安装矩阵。可以在离线代码中只给 `goals[1][0, 3]` 额外加 3000 mm，确认右侧报错后没有返回整对结果。
- **两侧都成功，实物却对不齐**：核对机型、机械零位、工具标定、相机外参和状态时间戳。FK 回代只能检验同一模型内的一致性。

特别注意模型差异：[控制器 V3.0 默认配置样例](../控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini) 中 J2 是 ±98°，而本讲义复用的 C++ 手填示例是 ±120°。实机轴数正确，并不意味着样例的限位、安装参数和工具偏置也与实机相同。用于实机前应以匹配该台设备的参数和标定为准。

### 5.2 Python 诊断标记的结构体布局

本地 `00040701` 的 [FXType.h](../SDK/00040701/C_SDK/Common/FXType.h) 把 `FX_BOOL` 定义为 1 字节的 `unsigned char`，而 Python 封装在 IK 结果中用了 4 字节的 `c_int`。在本机 Linux 上按 [C++ 头文件](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.h) 实测，结构体大小为 992 字节，Python 原结构为 1032 字节。七个返回角的位置相同，但 `m_Output_JntExdTags` 的起始偏移分别是 852 和 876。直接读 Python 原标记会将正常解误判为超限。

因此调用仍用 SDK 原参数类型，成功后才按本地 C++ 布局复制并读取结果。这里的布局仅针对这份源码编译的库；换 SDK 版本或平台时须重新核对，不能靠忽略标记来解决误报。

## 6. 刚性抓取与联合求解

### 6.1 从物体位姿生成双手目标

第 4 节只是共同平移。更一般的任务是让箱子沿轨迹 ![^B T_O(t)](./skye_dual_arm_ik_math/inline-object.svg) 运动。假设两侧都是刚性抓取、没有滑动，在抓稳时刻 ![t_0](./skye_dual_arm_ik_math/inline-t-0.svg) 记录两只手相对箱子的固定变换：

![两只手相对于箱子的抓取变换](./skye_dual_arm_ik_math/grasp.svg)

以后只规划一个箱子的位姿，每个时刻生成一对目标：

![从箱子位姿生成左右手的同步目标](./skye_dual_arm_ik_math/object.svg)

用左手目标变换的逆左乘右手目标变换，箱子位姿在乘积中抵消。得到的右手相对左手的位姿在整个搬运过程中保持固定。

![刚性抓取时两手相对变换保持不变](./skye_dual_arm_ik_math/constraint.svg)

这就是代码中 `rel0` 和 `rel` 的由来。相对位姿要用两侧 **FK 回代后的结果** 检查。只比较两手距离会漏掉夹爪相对扭转；只比较相对位姿又会漏掉两只手一起偏离目标的情况。因此代码做了两种检查。

举个反例：箱子绕中心旋转 90° 时，两个抓点通常沿不同圆弧运动。如果只把两只手各自原地旋转 90°，两手间距虽然不变，抓点却没有跟着箱子走。

### 6.2 沿整条路径校验和同步

按以下步骤校验整条轨迹。

1. 从同一个物体位姿产生左右目标，用上一对通过检查的角度做参考。
2. 分别求 IK，校验两侧绝对位姿和两手相对位姿。任一侧失败就停止接收新帧，重新选择肘向、抓点或物体路径。
3. 检查两臂之间、手臂与躯干、物体与环境的碰撞和间隙；按统一时间轴检查关节位置、速度、加速度和插值段。单独对两侧端点做关节插值，一般不能保持中间的刚性抓取关系。
4. 实机还要处理负载、夹持力、同步误差和内力。几何 IK 不会计算两只手互相挤压的力，也不能保证抓得住箱子。

### 6.3 跨臂约束与联合优化

若左右目标固定，且没有跨臂约束，两次单臂 IK 最直接。如果左臂的最近解会撞到右肘，或要求两臂共同避障，就要比较**整对**候选，必要时做联合优化。

用几何雅可比可以看清楚这种区别。设两侧速度都表达在 *B* 系，并在各自 TCP 处取线速度。这里按 ![V_i = [v_i; ω_i]](./skye_dual_arm_ik_math/inline-twist.svg) 排列，使用统一的长度单位，关节角速度用 rad/s。固定机身时有

![固定机身时的 12 行 14 列分块雅可比矩阵](./skye_dual_arm_ik_math/jacobian.svg)

其中 ![J_i](./skye_dual_arm_ik_math/inline-j-i.svg) 是 6 × 7。如果 *J* 满行秩，零空间维数是 14 − 12 = 2。在没有其他约束的瞬时速度问题中，

![两臂的关节速度和零空间项](./skye_dual_arm_ik_math/nullspace.svg)

第一项实现两手速度，第二项可以用来让关节远离限位、让两肘分开。它只在一阶近似下不改变 TCP 速度，积分后仍要回代。若刚性物体的角速度为 ![ω_O](./skye_dual_arm_ik_math/inline-object-omega.svg)，两抓点的线速度应满足：

![抓点线速度等于物体原点的线速度加上角速度与抓点相对位置的叉积](./skye_dual_arm_ik_math/grasp-velocity.svg)

因此，两手的线速度不一定相等。

SDK 的 `ZSPType` 是在几何 IK 里选择肘平面；上式是用雅可比做微分 IK。两种方法都利用冗余，但并非相同算法。需要硬性关节限位、避碰距离和速度上限时，可以将约束放进同一个优化问题，见[带约束的微分逆运动学](./diff_ik_constraints_zh.md)。

如果固定机身找不到合格的双臂构型，或想减少两臂关节的运动量，可以放开腰和升降。此时同一个 *b* 同时影响两肩，不能让左臂挑一套腰角、右臂挑另一套。[全身控制讲义](./skye_whole_body_control_zh.md)继续推导这 17 个变量怎样一起求解。

## 7. CCS 单臂逆解原理

下面以第 4 节上移算例的左臂为例，按 SDK 的几何求解顺序推导普通、非退化位形。右臂在自己的 ![S_R](./skye_dual_arm_ik_math/inline-s-r.svg) 系下执行相同运算。源码入口是 `FX_Robot_Kine_IK`，型号 `1017` 进入 Pilot CCS 路径。反三角函数得到的角度统一换算为度。 [FXKinematics.cpp](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp)

### 7.1 从 TCP 反推腕心

给定的是工具目标，解肘角要用腕心。先消掉工具，再消掉法兰安装变换：

![从 TCP 目标反推法兰和腕心](./skye_dual_arm_ik_math/wrist.svg)

这里是**右乘**，因为去掉的是运动链最末端的零件。第 2.2 节换基座用的是左乘，因为改变的是整条链的表达坐标系。

记 *A* 为 J2 肩点，*W* 为腕心，*d* = ‖*W* − *A*‖。用同一坐标系计算距离即可。为了和第 4.3 节的结果对应，这一次在 *B* 系手算。演示模型左侧 J2 距安装原点沿局部 Z 轴 174.5 mm，故

![左侧 J2 肩点的位置](./skye_dual_arm_ik_math/shoulder.svg)

在本例的直装工具下，腕心到法兰的 95 mm 和工具的 100 mm 都沿同一轴。左手目标旋转矩阵的第三列约为 (0.776150, −0.563168, −0.283606)ᵀ。从 TCP 沿这根轴退回 195 mm：

![由夹爪目标求腕心位置与肩腕距](./skye_dual_arm_ik_math/distance.svg)

若夹具有侧向偏置或安装旋转，就必须用前面的完整矩阵公式。即使 TCP 位置不动，旋转夹爪也会改变腕心位置，从而改变可达性。

### 7.2 用余弦定理解肘角 J4

这套 CCS 模型的两段几何长度都带有 18 mm 偏置：

![计入 18 mm 偏置的两段有效臂长](./skye_dual_arm_ik_math/lengths.svg)

三角形存在的必要条件是 |*a* − *c*| ≤ *d* ≤ *a* + *c*。在伸直端，源码还会拒绝 *d* + 0.001 ≥ *a* + *c* 的目标。产品规格中的 696 mm 是另一种工作半径口径，不能代替这里的肩腕距上限 *a* + *c* ≃ 602.079 mm。

由 *d*² = *a*² + *c*² − 2*ac* cos θ，得到三角形内角和关节零位修正：

![余弦定理和关节零位修正](./skye_dual_arm_ik_math/elbow.svg)

SDK 形成的两个 J4 角度候选是

![肘关节 J4 的两支候选角](./skye_dual_arm_ik_math/branches.svg)

代入肩腕距 476.404 mm，得到三角形内角 θ ≈ 104.519°，零位修正角 θ₀ ≈ 173.130°。演示模型的 J4 范围为 **−145° 至 +60°**。

- 第一支：θ₀ − θ ≈ **+68.612°**，超过上限。
- 第二支：θ₀ + θ − 360° ≈ **−82.351°**，在范围内，也接近参考角 −79.761°。

下式用未舍入的角度计算，最后才保留三位小数。选中的第二支对应第 4.3 节结果的第四个关节角。

![J4 正角候选超限，负角候选为 −82.351°](./skye_dual_arm_ik_math/j4-values.svg)

这里的加减是肘部几何构型的分支，不是左右手的符号约定，也不是把 *θ* 简单地取正或取负。两支都在范围内时，还要比较整条手臂的构型。

### 7.3 用参考关节角确定肘平面

把肩点和腕心固定，想象上臂和前臂组成的三角形绕肩腕连线转。三条边长度都不变，但肘部可以朝外、朝下或靠近躯干。这就是七轴臂多出来的那个自由度。

设肩腕单位方向为 *u* = (*W* − *A*)/*d*，再取一个参考方向 *v*。SDK 的两次叉乘等价于把 *v* 投影到垂直于 *u* 的平面并归一化：

![把参考方向投影到垂直于肩腕连线的平面](./skye_dual_arm_ik_math/plane.svg)

*u* 和 ![e_x](./skye_dual_arm_ik_math/inline-e-x.svg) 张成肘部平面。如何得到 *v*？

- `m_Input_IK_ZSPType = 0`：用参考关节角的前三轴做正解，取所得旋转矩阵的第一列。两臂各自使用自己的参考方向。
- `m_Input_IK_ZSPType = 1`：用 `m_Input_IK_ZSPPara[:3]` 指定参考方向。它表达在该臂的基座系中，是方向，不是肘部目标位置。若从 *B* 系给方向，只乘 ![R_iᵀ](./skye_dual_arm_ik_math/inline-rotation-transpose.svg)，不减平移。

当 *v* 与 *u* 几乎平行时，投影接近零，方向对噪声很敏感。此时应换一个稳定的参考方向，或沿用上一帧有效平面重新投影。改变参考方向会改变肘部位置，未必改变 TCP 目标。

`q_ref` 有两个用途：默认模式下用它定肘平面；得到多个离散候选后，再用它判断哪一组关节角更接近当前姿态。

### 7.4 分解肩部旋转，求 J1 至 J3

有了肩腕方向、肘平面和 J4 分支，源码在平面内补偿两段 18 mm 偏置，调用 `FX_SolveTrange2D` 求两条轴线的交点。把交点记为 *P*。以其中一个分支为例：

![用交点和肘平面构造肩部的三根单位轴](./skye_dual_arm_ik_math/basis.svg)

把三根轴按列放进矩阵 ![M_123 = [x_123 y_123 z_123]](./skye_dual_arm_ik_math/inline-shoulder-basis.svg)，就得到了前三个关节应实现的朝向。类似地，用 *W* − *P* 的方向构造前臂基准矩阵 ![M_567](./skye_dual_arm_ik_math/inline-m-567.svg)。这里的交点是轴线构造得到的几何点，不能忽略偏置后直接把理想三角形的顶点当作它。

对 ![M_123 = (m_ij)](./skye_dual_arm_ik_math/inline-shoulder-elements.svg) 作 ZYZ 分解，下标从 1 开始。普通位形的一组解为

![肩部 ZYZ 分解的三个角](./skye_dual_arm_ik_math/zyz.svg)

**肩部的两组解**。按这套关节正方向，第一组的 J2 取 −β。换到另一组时，J2 反号，J1、J3 各加 180°：

![肩部两支解：第一支为 α、−β、γ，第二支为 α 加 180°、β、γ 加 180°](./skye_dual_arm_ik_math/shoulder-branches.svg)

例如 α = 20°、β = 40°、γ = 30° 时，第一组是 (20°, −40°, 30°)，第二组按 360° 周期折回后是 (−160°, 40°, −150°)。两组给出相同的肩部朝向，选解还要看限位和参考姿态。

- **β = 0°**：只能分辨和 α + γ。源码在相应退化分支保留参考 J1，再用总角度补出 J3。
- **β = 180°**：只能分辨差 α − γ。这是一般 ZYZ 的另一处奇异，不代表本机 J2 可以转到 180°。

两种情况的几何原因见[万向节锁与角度正负号](./gimbal_lock_zh.md)。

### 7.5 分解腕部旋转，求 J5 至 J7

上臂和前臂已经贡献了一部分旋转，腕部只需补上剩下的部分。设 ![R_F](./skye_dual_arm_ik_math/inline-r-f.svg) 是法兰在臂基座系下的旋转，先求

![前臂到法兰的剩余旋转](./skye_dual_arm_ik_math/relative.svg)

对 ![D = (d_ij)](./skye_dual_arm_ik_math/inline-wrist-elements.svg) 做 ZYX 分解。注意这里分解的不是原始 TCP 旋转矩阵：

![CCS 腕部 ZYX 分解的三个角](./skye_dual_arm_ik_math/zyx.svg)

CCS 的关节结果为 ![(q₅, q₆, q₇) = (α, −β, γ)](./skye_dual_arm_ik_math/inline-wrist-angles.svg)。J6 的负号来自这套关节定义。`atan2` 同时使用两个分量来确定象限，不需要先猜偏航或滚转的正负。

这个 ZYX 分解在 *β* = ±90° 处奇异。演示模型的 J6 限位是 ±60°，并不意味着手臂就没有其他奇异位形。还要区分三件事：欧拉角分解不唯一、机械臂雅可比掉秩，以及选择肘平面时投影退化。

**本版 CCS 的实现细节：** 普通分支调用 `FX_Matrix2ZYX` 后，没有用其布尔返回值判断成功与否，并把对应腕部退化标志置为假。不要把旁边 SRS 腕的处理照搬过来，假定 CCS 会自动尝试另一组腕角，或只凭 `m_Output_IsDeg` 全零就判定可用。仍须检查限位和 FK。

### 7.6 比较候选并检查限位

对候选关节角，`FX_MinDif_Circle` 按最短圆周角差比较，选解时用到的距离可概括为

![七个关节的最短圆周角差绝对值之和](./skye_dual_arm_ik_math/score.svg)

源码按肩、肘、腕组合比较候选，再检查关节限位和 J6/J7 耦合边界。不要假定最近的一组超限后，库一定会自动改用下一组合格解。圆周距离近也不代表有限行程关节可以跨过机械止挡，所以算例另外检查了实际关节数值的跳变。

`m_Output_RetJoint` 是选中解。`m_OutPut_Result_Num` 和 `m_OutPut_AllJoint` 用于查看当前冗余方向下的候选；Python 中后者是 64 个数，可按 `np.asarray(out.m_OutPut_AllJoint).reshape(8, 8)[:out.m_OutPut_Result_Num, :7]` 取出各行的前七个角。候选不一定合法，也不是七轴臂连续解集的全部。

## 8. M6 单臂逆解算例

本节沿用第 7 节的求解顺序，给出一组独立的 M6 数值和可运行的脚本。输入为单臂安装系下的夹爪 TCP 位姿和参考关节角，输出为 J1 至 J7。算例改编自仓库原讲义。 [GentoSkye M6：从夹爪 TCP 求七个关节角](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/main/GentoSkye_M6_TCP%E9%80%86%E8%BF%90%E5%8A%A8%E5%AD%A6%E8%AE%B2%E8%A7%A3.md)

M6 用几何闭式解，函数是 `FX_InvKine_Pilot`。肩用 ZYZ 拆开，腕用 ZYX 拆开。下面的长度与本地默认配置 [GentoSkye V3.0 M6SC-696](../控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini) 一致，也与附录 A 的演示 DH 相同。100 mm 是示例工具，不是夹爪标定值。单臂侧视图从基座 `−Y` 侧朝原点看，`+X` 向右、`+Z` 向上、`+Y` 指入纸面。

![五步：读 TCP、退到腕心、求 J4、解肩和腕、留下靠近参考角的一组](./skye_dual_arm_ik_math/m6/gento-m6-ik-framework.svg)

| 步        | 这一步决定什么         | 本例得到                                      |
| -------- | --------------- | ----------------------------------------- |
| 1. 读 TCP | 抓取中心在哪，夹爪朝哪     | 位置 `(595, 0, 174.5)` mm，工具 `+Z` 指向基座 `+X` |
| 2. 退到腕心  | 肩肘三角形要用的点       | 腕心 `(400, 0, 174.5)` mm                   |
| 3. 求 J4  | 肘弯多少            | `−103.73°`                                |
| 4. 解肩和腕  | 肘在哪个平面，腕再补多少朝向  | 肩 `[0, −35.09, 0]`，腕 `[0, 48.82, 0]`      |
| 5. 留下一组  | 同一 TCP 有多组角时留哪组 | `[0, −35.09, 0, −103.73, 0, 48.82, 0]°`   |

参考关节是 `[0, −30, 0, −100, 0, 45, 0]°`。前三个角用来放肘平面；最后选解时会比较全部七个角。

这组角只用于启动本例。目标 TCP 连续移动时，参考角如何更新，见[第 8.8 节的三帧算例](#88-连续跟踪-tcp-时如何更新参考角)。

### 8.1 零位与几何尺寸

GentoSkye M6 零位是 CCS 排布：手臂竖直，法兰 `Z` 朝上，肘部有 18 mm 偏置。下图按 SDK 在关节角全为 0 时的正运动学画出。

![零位侧视：基座、肩、肘、腕、法兰、TCP，以及 174.5、287、314、95、100 mm](./skye_dual_arm_ik_math/m6/gento-m6-zero-frames.svg)

| 图上的点 | 零位位置 (mm)        | 这一步逆解用它做什么              |
| ---- | ---------------- | ----------------------- |
| 基座   | `(0, 0, 0)`      | TCP 矩阵就写在这个系里           |
| 肩 J1 | `(0, 0, 174.5)`  | J2、J3 的原点也在这里，轴向不同      |
| 肘 J4 | `(18, 0, 461.5)` | 18 mm 是肘偏置              |
| 腕 J5 | `(0, 0, 775.5)`  | J6、J7 的原点也在这里           |
| 法兰   | `(0, 0, 870.5)`  | 夹爪的安装面                  |
| TCP  | `(0, 0, 970.5)`  | 示例工具沿法兰 `+Z` 再伸出 100 mm |

零位时，基座、肩 J1、腕 J5、法兰和 TCP 的三轴相同。`+X` 向右，`+Y` 指入纸面，`+Z` 朝上。工具 `+Z` 就是这条朝上的轴。肘 J4 不同，它的 `+Y` 沿手臂向上，`+Z` 朝向读者。

肩到腕的几何上限约为 602.08 mm。容易看成整臂长度的 696 mm，是零位肩到法兰的 `287 + 314 + 95`。

### 8.2 读取 TCP 目标矩阵

先在 Gento Skye 整机上找**橙色圆圈**。它标出左臂的目标 TCP。右图从机器人正上方看，和[单臂侧视示意图](./skye_dual_arm_ik_math/m6/gento-m6-example-pose.svg)的方向一致。画面向右是机身前方，向上是机器人左侧。

![Gento Skye 整机与左臂俯视放大图。橙圈标出示例 TCP，蓝色工具 +Z 指向机身前方，红色 +X 指向机身右侧，绿色 +Y 竖直向下](./skye_dual_arm_ik_math/m6/gento-skye-tcp-pose.png)

**第四列给出 TCP 的位置。** 从左臂安装点 `O` 沿安装系 `+Z` 走 `174.5 mm` 到肩点 `S`，再沿 `+X` 走 `400 mm` 到腕心 `W`，继续走 `95 mm` 到法兰 `F`，最后沿工具轴走示例长度 `100 mm` 到 TCP。三段相加得到 `400 + 95 + 100 = 595 mm`。所以 TCP 在左臂安装系中的坐标为 **`(595, 0, 174.5) mm`**。

**前三列给出工具的朝向。** 对照俯视图，第一列 `(0, 0, −1)` 对应红色工具 `+X`，指向机器人右侧。第二列 `(0, 1, 0)` 对应绿色工具 `+Y`，竖直向下，图中用 ⊗ 表示。第三列 `(1, 0, 0)` 对应蓝色工具 `+Z`，沿左臂安装系 `+X` 指向机身前方。

![目标矩阵：第三列 (1, 0, 0) 表示工具 +Z 指向基座 +X](./skye_dual_arm_ik_math/m6/gento-m6-matrix.svg)

```python
target = np.array([
    [ 0, 0, 1, 595.0],
    [ 0, 1, 0,   0.0],
    [-1, 0, 0, 174.5],
    [ 0, 0, 0,   1.0],
])
params = FX_InvKineSolverParams()
params.m_Input_IK_TargetTCP[:] = target.ravel(order="C").tolist()
params.m_Input_IK_RefJoint[:] = [0, -30, 0, -100, 0, 45, 0]
params.m_Input_IK_ZSPType = 0
result = robot.inverse_kinematics(0, params)
```

`arm_idx` 为 `0` 是左臂，`1` 是右臂。目标如果写在躯干系，先换到这条臂自己的基座，再送进求解器。换完以后不要再手减 174.5 mm。目标换系见第 2.2 节。

### 8.3 计算腕心并检查可达范围

**工具 `+Z` 是夹爪自身的 Z 轴正方向。** 它随夹爪一起转动。第 8.2 节目标矩阵的第三列 `target[:3, 2]` 给出这根轴在单臂基座系中的单位方向向量。这里的 `+` 表示取轴的正向，即使它指向基座的 `−Z`，仍叫工具 `+Z`。

本例从腕心 `W` 到法兰 `F` 的 `95 mm` 和从法兰到 TCP 的 `100 mm` 都沿工具 `+Z`。从 TCP 找回腕心，就要沿蓝色箭头的反方向退回 `195 mm`。用第 8.2 节的目标矩阵可以直接验算。

```python
tool_z = target[:3, 2]          # 第三列的前三项，工具 +Z 的方向
tcp = target[:3, 3]             # 第四列的前三项，TCP 位置（mm）
wrist = tcp - (95.0 + 100.0) * tool_z
```

![同一 TCP 位置：工具 +Z 向右时肩腕距 400 mm；改成向下后腕心抬高，肩腕距 626 mm](./skye_dual_arm_ik_math/m6/gento-m6-reach.svg)

两图的 TCP 都在 `(595, 0, 174.5) mm`。左图的蓝色箭头向右，回退时从 X 坐标减去 `195`。右图的蓝色箭头向下，回退时沿基座 `+Z` 走，所以 Z 坐标变成 `174.5 − 195 × (−1) = 369.5 mm`。这里的“向下”指图中向下，对应第 8.2 节整机俯视图中机器人的右侧。

| 工具 +Z           | 腕心 (mm)           | 肩腕距 (mm) | SDK 结果             |
| --------------- | ----------------- | ------ | ------------------ |
| `(1, 0, 0)` 向右  | `(400, 0, 174.5)` | 400    | 成功，`J4 ≈ −103.73°` |
| `(0, 0, −1)` 向下 | `(595, 0, 369.5)` | 626.14 | `−1010`，超出工作空间     |

第二种姿态的肩腕距为 `√(595² + 195²) ≈ 626.14 mm`，超过第 8.1 节的几何上限 `602.08 mm`，所以 SDK 在计算 J4 之前就返回 `−1010`。本地用同一份 INI 复算，得到相同结果。

**简化公式的适用条件。** 只有两段偏移都沿工具 `+Z`，才能把长度相加后乘同一个方向向量。如果工具有侧向偏移，或工具轴与法兰轴不平行，应按 [SDK 的完整计算](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L1395)处理。先将目标 TCP 位姿右乘工具逆变换得到法兰位姿，再右乘法兰逆变换得到腕心位姿。

### 8.4 用肩腕距求 J4

![肩、肘、腕三角形：底边 400 mm，两腰是含 18 mm 偏置的有效臂长](./skye_dual_arm_ik_math/m6/gento-m6-j4.svg)

```text
L1 = sqrt(287² + 18²) ≈ 287.56
L2 = sqrt(314² + 18²) ≈ 314.52
θ = acos((L1² + L2² − 400²) / (2·L1·L2)) ≈ 83.138°
Angt = 180° − atan2(18, 287) − atan2(18, 314) ≈ 173.130°
两个 J4：Angt − θ ≈ 89.993°；Angt + θ − 360° ≈ −103.732°
```

演示模型的 J4 限位是 `[-145°, 60°]`，所以 `89.99°` 超上限。几何求解这一步还不按限位筛选：本例把 `−103.73°` 放入 A 分支、`89.99°` 放入 B 分支，分别计算肩和腕。最后才比较两组与参考角的距离，选定后再检查限位。

### 8.5 确定肘平面并求肩角和腕角

TCP 的位置和朝向是 6 个数，手臂有 7 个关节。剩下的一个自由度是肘绕肩腕连线转动。

![固定 TCP：侧视里肘的高度改变；沿肩腕轴看，肘点在圆上](./skye_dual_arm_ik_math/m6/gento-m6-elbow.svg)

本例实际选中 A 分支，`J4 = −103.732°`。J4 决定弯多少；J1 到 J3 决定这条弯好的臂往哪边摆；J5 到 J7 再把法兰转到目标朝向。侧视图里，肩让上臂从竖直向右转 `35.091°`，肘再让前臂向右转 `103.732°`，腕把多出来的 `48.823°` 转回来。

![肩部按 Z、Y、Z 拆成 J1～J3；腕部按 Z、Y、X 拆成 J5～J7](./skye_dual_arm_ik_math/m6/gento-m6-decoder.svg)

#### 从整机看肩腕方向 u

下图用 Gento Skye 整机 URDF 渲染，左臂采用本例的 A 分支。沿**橙色折线**从肩 `S` 经过肘 `E` 到达腕心 `W`。**蓝色箭头**直接从肩指向腕心，表示肩腕方向 `u`。腕心到 TCP 的**黑色虚线**长 `195 mm`，包括腕心到法兰的 `95 mm` 和示例工具的 `100 mm`。

![Gento Skye 整机斜视图，左臂的蓝色肩腕线与橙色上臂、前臂组成三角形](./skye_dual_arm_ik_math/m6/gento-skye-overview.png)

图中 `O` 是左臂安装原点，`S` 是第 7 节记作 `A` 的肩点。两点相距 `174.5 mm`。计算肩腕方向时从肩点出发，用第 8.3 节求出的腕心坐标减去肩点坐标，再除以肩腕距。以下坐标都用左臂安装系表示。

```text
S = (  0, 0, 174.5) mm
W = (400, 0, 174.5) mm
W − S = (400, 0, 0) mm
u = (W − S) / ‖W − S‖ = (1, 0, 0)
```

#### 从俯视图看参考方向 r 的投影

机身保持直立、腰部无旋转时，左臂的 `+X` 指向机身前方，`+Z` 指向机器人左侧。在下面的俯视图中，这两个方向分别朝画面右方和上方。

![整机俯视图，黑色参考方向 r 斜向右下，绿色垂直分量 r⊥ 向下，A 分支肘点 E 位于蓝色肩腕线上方](./skye_dual_arm_ik_math/m6/gento-skye-projection.png)

`ZSPType = 0` 时，SDK 用参考 J1～J3 做正解，取第 3 关节坐标系的 X 轴作为图中的黑色箭头 `r`（第 7.3 节的 `v`）。本例参考肩角为 `[0, −30, 0]°`。从腕心沿蓝线看向肩，沿线的分量会缩成一个点，只有绿色分量 `r⊥` 能说明肘平面绕蓝线转到了哪里。

```text
r  = (cos 30°, 0, −sin 30°) ≈ (0.8660, 0, −0.5)
r∥ = (r · u) u              ≈ (0.8660, 0, 0)
r⊥ = r − r∥                  = (0, 0, −0.5)
e_x = r⊥ / ‖r⊥‖              = (0, 0, −1)
```

`u` 和 `e_x` 张成左臂安装系的 XZ 平面。绿色箭头朝下，本例 A 分支沿反方向 `−e_x = (0, 0, 1)` 放置肘点。因此图中肘点在蓝线上方，对应整机的**左侧**。

[打开整机交互图](./skye_dual_arm_ik_math/m6/gento-skye-shoulder-wrist.html)，切换到「俯视」，勾选「显示 r 的投影」。把「腕心向左偏移」从 `0` 拖到 `300 mm`，肩腕距会从 `400` 增至 `500 mm`，蓝色方向 `u` 变为 `(0.8, 0, 0.6)`。黑色参考方向保持不变，绿色箭头始终与蓝线垂直。

#### 在肘平面内求轴线交点和肩角

**为什么图里有两个“肘点”？** 先看灰色虚线，再看蓝色实线。灰线连接实际关节，蓝线表示两段连杆的轴向。图中蓝色顶点标的是字母 `Q`，左臂安装原点才记作 `O`。

![从肩向右走 x、再往上走 h 到达连杆轴线交点 Q；Q 不等于实际 J4 原点](./skye_dual_arm_ik_math/m6/gento-m6-step4-axis-intersection.svg)

| 图中的点 | 怎样找到它 | 逆解时用在哪里 |
| --- | --- | --- |
| 灰色空心点 `E` | J4 的实际关节原点，整机图中标作「肘 E」 | 第 8.4 节用三角形 `S–E–W` 的边长求肘角 J4 |
| 蓝色实心点 `Q` | 将上臂轴线和前臂轴线延长，取两线的交点 | 本例用 `S → Q` 确定上臂朝向，用 `Q → W` 确定前臂朝向 |

**18 mm 量的是哪一段？** 从 `E` 分别向两条蓝色实线作垂线，两条垂线段各长 `18 mm`。从 `E` 直接连到 `Q` 走的是斜线。这段距离随肘角变化，本例约为 **29.15 mm**。

注意图中的记号。第 7.4 节把轴线交点记作 `P`，本图把它记作 `Q`，另用 `P` 标出它在肩腕线上的垂足。图中向上的方向 `−v` 对应上文的 `−e_x`。

用左臂安装系坐标可以验算。先由第 8.4 节的两条边长和肩腕距求出 `E`，再用图中的 `x` 和 `h` 求出 `Q`。

```text
x_E = (L1² − L2² + 400²) / (2 × 400) ≈ 179.716 mm
h_E = √(L1² − x_E²)                   ≈ 224.488 mm
E = (x_E, 0, 174.5 + h_E)             ≈ (179.716, 0, 398.988) mm
Q = (x,   0, 174.5 + h)               ≈ (178.169, 0, 428.097) mm
‖Q − E‖ ≈ √((−1.547)² + 29.109²)      ≈ 29.15 mm
```

**用错点会差多少？** 从安装系 `+Z` 向右量，灰线 `E → W` 的方向角为 `135.542°`，蓝线 `Q → W` 的方向角为 `138.823°`。两者相差 `atan2(18, 314) ≈ 3.281°`。如果用灰线求腕角，J6 就会少补约 `3.28°`。

同理，求肩角时取蓝线 `S → Q` 的单位方向作为肩部旋转矩阵 `M` 的第三列。

```text
z123 = (Q − S) / ‖Q − S‖ ≈ (0.574871, 0, 0.818244)
[J1, J2, J3] ≈ [0, −35.091, 0]°
```

![肩部三根局部轴按 X、Y、Z 排成矩阵的三列](./skye_dual_arm_ik_math/m6/gento-m6-step4-shoulder-columns.svg)

#### 腕部求解：从前臂朝向算出 J5、J6、J7

**五步求解，一次回代**

1. **构造前臂朝向 `N`。** 从轴线交点 `Q` 指向腕心 `W` 得到前臂的 `+Z`，结合肘平面方向补齐另外两根轴。本例 `N ≈ Ry(138.823°)`。
2. **提取目标法兰朝向 `F`。** 从目标 TCP 位姿中消去工具变换，取左上角的 3×3 旋转矩阵。本例 `F = Ry(90°)`。
3. **求腕部相对旋转 `D`。** 把目标法兰朝向换到前臂坐标系，得到 `D = Nᵀ @ F ≈ Ry(−48.823°)`。本例两次旋转同轴，才可以用角度相减验算。
4. **按 ZYX 分解 `D`。** 从第一列求 `β、α`，从第三行后两项求 `γ`。本例 `[α, β, γ] ≈ [0°, −48.823°, 0°]`。
5. **换成 CCS 关节角。** J6 的正方向与数学角 `β` 相反，所以 `[J5, J6, J7] = [α, −β, γ] ≈ [0°, +48.823°, 0°]`。

**回代验证。** 将 J1～J7 一起代入正运动学，检查 TCP 的位置和朝向是否都与第 8.2 节的目标矩阵一致。

**腕心已经到位，为什么夹爪还没到位？** 先固定刚求出的 J1～J4，把 J5～J7 暂时设为零。左图中腕心已经在 `W = (400, 0, 174.5) mm`，但夹爪沿着前臂指向右下方。右图中只转动 J6，腕心保持原位，法兰和夹爪一起绕腕心转动，TCP 才到达目标。

![Gento Skye 左臂俯视对比。J6 从 0° 增至 48.823°，橙色法兰轴从前臂方向转到蓝色目标方向，TCP 沿虚线圆弧移动](./skye_dual_arm_ik_math/m6/gento-skye-wrist-j6.png)

[打开腕部交互图](./skye_dual_arm_ik_math/m6/gento-skye-wrist-j6.html)，将 J6 从 `0°` 拖到 `+48.823°`。可以在「左臂俯视」下看角度，再切到「整机斜视」看夹爪。两幅图都用左臂安装系的 `+Z` 作为量角起点。俯视图里它指向画面上方，即机器人的左侧。

**第一步，求腕部转动前的朝向 N。** 用上面得到的轴线交点 `Q` 和腕心 `W`。前臂轴线从 `Q` 指向 `W`。由于肘部有 18 mm 偏置，直接用实际肘点 `E` 连到 `W` 会算出不同的方向。

```text
W − Q ≈ (400 − 178.169, 0, 174.5 − 428.097)
      ≈ (221.831, 0, −253.597) mm

z_N = unit(W − Q)      ≈ ( 0.658394, 0, −0.752674)
y_N = unit(z_N × e_x)  = ( 0,        1,  0)           # e_x = (0, 0, −1)
x_N = unit(y_N × z_N)  ≈ (−0.752674, 0, −0.658394)
```

这里 `unit` 只保留方向。先用叉乘得到垂直于肘平面的 `y_N`，再补出右手系的 `x_N`。[SDK 构造前臂坐标系](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2128)时，将三根轴按列排入 `A_M567`，下文记作 `N`。数值用完整精度计算，显示时取近似值。

```text
N = [x_N | y_N | z_N] ≈ [−0.752674   0    0.658394 ]
                        [ 0          1    0        ]
                        [−0.658394   0   −0.752674 ]
```

从第三列就能读出图中的角度。前臂 `+Z` 在安装系中朝 `+X`、`−Z`，已经越过水平线。以安装系 `+Z` 为零，向 `+X` 转为正，得到

```text
θ_N = atan2(z_N 的 X 分量, z_N 的 Z 分量)
    ≈ atan2(0.658394, −0.752674) ≈ 138.823°
```

本例 J1、J3 都为零，J2 和 J4 绕平行轴旋转。也可用 `−J2 − J4 ≈ 35.091° + 103.732° = 138.823°` 验算。

**第二步，取目标法兰朝向 F。** 第 8.3 节已从目标 TCP 位姿中去掉工具变换。取所得法兰位姿左上角的 3×3 旋转矩阵，记为 `F`。本例示例工具只沿法兰轴平移 100 mm，所以 `F` 与第 8.2 节的 TCP 旋转矩阵相同。如果工具还带有安装旋转，这一步要先消去该旋转。

```text
     x_F y_F z_F
F = [ 0   0   1 ]
    [ 0   1   0 ]
    [−1   0   0 ]
```

**为什么是 `Ry(90°)`？** 想象先让法兰三轴与左臂安装系重合，再按右手定则绕安装系 `+Y` 转 90°。红色 `+X` 转到安装系 `−Z`（机身右侧），绿色 `+Y` 保持向下，蓝色 `+Z` 转到安装系 `+X`（机身前方）。把这三个方向按 `X、Y、Z` 的顺序写成三列，正好得到上面的 `F`。

**蓝色箭头已经朝前，夹爪还可以怎么转？** 对比下图中 Gento Skye 左手的两种姿态。橙圈标出的 TCP 都在左臂安装系的 `(595, 0, 174.5) mm`，蓝色箭头也都朝前。再从机器人正前方看两根橙色夹指，圆点符号 ⊙ 表示蓝色 `+Z` 指向你。

![Gento Skye 整机与左夹爪正视图。A 的两指上下开合，B 的两指左右开合。两组矩阵的蓝色第三列相同，红色第一列和绿色第二列不同。](./skye_dual_arm_ik_math/m6/gento-skye-flange-roll.png)

- **A 是本例目标。** 两指沿绿色法兰 Y 轴上下开合。
- **B 的两指左右开合。** 从 A 开始，让夹爪绕法兰自身的蓝色 `+Z` 再转 90°，就得到 B。绕局部轴旋转要在右边乘，所以 `F′ = F @ Rz(90°)`。新第一列是原来的 `y_F`，新第二列是 `−x_F`，第三列仍是 `z_F`。本例 TCP 正好落在这根转轴上，位置也保持不变。

只指定 `z_F`，就还剩下绕它旋转的一个自由度。再指定与它垂直的 `x_F`，右手定则就唯一确定了 `y_F = z_F × x_F`。因此下一步要把 **A 的完整矩阵 `F`** 换到前臂坐标系。只看第三列，A 和 B 就无法区分。

**第三步，把目标法兰的三根轴换到前臂坐标系。** 保持图 A 的机器人姿态不动，换一组坐标轴来描述左手的朝向。用左臂安装系的三根轴来量，得到 `F`。用前臂的三根轴来量，得到 `D`。这个 `D` 也就是腕部需要在前臂朝向 `N` 的基础上补出的旋转。

先看蓝色的法兰 `+Z`。它正对机身前方，在安装系里是 `(1, 0, 0)`，即 `F` 的第三列。它相对前臂偏向哪一侧？看下图中间的左腕俯视图。

![Gento Skye 整机、左腕俯视图和矩阵 D。蓝色法兰 +Z 在前臂 X 轴上的投影为 −0.752674，在 Y 轴上为 0，在 Z 轴上为 0.658394。](./skye_dual_arm_ik_math/m6/gento-skye-forearm-projection.png)

**从蓝色箭头的尖端沿虚线看投影。** 为了比较方向，图中把单位向量的起点都移到腕心 `W`。红色的前臂 `+X` 指向左下方，投影却落在右上方，所以 X 分量为负。前臂 `+Y` 指入纸面，与蓝色箭头垂直，所以 Y 分量为零。橙色的前臂 `+Z` 指向右下方，投影落在正半轴上，所以 Z 分量为正。

每个分量都能用点积算出。因为 `z_F = (1, 0, 0)`，与它点乘就相当于取出各向量的第一个数。

```text
x_N · z_F ≈ (−0.752674, 0, −0.658394) · (1, 0, 0) = −0.752674
y_N · z_F = ( 0,        1,  0       ) · (1, 0, 0) =  0
z_N · z_F ≈ ( 0.658394, 0, −0.752674) · (1, 0, 0) =  0.658394
```

**为什么左乘 `Nᵀ`？** `N` 的三列是前臂的三根单位轴。转置后，它们变成三行，依次与 `F` 的每一列做点积。读 `D` 时，先按列选法兰轴，再按行读它在前臂三轴上的分量。上面算出的三个数从上到下填入第三列。

```text
D = Nᵀ @ F

    [ x_N·x_F   x_N·y_F   x_N·z_F ]     [ 0.658394   0   −0.752674 ]
  = [ y_N·x_F   y_N·y_F   y_N·z_F ]  ≈  [ 0          1    0        ]
    [ z_N·x_F   z_N·y_F   z_N·z_F ]     [ 0.752674   0    0.658394 ]
```

[打开三轴投影交互图](./skye_dual_arm_ik_math/m6/gento-skye-forearm-projection.html)，选中「法兰 +Z」，从「安装系 F」切换到「前臂系 D」。画面始终让所选坐标系的 `+X` 向右、`+Z` 向上。换到前臂系后，前臂 `+Z` 在画面中朝上，蓝色箭头指向左上方。法兰 `+Z` 与前臂 `+Z` 的夹角始终是 `48.823°`。再选「法兰 +X」和「法兰 +Y」，可以核对前两列。

**怎样验算？** 用 `D` 的第三列把前臂三轴重新组合，就应当得到原来的蓝色箭头。

```text
−0.752674 × x_N + 0 × y_N + 0.658394 × z_N ≈ (1, 0, 0) = z_F
```

对三列一起做，便是 `N @ D = F`。由于前臂三轴互相垂直且长度为 1，`Nᵀ @ N = I`，等式两边左乘 `Nᵀ` 就得到 `D = Nᵀ @ F`。SDK 先将 [`A_M567` 转置为 `A_M567_inv`](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2237)，再[乘以目标法兰朝向 `flange`](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2240)，结果 `A_M567_tran` 就是这里的 `D`。

**为什么是负的 48.823°？** 看俯视图中的紫色圆弧。从前臂 `+Z` 转到蓝色箭头，要朝前臂 `−X` 一侧转，所以绕前臂 `+Y` 的数学转角为负。本例 `N` 和 `F` 恰好都绕同一根 Y 轴旋转，可以用[角度示意图](./skye_dual_arm_ik_math/m6/gento-m6-step4-wrist-correction.svg)核对。一般三维姿态要算 `Nᵀ @ F`，不能把两组三个欧拉角逐项相减。

```text
D = Ry(−138.823°) @ Ry(90°) = Ry(−48.823°)
```

**第四步，从 D 读出 ZYX 三个角。** 采用与 [FX_Matrix2ZYX](../SDK/00040701/C_SDK/FXUtility/FXMath/FXMatrix.cpp#L2559) 一致的零起始下标。`@` 表示矩阵乘法，`atan2` 的结果统一换算成度。把 `D = Rz(α) @ Ry(β) @ Rx(γ)` 展开，只需看下面五个元素。

```text
D[0,0] = cos α · cos β       D[2,1] = cos β · sin γ
D[1,0] = sin α · cos β       D[2,2] = cos β · cos γ
D[2,0] = −sin β
```

最右边的 `Rx(γ)` 保持 X 轴不变，所以第一列只含 `α、β`。先用第一列求出 `β` 和 `α`，再从第三行后两个元素求 `γ`。普通分支取 `cos β > 0`，因此源码中 `atan2` 两个参数同除以 `cos β` 的步骤可以约去。

![腕部矩阵取值图，第一列决定 α 和 β，第三行后两项决定 γ，写成 J6 时将 β 取反](./skye_dual_arm_ik_math/m6/gento-skye-wrist-zyx.svg)

```text
h = hypot(D[0,0], D[1,0]) = √(D[0,0]² + D[1,0]²) ≈ 0.658394
β = atan2(−D[2,0], h)      ≈ atan2(−0.752674, 0.658394) ≈ −48.823°
α = atan2( D[1,0], D[0,0]) = atan2( 0,        0.658394) =   0°
γ = atan2( D[2,1], D[2,2]) = atan2( 0,        0.658394) =   0°
```

**第五步，按 CCS 关节正方向把数学角换成关节角。** 这里的 CCS 指 Gento Skye M6 在 SDK 中使用的 `Pilot_CCS` 运动学模型。第四步算出了腕部要转的三个角 `α、β、γ`。要把它们写成 `J5、J6、J7`，还得看每个关节规定哪边转动算正。

**怎样判断正方向？** 用右手握住想象中的转轴，大拇指指向表中指定的轴向，四指弯曲的方向就是正转方向。把大拇指掉头，正转方向也随之反过来。下面各行都使用前面关节转动后的局部坐标轴。

| 关节 | 使用的坐标系 | 数学角的正轴 | CCS 关节的正轴 | 换算关系 |
|---|---|---|---|---|
| J5 | 前臂系 | `+Z` | `+Z` | `J5 = α` |
| J6 | 转过 J5 后的局部系 | `+Y` | `−Y` | `J6 = −β` |
| J7 | 依次转过 J5、J6 后的局部系 | `+X` | `+X` | `J7 = γ` |

**为什么只有 J6 取反？** 回看[第三步的左腕俯视图](./skye_dual_arm_ik_math/m6/gento-skye-forearm-projection.png)。本例 `J5 = 0°`，局部 `+Y` 指入纸面（⊗），绕它正转是顺时针。沿紫色圆弧从橙色的前臂 `+Z` 转到蓝色的法兰 `+Z`，实际走的是逆时针，所以 `β ≈ −48.823°`。J6 的正轴 `−Y` 指出纸面（⊙），逆时针正好是它的正方向，所以同一个动作记为 `J6 = −β ≈ +48.823°`。

[SDK 第 2331～2335 行](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2331)把分解得到的三个角依次存入 `solve567`，只在读取第二个角时加负号。

```cpp
FX_DOUBLE j5_a = solve567[0];
FX_DOUBLE j6_a = -solve567[1];
FX_DOUBLE j7_a = solve567[2];
```

把关节角代回第四步的旋转公式时，`Ry` 仍按 `+Y` 定义，所以要用 `Ry(−J6)`。

```text
[J5, J6, J7] = [α, −β, γ] ≈ [0, +48.823, 0]°
N @ Rz(J5) @ Ry(−J6) @ Rx(J7) ≈ Ry(138.823° − 48.823°) = F
```

**回代检查位置和朝向。** 保持腕心不动，示例 TCP 随法兰 `+Z` 在半径 195 mm 的圆弧上移动。J6 为零时，`W + 195 × z_N ≈ (528.387, 0, 27.729) mm`。转到目标时，`W + 195 × (1, 0, 0) = (595, 0, 174.5) mm`，与目标矩阵第四列一致。

将七个关节角代入本地 SDK 的 `forward_kinematics`，得到下面的 TCP 位姿（数值经舍入）。前三列与第 8.2 节的工具三轴一致，第四列也与上面的手算结果一致。

```text
J1～J7 ≈ [0, −35.091, 0, −103.732, 0, +48.823, 0]°

T_TCP ≈ [ 0  0  1  595.0 ]
        [ 0  1  0    0.0 ]
        [−1  0  0  174.5 ]
        [ 0  0  0    1.0 ]
```

当 `β` 接近 `±90°` 时，`h` 接近零，无法稳定地分开 `α` 和 `γ`。本版 SDK 的处理和需要检查的标志见第 7.5 节。

#### 换一个肘平面，为什么三个腕角都变了？

保持目标 TCP 不变，设 `ZSPType = 1`，把肘平面参考方向改为 `(0, sin 10°, −cos 10°)`。腕心和肩腕距不变，J4 仍是 `−103.732°`。前臂绕肩腕轴转了 10°，因此即使 `F` 不变，`Nᵀ @ F` 也会变化。按上面相同的步骤计算。

```text
D ≈ [ 0.648391   0.114329  −0.752674 ]
    [−0.173648   0.984808   0        ]
    [ 0.741239   0.130700   0.658394 ]

J5 =  atan2(−0.173648, 0.648391) ≈ −14.993°
J6 = −atan2(−0.741239, 0.671241) ≈  47.837°
J7 =  atan2( 0.130700, 0.658394) ≈  11.228°
```

把这组腕角和同一肘平面下的肩角放在一起，就得到第二组姿态。

```text
J1 ≈ −13.883°    J5 ≈ −14.993°
J2 ≈ −36.311°    J6 ≈  47.837°
J3 ≈  17.052°    J7 ≈  11.228°
```

### 8.6 选择候选解

另一侧肘弯也解出来。最后把七个角与参考角的圆周差加起来，留和小的一侧。本例候选数是 4。候选数不是合法解数。几何解返回之后，才检查关节限位和 J6/J7 联合限制。

![A 侧 J4 为 −103.73°，离参考 −100° 更近](./skye_dual_arm_ik_math/m6/gento-m6-select.svg)

### 8.7 运行单臂算例

沿用[第 4.2 节的环境设置](#42-准备环境与运行脚本)。将下方代码保存为 `skye_m6_ik_demo.py`，在仓库根目录运行 `python3 -B skye_m6_ik_demo.py`。脚本读取默认 INI 并离线初始化左臂。

```python
import configparser
from pathlib import Path
import numpy as np
from PYTHON_SDK.GentoRobot import FX_InvKineSolverParams, GentoRobot

root = Path(".")
ini = root / "控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini"
cfg = configparser.ConfigParser(interpolation=None)
with ini.open(encoding="utf-8-sig") as stream:
    cfg.read_file(stream)

def row(section, keys):
    return [cfg.getfloat("R.A0." + section, key) for key in keys]

dh = [row(f"L{i}.DH", ["Alpha", "A", "D", "Theta"]) for i in range(7)]
dh.append(row("FLANGE", ["Alpha", "A", "D", "Theta"]))
pnva = [row(f"L{i}.BASIC", ["LimitPos", "LimitNeg", "VelMax", "AccMax"]) for i in range(7)]
pnva.append([0, 0, 0, 0])
bound = [row("CTRL", [f"BD67{q}{i}" for i in range(3)]) for q in ("PP", "NP", "NN", "PN")]

robot = GentoRobot()
try:
    if robot.init_single_arm_manual(
        0, cfg.getint("R.A0.BASIC", "Type"), dh, pnva, bound,
        [0] * 3, [0] * 7, [[0] * 3 for _ in range(7)], [[0] * 6 for _ in range(7)],
    ) != 0:
        raise RuntimeError("左臂初始化失败")
    tool = np.eye(4)
    tool[2, 3] = 100.0
    if robot.set_tool(0, tool.tolist()) != 0:
        raise RuntimeError("设置工具失败")
    for name, rotation in {
        "水平向右": [[0, 0, 1], [0, 1, 0], [-1, 0, 0]],
        "竖直向下": [[-1, 0, 0], [0, 1, 0], [0, 0, -1]],
    }.items():
        target = np.eye(4)
        target[:3, :3] = rotation
        target[:3, 3] = [595, 0, 174.5]
        params = FX_InvKineSolverParams()
        params.m_Input_IK_TargetTCP[:] = target.ravel(order="C").tolist()
        params.m_Input_IK_RefJoint[:] = [0, -30, 0, -100, 0, 45, 0]
        params.m_Input_IK_ZSPType = 0
        result = robot.inverse_kinematics(0, params)
        if not isinstance(result, FX_InvKineSolverParams):
            print(name, "IK 失败:", result)
            continue
        print(name, "候选数:", result.m_OutPut_Result_Num,
              "关节角(°):", [round(q, 3) for q in result.m_Output_RetJoint[:]])
finally:
    robot.cleanup()
```

本地复算得到：

```text
水平向右 候选数: 4 关节角(°): [0.0, -35.091, 0.0, -103.732, 0.0, 48.823, 0.0]
竖直向下 IK 失败: -1010
```

### 8.8 连续跟踪 TCP 时如何更新参考角

**沿用上一帧的 J1～J3 作为参考，下一帧的肩关节仍然可以转动。** 每一帧都把新目标位姿写入 `m_Input_IK_TargetTCP`，把参考的七个关节角写入 `m_Input_IK_RefJoint`。前者指定夹爪要到达的位置和朝向，后者帮助 SDK 确定肘平面、选择关节解。求解器会重新计算全部七个关节角。

#### 旧的参考方向怎样配合新的目标

设第 `k` 帧已接受的关节解为 `q[k]`。沿用第 8.3 节的同轴工具和第 8.5 节的 `ZSPType = 0`，下一帧的计算过程如下。所有方向都用同一条臂的安装系表示，`unit(a)` 表示将非零向量除以它的长度。

```text
上一帧关节角 → r[k]     = 由 q[k] 的前三个角做正解，取 J3 坐标系的 X 轴
新目标位姿   → W[k+1]   = TCP 位置[k+1] − 195 mm × 工具 +Z[k+1]
             → u[k+1]   = unit(W[k+1] − S)

r⊥[k+1]  = r[k] − (r[k] · u[k+1]) u[k+1]
e_x[k+1] = unit(r⊥[k+1])
```

SDK 把旧的参考方向投影到垂直于**新肩腕方向**的平面上。即使肩腕方向不变，只要肩腕距改变，肩、肘、腕组成的三角形也会改变。如果 `r[k]` 与 `u[k+1]` 接近平行，投影接近零，此时应按第 7.3 节处理退化，避免直接归一化。

#### 三帧离线验证

固定机身，保持第 8.2 节的工具朝向。第一帧用第 8.7 节的示例参考角，后两帧用上一帧通过校验的七个角。下表显示到小数点后三位，计算时保留 SDK 返回的完整精度。

| 左臂目标与求解结果 | 第 1 帧 | 第 2 帧 | 第 3 帧 |
| --- | ---: | ---: | ---: |
| TCP 位置 (mm) | (595, 0, 174.5) | (600, 0, 174.5) | (600, 5, 174.5) |
| J1 (°) | 0.000 | 0.000 | 2.067 |
| J2 (°) | −35.091 | −35.796 | −35.812 |
| J3 (°) | 0.000 | 0.000 | −1.676 |
| J4 (°) | −103.732 | −102.449 | −102.441 |
| J5 (°) | 0.000 | 0.000 | 1.472 |
| J6 (°) | 48.823 | 48.245 | 48.233 |
| J7 (°) | 0.000 | 0.000 | −0.391 |

- **第 1 → 2 帧**沿安装系 `+X` 前移 5 mm。肩腕方向仍是 `(1, 0, 0)`，肩腕距从 400 增至 405 mm，J2、J4 和 J6 随之改变。
- **第 2 → 3 帧**沿安装系 `+Y` 移动 5 mm，即整机左臂竖直下移 5 mm。输入的参考肩角为 `[0, −35.796, 0]°`，输出为 `[2.067, −35.812, −1.676]°`。三个肩角都变了，工具朝向保持不变。

要复算这三帧，将第 8.7 节中从 `for name, rotation in` 开始到 `finally:` 之前的循环替换为以下代码，保留原来的初始化和清理代码。

```python
    q_ref = [0, -30, 0, -100, 0, 45, 0]
    target = np.eye(4)
    target[:3, :3] = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]
    for xyz in [(595, 0, 174.5), (600, 0, 174.5), (600, 5, 174.5)]:
        target[:3, 3] = xyz
        params = FX_InvKineSolverParams()
        params.m_Input_IK_TargetTCP[:] = target.ravel(order="C").tolist()
        params.m_Input_IK_RefJoint[:] = q_ref
        params.m_Input_IK_ZSPType = 0
        result = robot.inverse_kinematics(0, params)
        if not isinstance(result, FX_InvKineSolverParams):
            raise RuntimeError(f"{xyz} IK 失败，返回 {result}")
        q = list(result.m_Output_RetJoint[:])
        actual = np.asarray(robot.forward_kinematics(0, q), dtype=float)
        if actual.shape != (4, 4) or not np.allclose(actual, target, atol=1e-5, rtol=0):
            raise RuntimeError(f"{xyz} FK 回代未通过")
        print(xyz, np.round(q, 3), np.linalg.norm(actual[:3, 3] - target[:3, 3]))
        q_ref = q
```

本地 SDK 三帧的 FK 回代位置误差均小于 `0.00001 mm`，旋转矩阵也通过了校验。这只验证同一模型内的正逆解一致性。表中 5 mm 是演示采样点之间的距离，没有指定控制周期，不能据此推算实机跟踪精度或速度。

#### 实时跟踪时怎样选参考角

从实机当前姿态开始时，先读取该臂最新有效的七个反馈角。连续规划时可参考 [SDK 的 OnMovL 实现](../SDK/00040701/C_SDK/Kinematics/MotionPlanner/FXAxisPln.cpp#L817)，首点使用传入的参考角，后续点沿用上一点的解。若执行前还要做限速或插值，应区分原始 IK 解和实际接受的关节目标，并持续用反馈检查跟踪误差。

沿用上一帧能帮助保持相邻解连续，但不能保证整段轨迹避开关节限位、奇异位形或碰撞。实机还需检查反馈时效、关节变化量和路径约束。求解失败或校验未通过时，不用该结果更新参考角。暂停后恢复或跟踪误差过大时，先核对实际姿态，再从有效反馈重新同步。

## 附录 A. 演示模型与关节正轴

### A.1 Craig DH 表

DH 是 Denavit–Hartenberg 参数，用来描述一条手臂从安装座到法兰的几何关系：每根关节轴怎么转、连杆有多长、相邻轴之间偏了多少。讲义和 [C++ 双臂示例](../SDK/00040701/C_EXAMPLE/example_kine_DualArm_BasicKinematics.cpp) 里，左右臂填的是同一张表：

```python
DH = [
    [0, 0, 174.5, 0], [90, 0, 0, 0], [-90, 0, 287, 0],
    [90, 18, 0, 180], [90, 18, 314, 180], [90, 0, 0, 90],
    [90, 0, 0, 90], [90, 0, 95, 90],
]
```

[SDK 头文件](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXArmKinematics.h) 写明，每一行通常是 `[alpha, a, d, theta]`：

| 列       | 含义           | 单位  |
| ------- | ------------ | --- |
| `alpha` | 相邻关节轴的扭转角    | 度   |
| `a`     | 沿公法线的连杆长度或偏置 | mm  |
| `d`     | 沿关节轴的偏置      | mm  |
| `theta` | 该关节的零位偏角     | 度   |

前 7 行对应 J1 到 J7，第 8 行是法兰：腕心到法兰 95 mm。CCS 初始化时，SDK 从这张表取出几段关键长度：

- `DH[0][2] = 174.5`：安装原点到肩点
- `DH[2][2] = 287`：上臂
- `DH[4][2] = 314`：前臂
- `DH[3][1] = 18`：肘部偏置
- `DH[7][2] = 95`：腕心到法兰

`arm_idx=0` 和 `arm_idx=1` 都用这张 `8 × 4` 表初始化。它描述的是一条手臂自己内部的结构，所以左右臂在各自安装坐标系里，关节正方向的定义相同。左右臂在公共基座下的安装方向由第 2.3 节的安装矩阵决定。

这张表来自 SDK 演示模型。Craig 改进 DH 的通用定义见配套讲义。 [Craig DH](./craig_dh_zh.md)

### A.2 零位与关节正轴

正轴是这根关节规定的正转轴。关节角的正负都按这根轴来定。

- 正轴是一根有方向的轴线。图上的箭头指向这个方向。
- 正角度按右手定则：右手拇指指向正轴，四指弯曲的方向就是正转。
- 负角度就是反方向转。

箭头不是连杆指向，也不是手臂伸出去的方向。它只说明：这个关节角写成正数时，绕哪根轴、朝哪边转。

下图是零位。这时各轴方向最容易看清。手臂转到第 4 节的姿态后，轴会跟着连杆一起转，但正方向仍由各臂自己的 DH 决定。

![零位时左右臂关节正轴：左臂 J2、J4、J6 向上，右臂这三根向下](./skye_dual_arm_ik_math/joint-positive-axes.svg)

零位时：

- J1、J3、J5 沿手臂向外
- 左臂 J2、J4、J6 向上，右臂这三根向下
- J7 指向机器人前方

以 J2 为例。左臂 J2 正轴向上，左臂 J2 写成 `+10°`，就是绕这根向上的轴正转。右臂 J2 正轴向下，右臂 J2 写成 `+10°`，是绕这根向下的轴正转。两边都叫正转，但正轴方向相反，所以在公共基座里看到的转动方向也可以相反。

## 附录 B. RViz 回放

在 RViz 中预览第 4 节的两帧关节角。可以直接观看已录制的视频，画面依次显示初始姿态、两手上移 20 mm、回到初始姿态，循环三轮。 [skye_dual_arm_ik_rviz.mp4](./skye_dual_arm_ik_rviz.mp4)

### B.1 模型与关节映射

录制使用的 URDF 位于以下本机路径。

```text
/home/holdon/Projects/motion_planning_from_scratch/gento_skye_moveit_config/config/gento_skye.urdf
```

网格文件现在放在本仓库的 `Gento Skye urdf(gripper)/`。`motion_planning_from_scratch` 和 `xense-openpi-tactile-tianji` 里的旧路径仍能打开，因为那里留了符号链接。这份 URDF 用于姿态预览。其基座定义和部分安装尺寸与 SDK 演示模型不同，TCP 数值请按第 4.4 节校验。

左右臂角度都按第 4.3 节的原值换成弧度，分别填进 `Joint1_L`…`Joint7_L` 和 `Joint1_R`…`Joint7_R`。第 4.3 节右臂已经带了自己的正负号，这里不要再取一次负。腰部升降取 `0.08` m，对应讲义里的 `BODY = [80, 0, 0]`。

### B.2 启动 RViz 并发布回放

在第一个终端启动 RViz。

```bash
source /opt/ros/humble/setup.bash
cfg="$HOME/Projects/motion_planning_from_scratch/gento_skye_moveit_config/config"
rviz2 -d "$HOME/Projects/visual_grasp/tools/moveit_preview/preview_replay.rviz" --ros-args \
  -p "planning_robot_description:=$(<"$cfg/gento_skye.urdf")" \
  -p "planning_robot_description_semantic:=$(<"$cfg/gento_skye.srdf")"
```

等窗口里出现机器人后，第二个终端发布起始姿态和上移后的姿态。动画使用关节空间直线插值补齐中间帧。第 4 节的求解和校验覆盖起点与终点。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 - <<'PY'
import math, time, rclpy
from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from rclpy.duration import Duration

def urdf(left, right):
    return [0.08, 0.0, 0.0, *[math.radians(v) for v in left + right], 0.0, 0.0]

start = urdf(
    [17.470, -43.308, 11.804, -79.761, -10.700, -2.874, 9.134],
    [-17.470, -43.308, -11.804, -79.761, 10.700, -2.874, -9.134],
)
goal = urdf(
    [12.75203, -42.20286, 15.22383, -82.35093, -13.52744, -2.02132, 8.81681],
    [-12.75203, -42.20286, -15.22383, -82.35093, 13.52744, -2.02132, -8.81681],
)
names = [
    "waist_jiont_1_prismatic", "waist_joint_2", "waist_joint_3",
    *[f"Joint{i}_L" for i in range(1, 8)],
    *[f"Joint{i}_R" for i in range(1, 8)],
    "head_joint_1", "head_joint_2",
]
frames = [start] * 8
frames += [[(1 - k / 25) * s + (k / 25) * g for s, g in zip(start, goal)] for k in range(1, 26)]
frames += [goal] * 10
frames += [[(1 - k / 25) * g + (k / 25) * s for s, g in zip(start, goal)] for k in range(1, 26)]
frames += [start] * 8

msg = DisplayTrajectory(model_id="Gento Skye urdf")
msg.trajectory_start.joint_state.name = names
msg.trajectory_start.joint_state.position = frames[0]
traj = RobotTrajectory()
traj.joint_trajectory.joint_names = names
traj.joint_trajectory.points = [
    JointTrajectoryPoint(positions=q, time_from_start=Duration(nanoseconds=i * 80_000_000).to_msg())
    for i, q in enumerate(frames)
]
msg.trajectory = [traj]

rclpy.init()
node = rclpy.create_node("skye_dual_ik_preview")
pub = node.create_publisher(DisplayTrajectory, "/visual_grasp/whole_body_replay", 1)
deadline = time.monotonic() + 8
while pub.get_subscription_count() < 1 and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
if pub.get_subscription_count() < 1:
    raise SystemExit("RViz 还没有订阅 /visual_grasp/whole_body_replay")
pub.publish(msg)
pub.wait_for_all_acked(Duration(seconds=5))
print("已发布", len(frames), "帧")
node.destroy_node()
rclpy.shutdown()
PY
```

RViz 左侧应能看到 `Archived whole-body replay - OFFLINE only`。动画会循环播放。关掉窗口即可结束，不会给真机发指令。

## 参考资料

### SDK 示例与源码

1. [双臂基础运动学 Python 示例](../SDK/00040701/PYTHON_EXAMPLE/example_kine_arms_BasicKinematics.py)：看左右臂如何分别传参考关节角。原示例包含连接控制器的步骤，不是本文的离线脚本。
2. [带 Skye 机身的 Python 示例](../SDK/00040701/PYTHON_EXAMPLE/example_kine_BasicKinematics_withGentoSkyeBody.py)：重点读步骤 13–15 的目标换系、单臂 IK 和 FK 验证。固定机身时无需重新求机身逆解。
3. [机身运动学实现](../SDK/00040701/C_SDK/Kinematics/SkyeBodyKinematics/FXSkyeBodyKinematics.cpp)：查 `OnKineLR`，看机身变换如何分别乘左右安装矩阵。
4. [手臂解析 IK](../SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp)：查 `FX_InvKine_Pilot`、`m_InvTool`、`Jv3`、`ref_vx`、`A_M123`、`A_M567_tran` 和 `m_Output_IsJntExd`，对应第 7 节各步。
5. [旋转矩阵分解](../SDK/00040701/C_SDK/FXUtility/FXMath/FXMatrix.cpp) 与[圆周角差](../SDK/00040701/C_SDK/FXUtility/FXMath/FXMath.cpp)：查 `FX_Matrix2ZYZ_DGR`、`FX_Matrix2ZYX`、`FX_MinDif_Circle`。

### 配套讲义与厂商资料

- [Skye 全身控制（WBC）](./skye_whole_body_control_zh.md) · [带约束的微分逆运动学](./diff_ik_constraints_zh.md)
- [GentoSkye M6 单臂 TCP 逆解讲义](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/main/GentoSkye_M6_TCP%E9%80%86%E8%BF%90%E5%8A%A8%E5%AD%A6%E8%AE%B2%E8%A7%A3.md) · [Craig DH](./craig_dh_zh.md)
- [滚转、俯仰与偏航](./euler_rpy_zh.md) · [解析雅可比与几何雅可比](./analytic_vs_geometric_jacobian_zh.md)
- [Skye 规格](https://docs.gentorobotics.ai/zh-CN/skye/specifications/) · [下载中心](https://docs.gentorobotics.ai/zh-CN/resources/downloads/)
