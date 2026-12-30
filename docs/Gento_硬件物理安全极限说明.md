# Gento Skye 硬件物理安全极限说明

本文汇总 Gento Skye（M6SC-696-V4.0 双臂构型）各自由度的出厂标称物理极限（位置、速度、加速度、力矩及联合限位），并对比控制脚本中使用的“软件保守安全上限”与“经验单步阈值”，避免将代码里的经验默认值误当作硬件能力极限。

数据来源：

- 控制器默认配置：[GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini](../控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini)
- 机器人模型文件：[Gento_Skye_v1_mj_sdk.urdf](../Gento_Skye_v1_mj_sdk.urdf)
- 方案六限速实现：[wholebody_ik_v6.py](../scripts/tcp_ik/wholebody_ik_v6.py)

---

## 1. 双臂物理极限（M6SC-696-V4.0，左右对称）

以下参数来自控制器 INI 的 `[R.A0.L0.BASIC]`～`[R.A0.L6.BASIC]`（右臂 `A1` 与左臂 `A0` 限位对称），力矩上限取自 URDF 模型：

| 关节 | 位置范围 (`LimitNeg` ~ `LimitPos`) | 最大速度 `VelMax` | 最大加速度 `AccMax` | URDF 力矩上限 `effort` | INI 单轴 `TorqueMax` |
|---|---|---:|---:|---:|---:|
| J1 | $-170^\circ \sim 170^\circ$ ($\pm 2.967\text{ rad}$) | $180^\circ/\text{s}$ ($3.142\text{ rad/s}$) | $450^\circ/\text{s}^2$ ($7.854\text{ rad/s}^2$) | $108\text{ Nm}$ | — |
| J2 | $-98^\circ \sim 98^\circ$ ($\pm 1.710\text{ rad}$) | $180^\circ/\text{s}$ ($3.142\text{ rad/s}$) | $450^\circ/\text{s}^2$ ($7.854\text{ rad/s}^2$) | $108\text{ Nm}$ | — |
| J3 | $-170^\circ \sim 170^\circ$ ($\pm 2.967\text{ rad}$) | $180^\circ/\text{s}$ ($3.142\text{ rad/s}$) | $900^\circ/\text{s}^2$ ($15.708\text{ rad/s}^2$) | $66\text{ Nm}$ | — |
| J4 | $-145^\circ \sim 60^\circ$ ($[-2.531, 1.047]\text{ rad}$) | $180^\circ/\text{s}$ ($3.142\text{ rad/s}$) | $900^\circ/\text{s}^2$ ($15.708\text{ rad/s}^2$) | $66\text{ Nm}$ | — |
| J5 | $-170^\circ \sim 170^\circ$ ($\pm 2.967\text{ rad}$) | $180^\circ/\text{s}$ ($3.142\text{ rad/s}$) | $900^\circ/\text{s}^2$ ($15.708\text{ rad/s}^2$) | $18\text{ Nm}$ | $18\text{ Nm}$ |
| J6 | $-60^\circ \sim 60^\circ$ ($\pm 1.047\text{ rad}$) | $180^\circ/\text{s}$ ($3.142\text{ rad/s}$) | $900^\circ/\text{s}^2$ ($15.708\text{ rad/s}^2$) | $18\text{ Nm}$ | $18\text{ Nm}$ |
| J7 | $-90^\circ \sim 90^\circ$ ($\pm 1.571\text{ rad}$) | $180^\circ/\text{s}$ ($3.142\text{ rad/s}$) | $900^\circ/\text{s}^2$ ($15.708\text{ rad/s}^2$) | $18\text{ Nm}$ | $18\text{ Nm}$ |

### 1.1 腕部 J6 / J7 联合硬限位

除单轴范围外，M6 腕部存在四象限耦合机械/软件硬限位（见 `[R.A0.CTRL]` / `[R.A1.CTRL]` 的 `BD67*` 参数，以及 SDK 源码 `FX_InvKine_Pilot_CCS`）：

$$
|J7| + 1.025 \times |J6| \le 110.5^\circ
$$

即使 J6、J7 各自均未超出单轴 `LimitNeg` / `LimitPos`，只要联合不等式超限，SDK 逆解仍会拒绝（返回 `-1011`）。详见 [Gento_SDK全身逆解软硬约束说明](Gento_SDK全身逆解软硬约束说明.md)。

---

## 2. 躯干与头部物理极限

| 自由度 | 位置范围 | 最大速度 `VelMax` | 最大加速度 `AccMax` | URDF 力矩上限 | INI 配置段 |
|---|---|---:|---:|---:|---|
| 升降 (`waist_joint_1`) | $0 \sim 900\text{ mm}$ ($0 \sim 0.9\text{ m}$) | $500\text{ mm/s}$ ($0.5\text{ m/s}$) | $1500\text{ mm/s}^2$ ($1.5\text{ m/s}^2$) | — | `[R.L.L0]` |
| 腰俯仰 (`waist_joint_2`) | $-90^\circ \sim 0^\circ$ ($[-1.571, 0]\text{ rad}$) | $150^\circ/\text{s}$ ($2.618\text{ rad/s}$) | $400^\circ/\text{s}^2$ ($6.981\text{ rad/s}^2$) | $194\text{ Nm}$ | `[R.B.L0.BASIC]` |
| 腰旋转 (`waist_joint_3`) | $-30^\circ \sim 30^\circ$ ($\pm 0.524\text{ rad}$) | $110^\circ/\text{s}$ ($1.920\text{ rad/s}$) | $400^\circ/\text{s}^2$ ($6.981\text{ rad/s}^2$) | $194\text{ Nm}$ | `[R.B.L1.BASIC]` |
| 头 Yaw (`Head_J1_Joint`) | $-90^\circ \sim 90^\circ$ ($\pm 1.571\text{ rad}$) | $180^\circ/\text{s}$ ($3.142\text{ rad/s}$) | $1000^\circ/\text{s}^2$ ($17.453\text{ rad/s}^2$) | $22\text{ Nm}$ | `[R.H.L1.BASIC]` |
| 头 Pitch (`Head_J2_Joint`) | $-25^\circ \sim 35^\circ$ ($[-0.436, 0.611]\text{ rad}$) | $180^\circ/\text{s}$ ($3.142\text{ rad/s}$) | $1000^\circ/\text{s}^2$ ($17.453\text{ rad/s}^2$) | $22\text{ Nm}$ | `[R.H.L0.BASIC]` |

> **夹爪说明**：夹爪属于外接末端执行器，物理行程、夹持力和最大开合速度取决于具体夹爪型号（如大寰 / DM 夹爪），未写在本体控制器 INI 中；上层 ROS 控制接口将其指令统一归一化到 `[0, 1]`。

---

## 3. 硬件标称极限 vs. 实际控制安全上限

出厂 INI 中的 `VelMax` / `AccMax` 是**单轴硬件额定极限**，但在实际全身操作任务中**通常不能直接跑满**，主要原因包括：

1. **末端负载与动力学惯量**：抓持物体或挂载重型夹爪后，全速/全加速度运动容易触发电流/力矩保护或加剧末端抖动。
2. **双臂与环境碰撞风险**：高速下控制器跟踪滞后或急停制动距离增大，容易发生双臂自碰撞或撞击桌面。
3. **运动学奇异区附近**：接近奇异位形时，微小笛卡尔空间速度会要求关节角速度剧增。

因此，仓库中不同控制方案对极限的使用方式有本质区别：

### 3.1 方案六的软件折减安全上限（带规划）

在 [wholebody_ik_v6.py](../scripts/tcp_ik/wholebody_ik_v6.py#L44-L60) 的 `limits()` 中，规划层明确读取 INI 并做保守折减，确保不超硬件额定值：

| 通道 | 软件规划速度上限 | 软件规划加速度上限 | 相对硬件额定值 |
|---|---|---|---|
| 双臂 J1～J7 | $\min(0.8 \times \text{VelMax},\; 1.5\text{ rad/s})$ | $0.8 \times \text{AccMax}$ | 速度约 48% 额定值，加速度 80% |
| 升降 | $0.08\text{ m/s}$ ($80\text{ mm/s}$) | $0.3\text{ m/s}^2$ ($300\text{ mm/s}^2$) | 速度 16%，加速度 20% |
| 腰俯仰 / 旋转 | $0.7\text{ rad/s}$ ($\approx 40.1^\circ/\text{s}$) | $2.0\text{ rad/s}^2$ ($\approx 114.6^\circ/\text{s}^2$) | 显著低于额定 $110^\circ\sim 150^\circ/\text{s}$ |
| 头 Yaw / Pitch | $0.8\text{ rad/s}$ ($\approx 45.8^\circ/\text{s}$) | $3.0\text{ rad/s}^2$ ($\approx 171.9^\circ/\text{s}^2$) | 显著低于额定 $180^\circ/\text{s}$ |
| 左右夹爪 | $6.0\text{ /s}$（归一化） | $60.0\text{ /s}^2$（归一化） | 试验限值，需现场确认 |

### 3.2 默认回放脚本的经验单步阈值（无速度规划）

[replay_collected_hdf5.py](../scripts/tcp_ik/replay_collected_hdf5.py#L58-L60) 与 [replay_wholebody_ik_sdk_default.py](../scripts/tcp_ik/replay_wholebody_ik_sdk_default.py#L57-L59) 中的默认参数：

- `--max-angular-step = 0.12` rad
- `--max-lift-step = 0.01` m
- `--max-gripper-step = 0.2`

这组值**不是**从上述硬件 INI 计算出来的，而是写死在脚本中的**每次发布/每关键帧单步位置增量经验阈值**（详见 [默认全身逆解速度计算与命令后处理](Gento_默认全身逆解速度计算与命令后处理.md)）：

- 按 30 Hz 关键帧换算，`0.12 rad` 对应约 $3.6\text{ rad/s}$ 的平均命令变化率——**已高于手臂硬件额定速度 $3.142\text{ rad/s}$ 与腰部额定速度 $1.92\text{/}2.62\text{ rad/s}$**。
- 它既不能保证不超物理加速度，也不能防止轨迹迟到补发时的瞬时超速。真机试跑时需手动调小（例如半速试跑时传 `--max-angular-step 0.05`），或采用带时间参数化规划的方案（如方案六）。
