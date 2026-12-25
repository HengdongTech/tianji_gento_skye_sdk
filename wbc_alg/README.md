# 双手全身运动控制

这里有两种方法：WBC-QP，以及方案五加手臂长度限制。两者每一步只用目前和过去的目标求解。到目前为止只用录制数据离线测试，尚未在机器人上测试。

| 文件 | 用途 |
|---|---|
| `robot.py` | 共用机器人模型、运动学与评分限制 |
| `target_filter.py` | 双手目标的因果输入滤波 |
| `solver.py` | WBC-QP 求解 |
| `make_collision.py`、`urdf/collision_hulls.npz` | 产生及保存各部件凸包 |
| `collision.py` | 自碰撞距离与梯度 |
| `scheme5_reach.py` | 方案五及手臂长度限制 |
| `make_urdf.py` | 产生求解与评分用的 URDF |
| `run.py` | 运行数据、评分及比较 |
| `realtime.py`、`run_robot.py` | 实时控制器与真机运行程序，操作方式见 `ROBOT.md` |
| `test_robot.py`、`test_solver.py`、`test_scheme5.py`、`test_target_filter.py`、`test_collision.py`、`test_realtime.py` | 测试模型、控制器及滤波器 |

## 共用部分

输入是双手 TCP 的位置与旋转目标，以及第一帧的关节位置。每一步输出 17 个关节速度并更新关节位置。顺序为升降、pitch、yaw、左手 J1～J7、右手 J1～J7。升降以 m、m/s 表示；其他关节以 rad、rad/s 表示。头部固定为零。

SDK 的位置以 mm 表示。转成模型坐标时，位置为 `p / 1000 + [0.18048, 0, 0.36213]`，旋转不变。方案五调用 SDK 前会反向转换。

| URDF | 内容与用途 |
|---|---|
| 原始 `Gento_Skye_v1_mj_sdk.urdf` | 位于 repo 根目录，来自合作者的 commit `ac90932`。由 `sim/apex_urdf.py` 从 Apex 模型产生：加入 SDK INI 的关节限位与速度、设置 mesh 路径，并在法兰外 7 mm 加入 `TCP_Link_L/R`。这里不修改原文件。 |
| 修改后 `wbc_alg/urdf/Gento_Skye_wbc.urdf` | 只移除 `<visual>` 和 `<collision>`；关节、尺寸、限制与惯性不变。WBC-QP 与评分都加载此文件。 |

Apex 来源模型 `sim/apex/Gento_Skye_v1_mj.urdf` 不在此 repo。方案五求解时不使用 URDF，而是使用 SDK 与手臂 INI。根目录 URDF 更新后，重新产生并测试：

```bash
.venv/bin/python wbc_alg/make_urdf.py
.venv/bin/python wbc_alg/test_robot.py
```

## 输入滤波（`target_filter.py`）

滤波器在控制器之前处理双手目标，是输入信号处理而非 WBC 的一部分。它只使用目前及过去的目标，从第一个目标静止开始。令 $`w=2\pi f_c`$、$`\zeta=1/\sqrt2`$，每个时间步依次更新：

```math
v\mathrel{+}=dt\,[w^2(p_t-p)-2\zeta wv],\quad p\mathrel{+}=dt\,v,
```
```math
\omega\mathrel{+}=dt\,[w^2\mathrm{rotvec}(R_tR^T)-2\zeta w\omega],\quad R\leftarrow\exp(dt\,\omega)R.
```

默认截止频率为 10 Hz；`--filter 0` 关闭滤波。以下为连续系统对恒速输入的理论延迟 $`2\zeta/w`$：

| 截止频率 | 理论延迟 |
|---|---:|
| 5 Hz | 45 ms |
| 7 Hz | 32 ms |
| 10 Hz | 22.5 ms |

`wbc` 误差比较手部与滤波后目标，失败帧由此判定；`total` 比较手部与原始目标，包含滤波引入的偏差，因此两者都需要。摘要也记录使位置误差 p99 最小的整数样本延迟（0～20 个样本）及对齐后 p99；非等间隔数据以对齐时间差的中位数换算毫秒。NPZ 的 `errors` 和 `errors_total` 分别保存两种误差。

## 方法一：WBC-QP（`solver.py`）

第一层先让双手跟踪目标。第二层只在不改变第一层任务速度的方向，调整姿态并平滑速度。两层都考虑关节限制。

令 $`q`$ 是 17 个关节位置，$`\dot q`$ 是要求的速度，$`\dot q_{prev}`$ 是上一步速度。$`J`$ 是双手 TCP 的雅可比，$`v`$ 是目标前馈速度与姿态误差反馈之和。位置与旋转列分别乘 `pos_scale` 和 `rot_scale`；以下用 $`A`$、$`v_s`$ 表示缩放后的雅可比和速度。

第一层求 $`\dot q_1`$：

```math
\min_{\dot q}\; \tfrac12\|A\dot q-v_s\|^2+\tfrac{\epsilon}{2}\|\dot q\|^2+\tfrac{w_1}{2}\|\dot q-\dot q_{prev}\|^2.
```

第一项跟踪双手，第二项是正则化，第三项减少速度变化。反馈增益为 `kp`，实际增益不超过 $`1/dt`$。

第二层令 $`\dot q=\dot q_1+Nz`$，其中 $`N`$ 是 $`A`$ 的零空间，求：

```math
\min_z\; \tfrac12\|\dot q-v_{pref}\|_D^2+\tfrac{w_2}{2}\|\dot q-\dot q_{prev}\|_D^2-g^T\dot q,\qquad
v_{pref}=k_{pref}(1-s_{max})(q_{pref}-q).
```

$`D`$ 是关节权重。$`q_{pref}`$ 是该轨迹第一帧的关节位置，躯干先裁到允许范围，之后固定。$`g`$ 是可操作度梯度；只计算各手臂自身的雅可比，低可操作度时才推动手臂。第二项平滑速度；另外以加速度盒约束限制速度变化。第一层平滑权重较小，主要平滑放在第二层。

$`s_{max}`$ 是双手臂的最大低可操作度权重。手臂接近伸直时，姿态偏好拉力会减弱。碰撞回避作用时，或目标接近静止且手已到位（或手臂已伸直、够不到）时，加速度在 0.1 秒内逐渐增加；一般跟踪不受影响。刹车不会因此变慢。

| 限制 | 值与来源 |
|---|---|
| 手臂位置 | J1/3/5 ±170°、J2 ±98°、J4 −145°～60°、J6 ±60°、J7 ±90°；各端缩 1.5°。来源是 SDK 手臂 INI 与 URDF。 |
| 自碰撞 | 身体 20 mm、双手 5 mm 的安全距离；详见下方。 |
| 手腕耦合 | $`1.025\lvert J6\rvert+\lvert J7\rvert\le109°`$；原限制 110.5°，缩 1.5°。 |
| 升降 | 0.430～0.665 m，来自方案五。 |
| pitch、yaw | −60°～0°、±28°；由方案五的 −50°、±24° 放宽；URDF 为 −90°、±30°。 |
| 速度 | 手臂 144°/s；升降 0.25 m/s；pitch 75°/s；yaw 55°/s。 |
| 加速度 | 手臂 J1–J7 为 450、450、900、900、900、900、900°/s²；升降 1.5 m/s²；pitch、yaw 各 400°/s²。来源：SDK 手臂与躯干 INI 的 AccMax。 |
| 位置与手腕 CBF | $`\gamma=20/s`$，要求 $`\gamma dt\le1`$。 |

距离边界 $`h`$、最大减速度 $`a`$ 时，朝边界的速度上限在 $`h\le a/\gamma^2`$ 为 $`\gamma h`$，更远时为 $`\sqrt{2a(h-a/(2\gamma^2))}`$，再与速度上限取较小值；$`h\le0`$ 时 $`\gamma h`$ 会拉回范围。公式使用 $`a=\mathrm{brake\_scale}\,(0.9)`$ 乘以硬件加速度限制，因为离散的 5 ms 步进比连续公式最多需要多 5% 的减速度。手腕耦合列也使用此公式，$`a=0.9\times900°/s²`$。加速度限制打开时，两式在接点的值与斜率相同，并为刹车保留距离。`acc_scale` 同时缩放关节及手腕的加速度，设为 0 停用并恢复原本的线性位置界限。

若某关节的加速度区间与位置／速度区间不相交，就在加速度上限内尽力减速，朝后者靠近，不超过加速度上限，并记入 `acc_relaxed`。停用碰撞时若 QP 无解会移除加速度盒重试；启用碰撞时则保留加速度盒并使用下述刹车后备。每只手的位置与旋转反馈分别限制在 $`\min(k_p\|e\|,\sqrt{2a_{fb}\|e\|})`$，默认线性 $`a_{fb}=2`$ m/s²、旋转 $`a_{fb}=6`$ rad/s²。

每步最多求解两次（`passes=2`）。第一次用目前姿态的雅可比；第二次用预测姿态的雅可比修正线性化误差，保留实际反馈所要求的剩余误差。修正误差小于 `pass_tol` 时可提早结束。

主要参数来自 `Params`：

### 自碰撞

运行 `make_collision.py` 从根目录 URDF 的网格创建各部件的凸包，保存为 body 坐标下的 float32 顶点；运行时不读 STL。

| 部件 | 几何 |
|---|---|
| 底座 | base_link 拆为 chassis、column、mast 凸包 |
| 躯干及头部 | carriage、torso2/3、head1/2 各自凸包 |
| 左右手臂 | Base 与 Link1～7 各自凸包 |
| 夹爪 | Link7 坐标下的支架与摄影机、手掌及手指盒；手指盒涵盖所有开口 |

夹爪尺寸量自 main 分支旧模型「Gento Skye urdf(gripper)」，仍须确认。固定配对分为手臂与身体、同一手臂、左右手臂、躯干与立柱，以及双手与双手。双手类包含 Link6/7 与夹爪；其他配对归为身体。使用包围球筛选，再求凸包带符号距离及最近点雅可比。

每一步都确认还刹得住：默认关闭自碰撞，以 `--collision` 启用。查找 150 mm 内配对，距离 $`d`$、梯度 $`g`$、安全距离 $`d_{safe}`$，令 $`h=d-d_{safe}`$，前一步速度为 $`p`$，各关节刹车加速度 $`a=\mathrm{brake\_scale}\,\mathrm{acc}`$。$`h>0`$ 时有两列：

```math
-g^T\dot q\le\gamma h,\qquad
-[g\odot(dt+|p|/a)]^T\dot q\le h-g^T(p\odot|p|/(2a)).
```

第二列是下一步加完整刹车位移的线性化。$`h\le0`$ 时只使用推出列，右侧为 $`\max(\mathrm{col\_push}\,h,-\mathrm{col\_push\_speed})`$；`acc_scale=0` 时只使用接近列。若无解，将推出列提高至零，并移除右侧为负的停止列后重试；仍无解时各关节以自己的刹车加速度减速，不扩大加速度盒。

接受 QP 结果前，先仿真「走这一步、再全力刹停」会实际运行的每一格 5 ms 姿态，并检查所有配对，不论目前相距多远。每段关节位移不超过 2°、升降不超过 7 mm；任何配对在一段的两端只比底线多出不到 50 mm 时，这段的每一格都检查。每个姿态不得低于身体 10 mm、双手 3 mm，或目前距离（取较小者）。同一条刹车路径也必须留在关节限位与手腕耦合限制内；手腕另以停止距离约束提早减速。不通过则运行前一步已确认的刹车，计入 `col_stop`。此模型不涵盖环境与手持物体。

这采用 viability／刹车安全的想法，参见关节限制的 Del Prete, RA-L 2018，doi [10.1109/LRA.2017.2738321](https://doi.org/10.1109/LRA.2017.2738321)，以及碰撞回避 QP IK 的 Zhang & Kikuuwe, J. Intell. Robot. Syst. 2026，doi [10.1007/s10846-025-02335-z](https://doi.org/10.1007/s10846-025-02335-z)。此处是较简单的采样版本，没有形式证明。

| 名称 | 默认值 | 意义 |
|---|---:|---|
| `collision`, `d_act`, `d_safe`, `d_safe_hand` | false, 0.150, 0.020, 0.005 | 启用、作用距离及身体／双手安全距离（m） |
| `d_stop`, `d_stop_hand`, `brake_scale` | 0.010, 0.003, 0.9 | 最终停止距离（m）与刹车加速度缩放 |
| `kp`, `gamma` | 40, 20 | 姿态反馈与限制增益（1/s） |
| `pos_scale`, `rot_scale` | 10, 1 | 位置与旋转任务列的缩放 |
| `passes`, `pass_tol` | 2, 1e-6 | 每步最多求解次数、提早结束误差（m 或 rad） |
| `eps`, `w1`, `w2` | 1e-6, 0.01, 1 | 第一层正则化、两层平滑权重 |
| `w1_far`, `v_fb_lin`, `v_fb_rot` | 10, 0.3, 1 | 手被挡住或够不到时的第一层平滑权重、追赶目标的最大速度（m/s、rad/s） |
| `k_pref`, `k_m` | 2, 1 | 姿态偏好增益（1/s）、可操作度增益 |
| `m_ref`, `m_low`, `m_high` | 0.04, 0.015, 0.030 | 可操作度梯度范式及作用范围 |
| `svd_tol`, `relax`, `det_guard` | 1e-6, 1e-7, 1e-16 | 零空间相对截断、第二层限制松弛、梯度行列式下限 |
| `lift_weight`, `torso_weight`, `arm_weight` | 12, 1, 0.1 | 升降、pitch/yaw、手臂的姿态权重 |
| `brake_scale` | 0.9 | 刹车规划使用的硬件加速度限制比例 |
| `acc_scale`, `a_fb_lin`, `a_fb_rot` | 1, 2, 6 | 加速度缩放、位置与旋转反馈刹车上限 |
| `ramp_time`, `guard_hold` | 0.1, 0.2 | 加速度渐增时间、碰撞回避后的淡出时间（s）；`ramp_time` 为 0 时停用 |
| `still_lin`, `still_rot` | 0.01, 0.05 | 目标接近静止的线速度与角速度（m/s、rad/s） |
| `arm_acc_deg`, `lift_acc`, `pitch_acc_deg`, `yaw_acc_deg` | (450, 450, 900, 900, 900, 900, 900), 1.5, 400, 400 | 上表加速度限制 |
| `arm_speed_deg`, `lift_speed`, `pitch_speed_deg`, `yaw_speed_deg` | 144, 0.25, 75, 55 | 上表速度限制 |
| `arm_margin_deg`, `wrist_limit_deg`, `wrist_margin_deg`, `wrist_ratio` | 1.5, 110.5, 1.5, 1.025 | 手臂边界及手腕耦合限制 |
| `lift_min/max`, `pitch_min/max_deg`, `yaw_min/max_deg` | 0.430/0.665, −60/0, −28/28 | 躯干位置限制 |
| `arm_min_deg`, `arm_max_deg` | (−170, −98, −170, −145, −170, −60, −90), (170, 98, 170, 60, 170, 60, 90) | 手臂原始位置上下限 |

尚未实现动力学。真机运行见 [ROBOT.md](ROBOT.md)。

## 方法二：方案五＋手臂长度限制（`scheme5_reach.py`）

方案五是合作者的方法，本身没有修改。这里在外层加入躯干投影，让双手目标尽量保持在手臂可达距离内，再由方案五跟踪双臂。

每一步：

1. 用 SDK 从目前躯干和双手目标求躯干；失败时沿用目前躯干。
2. 将结果裁到躯干范围，并以 0.3 低通得到期望躯干。
3. 加入手臂长度限制做投影，并限制躯干单步变化。
4. 在投影后的躯干下跟踪双臂。若失败，用前一个躯干重试；仍失败则保持全部关节。

投影的目标与限制为：

```math
\min_b\;\|S^{-1}(b-\hat b)\|^2,\qquad D_L(b),D_R(b)\le 570\ \mathrm{mm}.
```

$`b`$ 是躯干位置，$`\hat b`$ 是低通后的期望，$`S=\mathrm{diag}(10,2,2)`$ 是躯干尺度；$`D_L,D_R`$ 是左右手由目标推算的肩腕距离。投影也受躯干范围和单步限制约束。距离限制允许松弛，但有很重的惩罚，并以局部线性化迭代求解。

默认 570 mm 小于完整伸长的 602.08 mm，依七个失败数据集选定。以下是既有测试：570、575、595 为 200 Hz，共 61,789 步；580、585 为原始时间，共 56,557 帧；仅运动学。

| 限制 | 失败 | 手臂单步最大变化 |
|---|---:|---:|
| 570 mm（默认） | 0 | 9.1° |
| 575 mm | 0 | 6.9° |
| 580 mm | 157 | 21.4° |
| 585 mm | 444 | 15.3° |
| 595 mm | 951 | 34.3° |

```bash
.venv/bin/python wbc_alg/run.py hard --method reach --hz 200
.venv/bin/python wbc_alg/run.py hard --method scheme5 --hz 0
```

`reach` 使用投影，`scheme5` 不加长度限制；`--reach` 可设置长度，默认 570 mm。手臂仍可能跳动；此方法没有加速度限制，也没有自碰撞限制。

## 验证

在 x86 PC 的 repo 根目录运行，使用 repo 的 Python：`.venv/bin/python`。文件夹 `ik_replay_specified` 和 `regression_trajectories` 要与 repo 文件夹并排。任一手与算法收到的目标相差超过 1 mm 或 0.5 deg，该步就算失败。最后一行 `TOTAL` 显示步数及失败步数。`run.py` 默认使用 10 Hz 滤波；加 `--filter 0` 可关闭。

**WBC-QP**

```bash
.venv/bin/python wbc_alg/run.py hard
.venv/bin/python wbc_alg/run.py regression
.venv/bin/python wbc_alg/run.py regression --collision
.venv/bin/python wbc_alg/run.py random --collision
.venv/bin/python wbc_alg/run.py stress --collision
.venv/bin/python wbc_alg/test_solver.py
.venv/bin/python wbc_alg/test_collision.py
.venv/bin/python wbc_alg/test_realtime.py
```

- `hard` 预期失败 0 / 61,789 步。
- `regression` 预期失败 1 / 37,813 步，在 `FlipMoveLeft` 的 `raw_episode_000005`。
- `regression --collision` 预期失败 101 / 37,813 步，在同一条双手接触的 episode，最大位置误差 1.9 mm。
- `random` 和 `stress` 的目标刻意设为无法到达，不看失败步数。检查 `wbc_alg/out/random_wbc-qp_summary.json` 和 `wbc_alg/out/stress_wbc-qp_summary.json`，确认 `body_clearance_min_mm` >= 10，`hand_clearance_min_mm` >= 3，允许 0.01 mm 的四舍五入误差。
- 三个 `test_*.py` 都要通过。

**方案五＋长度限制 570 mm**

```bash
.venv/bin/python wbc_alg/run.py hard --method reach
.venv/bin/python wbc_alg/run.py regression --method reach
.venv/bin/python wbc_alg/test_scheme5.py
```

`hard` 预期失败 0 / 61,789 步，`regression` 预期失败 0 / 37,813 步，测试也要通过。这个检查还需要 `SDK/00040701` 中的 x86 SDK 函数库，因此目前不能直接在 Orin 运行。

通过只代表双手到达目标。方案五＋长度限制尚不能上真机：缺少真机实时运行程序和加速度限制；`run_robot.py` 只播放录制的 episode，实时输入尚未实现。

抖动是同一关节在相邻两拍，从超过加速度上限一半变成反方向超过一半的次数。PC 以全速、30 Hz 目标、单核测试；另测 6 段快速且接近碰撞的动作，共 6,538 拍。

| 模式 | MoveParcelNew 71 抖动／最慢 ms | FlipMoveLeft 5 抖动／最慢 ms | 6 段平均／最慢 ms | 超过 4 ms | 超过 5 ms |
|---|---:|---:|---:|---:|---:|
| raw | 255 / 2.80 | 570 / 2.78 | 1.32 / 2.13 | 0% | 0% |
| ＋滤波 | 0 / 2.03 | 154 / 2.34 | 1.41 / 1.63 | 0% | 0% |
| ＋碰撞 | 255 / 2.55 | 568 / 3.80 | 2.64 / 7.12 | 7.5% | 1.9% |
| ＋滤波＋碰撞 | 0 / 2.43 | 156 / 3.14 | 2.75 / 6.53 | 9.7% | 1.3% |

200 Hz 每拍 5 ms。前两条轨迹没有一拍超过 4 ms。超过 5 ms 时命令晚送；超过 20 ms 时脚本刹停。Orin 时间尚未测量。

方案五＋长度限制的离线测试中，打开 10 Hz 滤波时，手臂在一个 5 ms 步骤最多跳动 9.07 deg，0.87% 的步骤超过手臂加速度限制。合作者的 `scripts/tcp_ik/replay_wholebody_ik_realtime.py` 在真机运行没有 570 mm 限制的方案五，不能验证此方法；指令见 `docs/Gento真机全身实时逆解测试指令_20261221.md`。

## 比较与测试

```bash
.venv/bin/python wbc_alg/test_robot.py
.venv/bin/python wbc_alg/test_target_filter.py
.venv/bin/python wbc_alg/run.py hard --jobs 7
.venv/bin/python wbc_alg/run.py compare --out wbc_alg/out
```

`stress` 使用六个合成碰撞目标，2 秒到目标、停留 1 秒、2 秒返回；输出目标与返回误差。`random` 使用 seed 0 的 40 集，每手依次前往四个随机位置与旋转目标，再返回。`--collision` 启用 WBC-QP 自碰撞限制，默认关闭。各方法均在计时外计算两类最小距离，NPZ 的 `clearance` 保存每帧距离（m）；摘要记录最小距离、低于阈值的步数及碰撞限制启用／停止次数。

`hard` 使用指定的困难数据，`regression` 使用回归数据。`--method` 可选 `wbc-qp`（默认）、`reach`、`scheme5`。`--data` 指定 hard 数据目录或 regression 的 HDF5 glob；`--jobs` 指定进程数；`--out` 指定输出目录；`--tag NAME` 在摘要与 NPZ 目录名称后加入标签，方便并列比较。`--set kp=40` 等可覆写 WBC-QP 的数值参数；`--no-pref`、`--no-manip`、`--no-smooth` 分别停用姿态偏好、可操作度项与平滑项。

`--hz` 默认 200：位置线性插值、旋转球面插值至固定时间网格，每点运行一步。设为 0 使用原始时间；WBC-QP 保留子步，方案五每帧一步。

任一手的位置误差超过 1 mm 或旋转误差超过 0.5°，该帧计为失败。位置误差、失败帧与关节余量用同一机器人模型及限制衡量；加速度超限比例分别以升降、pitch、yaw 与手臂硬件加速度计算，相对容差为 1e-6。摘要存为 `{mode}_{method}_summary.json`，每集 NPZ 存于 `{mode}_{method}/`，包含时间、关节、速度、误差、肩腕距离及可操作度。`compare` 打印输出目录中已有摘要的比较。
