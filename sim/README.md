# Gento Skye 双臂与腰部 MuJoCo 对照

[30 条跨数据集 MuJoCo 复测报告、90 组结果与失败区间](../docs/IK30_MuJoCo.md)

[IK 失败轨迹索引、逐条明细与复跑方法](../docs/mujoco/ik_replay.md)

[两天的 MuJoCo 测试结论](../docs/MuJoCo_20261223_20261224.md) · [16 组结果](../docs/IK_MuJoCo_pilot.csv) · [Apex 先导实验与复跑方法](../docs/Gento全身IK_MuJoCo探索与选型方案.md#复跑先导实验)

## V2 模型与仿真

在仓库根目录执行 `.venv/bin/python -m mujoco.viewer --mjcf=sim/skye_v2.xml` 打开完整场景。模型使用仓库内的相对路径，需要保留 `models/` 目录。以下命令使用 MuJoCo 4.2.0。

| 用途 | 文件和约定 |
|---|---|
| 厂家原版 | `models/Gento Skye_V2.0_696M6S with gripper_hrs75becttr_SHW5G_URDF/` 保留 1022_fixed 和全部原始网格，含 8 个轮关节。 |
| MuJoCo 适配 | [V2 URDF](../Gento_Skye_v2_mj_sdk.urdf) 固定轮组，保留头和夹爪，使用 SDK 轴名和 00040701 限位。虚拟 TCP 只保留固定坐标系，超出 20 万面的两个 STL 等精度转为索引 OBJ。 |
| 交互仿真 | [skye_v2.xml](skye_v2.xml) 使用 23 个关节、21 个位置执行器。前 17 轴为升降、俯仰、偏航、左臂 7 轴、右臂 7 轴，随后是头部 2 轴、左夹爪和右夹爪。夹爪用 `left_arm_finger_1_joint` 和 `right_arm_finger_1_joint` 控制，0 m 张开，0.04 m 闭合，第二指联动。 |
| 轨迹回放 | [apex_pilot.xml](apex_pilot.xml) 用于无网格批量计算，`sim/out/skye.xml` 用于带网格回放。两者保留 17 轴接口、腕部耦合限制，固定头部与张开的夹爪，关闭接触。 |
| WBC | [轻量 URDF](../wbc_alg/urdf/Gento_Skye_wbc.urdf) 去除视觉和碰撞元素。求解器按名称选取 17 轴，碰撞检测另读 `collision_hulls.npz`。 |

V2 的 `TCP_Link_L/R` 对应厂家 `left_arm_tcp/right_arm_tcp`，腕部到 TCP 已是 95 mm。夹爪中心另见 `left_arm_finger_tcp/right_arm_finger_tcp`。SDK 平移量换算为模型坐标时采用 `p_mm / 1000 + [0.1805, 0, 0.3515]`，升降基座位置以厂家 V2 1022_fixed URDF 的 `waist_Joint1_prismatic` 原点为准，Z 坐标为 351.5 mm。该值未做真机标定。

仿真接触请使用交互 MJCF。直接导入 URDF 时，整块底盘的凸包会占据升降空间，腕部相邻结构也会重叠。交互场景将底盘碰撞体近似为三个盒体，排除底盘与三段腰部、同侧 Link5 与 Link7 的内部接触。伺服参数用于离线仿真，未拟合实机。WBC 另用分区凸包检查自碰撞。

### 从厂家原包重建

```bash
.venv/bin/python sim/apex_urdf.py
.venv/bin/python sim/model.py
.venv/bin/python wbc_alg/make_urdf.py
.venv/bin/python wbc_alg/make_collision.py
.venv/bin/python sim/test_skye_v2.py
.venv/bin/python wbc_alg/test_robot.py
.venv/bin/python wbc_alg/test_collision.py
```

需要 NumPy、SciPy、MuJoCo。C++ 部署另需按 [WBC 配置脚本](../wbc_alg/cpp/configure.sh) 在目标平台重新生成模型和碰撞缓存。

基准包为 `Gento Skye_V2.0_696M6S with gripper_hrs75becttr_SHW5G_URDF.rar`。包内唯一的 `*_1022_fixed.urdf` 与仓库厂家原版逐字节相同，SHA-256 为 `9445a5b6e4e3932a33390e059796638dd8c4f3c3ccce2d763c0f5f8eaa161667`。旧版 URDF 和含旧 URDF 的模型包已移出工作区。历史报告保留原测试条件，旧版日志的关节排列与 V2 可能不同，切换版本后应重新生成回放结果。

## SDK 和方案五对照实验

在项目根目录执行。Linux x86-64，使用仓库原生 SDK。脚本从历史提交 `ace541e` 提取求解器，使用本分支的 V2 模型。

已安装依赖时从 `bash sim/prepare.sh` 开始。测试结果与建议见[方案五软约束改进与 MuJoCo 对照测试](../docs/Gento方案五_软约束改进与MuJoCo对照测试建议.md)。

```bash
uv venv .venv
uv pip install mujoco==4.2.0 numpy==2.5.5 h5py==3.16.0
bash sim/prepare.sh
.venv/bin/python sim/run.py
.venv/bin/python sim/video.py
```

最后一行需要 EGL 和支持 drawtext、libx264 的 ffmpeg。生成 sim/out/compare.mp4，左为原 SDK，右为方案五，绿色球表示目标。可用 .venv/bin/python -m mujoco.viewer --mjcf=sim/out/skye.xml 打开模型。模型引用仓库内的相对路径。

## 测试输入

默认生成 8 秒、30 Hz、241 帧的合成动作，腰俯仰从 −6° 到 −32° 再返回，同时升降、扭腰和伸臂。两套脚本都从相同的 21 维 action 用 SDK 正解生成目标。换录制文件时运行以下命令，然后重新生成视频。每次运行覆盖同名输出。

```bash
.venv/bin/python sim/run.py /path/to/episode.hdf5
```

支持 actions/values 与 actions/timestamp_ns，或 action 与 timestamps/action_ns。缺时间戳时加 --rate 30 指定实际帧率。action 顺序为左臂 7、夹爪、右臂 7、夹爪、升降、yaw、pitch、头 2，单位 m、rad。仅做离线回放，无 ROS 和真机通信。

## 实现与指标

prepare.sh 提取固定提交的 Python SDK、M6SC-696 INI 和回放脚本，仅保留 ROS 客户端文件里的数据读取和计时部分。调用两个原脚本的 --dry-run，--speed 1000 仅缩短离线等待，仿真按原始时间戳推进。默认版躯干刚度 10，方案五采用 SDK 模式、刚度 1、滤波系数 0.3、肘平面追踪和旧躯干回退。原脚本的超时保护仍生效，可在终端核对 SDK timeouts。两套都用相同的位置伺服参数。

- sim/out/sdk.npz 和 v5.npz 为原脚本日志。failed_frames 是任一臂失败的帧数，failure_counts 为默认版左、右失败数或方案五整帧失败数。sdk_peak_mm 为 SDK 模型下最差的手部位置误差。
- report.json 的 raw、command、simulation 分别对比原始 IK、插值限幅后指令和动力学反馈。均按原始关键帧采样，位置用欧氏距离，旋转用相对旋转角，数组按左、右排列。目标是把原录制关节送入同一个 URDF 做正解。V2 左右肩高均为 433.5 mm。
- *_sim.npz 的 qpos 按 MuJoCo 顺序（腰、左、右），ctrl 按执行器顺序（腰、左、右），腰均为升降、pitch、yaw。target 和 actual 是左右 TCP 的位置（m）和行优先旋转矩阵。
- 按原回放方式每帧约 200 Hz 线性插值，逐轴每关键帧最多 0.01 m 或 0.12 rad。仿真步长 1 ms，使用重力补偿和假设的位置增益，未拟合真机驱动、延迟和摩擦。底座、头和夹爪固定，禁用碰撞。保留 TCP 坐标系，去掉零体积 TCP 网格。原 URDF 不变。

## 真机反馈 → 双手 TCP → 在线 IK → MuJoCo

先按上文准备环境，再在项目根目录运行。输入为原始 HDF5 的 states/values，要求有 joint_names、state_units 和 states/timestamp_ns。

```bash
DATA=/path/to/record_data
.venv/bin/python sim/live.py "$DATA/MoveParcelNew_20261027_2100/raw_episode_000071.hdf5"
.venv/bin/python sim/check_live.py
.venv/bin/python sim/video.py --live
```

输出在 sim/out/live。tcp.npz 保存真机反馈经 SDK FK 得到的 tcp_mm，形状为 N×2×4×4，先左后右，SDK 世界系，平移为 mm，工具变换为单位阵。原始时间戳为 timestamp_ns。frames.csv 逐行列出相对秒数、两手矩阵前三行、失败标记、耗时和 URDF 误差。compare.mp4 以 15 fps 显示模拟反馈和绿色目标点。

live.py 只在初始化使用真机关节种子，随后两套算法分别以原始时间戳为节拍，读取相同的当前 TCP，递推各自上次 IK 解。每帧先采样当前 MuJoCo 反馈，再将新解按约 200 Hz 限幅分步送到下一采样时刻。动力学按 1 ms 步进，时间取最近的毫秒。没有用未来 TCP 或按仿真反馈重置求解器。耗时统计包含躯干、双臂和指令组装，late_frames 统计除末帧外未在下一时间戳前完成的次数。使用普通操作系统调度，不能保证硬实时。

report.json 的 ik 和 feedback 分别将原始 IK 关节和仿真反馈关节用 SDK FK 转回目标坐标系。urdf 直接比较 MuJoCo TCP_Link 与真机反馈关节在 URDF 下的正解。均含失败帧。check_live.py 把同一反馈重排成原脚本的 action 输入，核对两套脚本的失败标记和全部 17 轴解，容差 1e-8 m 或 rad。该步骤只写仿真输出目录。

## 用真机 bag 校验跟踪滞后

使用 [ik-test 的 fbd32df](https://github.com/HengdongTech/tianji_gento_skye_sdk/tree/fbd32df20c557cbace6719998ecc414a1401b2d7/Gento全身逆解真机轨迹_20261221) 目录下两份 db3。求解器版本仍为 ace541e。从当前分支提取 bag 到 `sim/.ik/remote`，供延迟校验和后续参数扫描使用。已有这两组 bag 时可跳过前两行。

```bash
mkdir -p sim/.ik/remote
git archive fbd32df20c557cbace6719998ecc414a1401b2d7 -- Gento全身逆解真机轨迹_20261221 | tar -x -C sim/.ik/remote
.venv/bin/python sim/bag_test.py
.venv/bin/python sim/live.py "$DATA/MoveParcelNew_20261027_2100/raw_episode_000071.hdf5" --bag-delay
.venv/bin/python sim/video.py --bag-delay
```

bag_test.py 只读解析这两种已核对的 CDR 布局，使用消息头时间戳，取左右臂、躯干三路公共指令时间。默认 SDK 首条双臂指令缺少同步躯干指令，已排除。以超过 0.5 s 的指令间隔分段，保留起始保持阶段，按每段指令时间范围截取反馈。约 100 Hz 反馈对应最近的 1 ms 仿真帧。使用相同 URDF 对实测和仿真关节做 FK，报告两者的 TCP 距离。这里的目标是复现真机执行结果，与 IK 目标跟踪误差分开统计。

用方案五第一段拟合。在原仿真反馈上按 1 ms 搜索 0 到 200 ms 的额外滞后，使同组各轴的平均关节均方误差最小。升降、腰部两旋转轴、左臂、右臂分成四组。随后把延迟施加到位置指令，再用 MuJoCo 完整积分各段。方案五第二段和默认 SDK 只用于验证，都是同一动作。sim/out/bags/report.json 包含分组延迟和对照结果，*_base.npz 与 *_lag.npz 为反馈轨迹，关节顺序同 NAMES。

--bag-delay 复用标定值，在 live.py 的每个 1 ms 步长施加延迟，写入 sim/out/live_delay。省略参数保留原模式。此模型近似闭环跟踪滞后，不能分离通信、反馈采样、驱动滤波、摩擦等影响。增益、负载或控制频率变化后应重新验证。未启用碰撞和摩擦辨识。

## 方案五 std_body 两层测试

准备好上面的原始 bag 和 sim/out/bags/report.json 后执行以下命令。DATA 指向 record_data，沿用上文路径。

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python sim/sweep.py "$DATA"
```

每个数据集按编号 5 选参、31 验证，完整使用原始反馈时间线。只改 set_condition 的 std_body，单位依次为 mm、度、度，腰顺序是 pitch、yaw。initial 使用原方案五限幅后的首帧，固定值也从同一真实姿态开始，肩腕长度按首帧计算。k_body 为 [1,1,1]。批量运行按模拟时间推进，不测试墙钟实时性。

1. 运动学层用 SDK FK 生成双手目标，逐帧调用方案五，记录双手失败、退回旧躯干、躯干无解、SDK FK 最大位置误差和臂关节最大单帧变化。方案五的 6° 是搜索惩罚阈值，原实现允许超出。
2. 真机响应层包含分组等效滞后、单独的通信延迟序列和 MuJoCo 位置伺服动态。通信时间用方案五第一遍的 ROS 消息头至 bag 记录时间差代理，三路分别按序循环，保持发送顺序。先从每组标定滞后扣除该路中位数，避免重复计算。电机响应用已有增益、阻尼和转子等效惯量近似，未独立辨识。没有额外加入摩擦、接触或碰撞。

sim/out/sweep/episodes.csv 每行是一组参数在一条轨迹上的结果。ranking.csv 按选参集失败帧数、平均 TCP 位置误差、P95 依次升序。先在单条轨迹内汇总左右手和所有帧，再等权平均各条轨迹的均值和 P95。峰值和最大单步取最大值。位置和姿态以同一 URDF 的实测关节正解为参照。测试集只供核对。所有参数组使用相同的通信序列。

## 方案五 k_body 扫描

以下实验只改 args.sdk_k_body，轴序为升降、pitch、yaw。std_body 按方案五取限幅后的首帧姿态。沿用上面的两层模型和数据路径。

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python sim/sweep.py "$DATA" --k-body
OPENBLAS_NUM_THREADS=1 .venv/bin/python sim/sweep.py "$DATA" --refine
OPENBLAS_NUM_THREADS=1 .venv/bin/python sim/sweep.py "$DATA" --holdout
.venv/bin/python sim/report_k.py
```

三轴先各取 0.25、1、3、10，之后用升降 0.5、1、2，pitch 2、3、4，yaw 1、1.5、2 加密，去重后 90 组。每条轨迹累计 3 次躯干超时即提前结束该次运行，留空误差。第 5、31 条均无整帧失败、躯干缺解或超时的组合再测第 47 条。合并排名使用三批结果，因此第 47 条是追加复核，不能当作排名完成后的独立泛化测试。

sim/out/k_body_final/ranking.csv 中 pass 要求 12 条都无失败和超时，且最大臂关节单步不超过 6°。该阈值只用于事后筛选。over6 表示超过该阈值，failed 表示有求解失败或缺解等，timeout 表示有提前结束的轨迹。按组内各条等权 TCP 均值排序。all_episodes.csv 保留逐条记录，提前结束的 frames 为实际处理帧数。
