# Skye WBC-QP 原生 C++17 回放

对应 `alg-wbc` 的 `22701ff`。独立实现默认 WBC-QP、30 Hz 目标输入、200 Hz 控制循环。运行时通过 MuJoCo C API 和 DAQP C API 计算，HDF5 数据及每个录制帧的双手正解在循环前准备。控制循环仍逐拍求解双层 QP、姿态优化、运动限制、自碰撞约束与制动，不预计算关节指令。支持录制 episode，没有增加 OpenPI 在线输入或方案五。

**[方案一移植与测试总报告](../../docs/Gento_WBC-QP_C++移植与Orin验证_20261226.md)**　[702 条 MuJoCo 回归](../../docs/Home702_four.md) · [Parcel 一倍速实测](../../work/orin_wbc/ep71_1x_comparison/README.md) · [Flip 同轨迹对照](../../work/orin_wbc/flip71_live/README.md) · [早期移植验证](VALIDATION.md)

Parcel 一倍速完成，平均发布 199.26 Hz，等待前漏拍 2 次、最大单步 7.718 ms，计时未通过。Flip 一倍速三次均提前退出，一次因周期停顿超过 20 ms，另两次在正式段约 6.06 s 报反馈无效或跟踪超限。当前不保证稳定 200 Hz。

## EP71 统一入口

关节跟踪采用 `22701ff` 的 [check_tracking](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/22701ff/scripts/tcp_ik/replay_wholebody_ik_v6.py#L129-L136)。初始保持 50 拍比较启动时实测值，升降差限 10 mm，旋转关节差限 5°。接近、播放和制动均比较上一条已发送指令，限值为 20 mm 和 10°。包含躯干、双臂和头部，按原有配置不读写夹爪。非有限值或绝对差超过限值会触发退出。初始化防移动、首末到位、自碰撞及反馈时效检查独立生效。

结果文件用 `tracking=joint_22701ff` 标识该判据。运行时的 TCP 跟踪误差继续记录在 CSV 和终端统计中，不再单独触发退出。早期三次 1 倍速试验因旧版 TCP 判据提前退出，已保存的记录未覆盖完整动作。关节误差在限值内仍可能有明显末端偏差。可用 `test_control --tracking-only` 单独测试关节判定边界，无需 ROS 和机器人。

在 Orin 上保留当前脚本名 `live_ep71_stages.py`。旧短测脚本和固定 0.1 倍速的整段脚本已归档。以下命令只预览参数，不连接 ROS，不保存设置。

```bash
cd ~/Projects/tcp_ik_replay
source wbc_22701ff/env.sh
"$PY" wbc_alg/cpp/live_ep71_stages.py --status --speed 1
"$PY" wbc_alg/cpp/live_ep71_stages.py --status --trajectory flip --speed 1
"$PY" wbc_alg/cpp/live_ep71_stages.py --status --speed 0.5 --seconds 5 --filter 8 --collision 25 8
```

| 参数 | 含义 |
|---|---|
| `--trajectory parcel` 或 `--trajectory flip` | 默认 parcel 为 MoveParcelNew。flip 为旧方案五的输入 `episode_MoveFlipOneNewHome_ep71_recorded.hdf5`，保留全部 469 帧和原始时间戳，用 WBC 重新求解。头部保持启动姿态，夹爪不发指令。 |
| `--status` | 默认模式，预览本次参数和预计时长，另列最近保存的本地结果。 |
| `--observe` | 只读真机关节反馈，对齐首帧并检查起点模型间距。 |
| `--execute` | 现场单次执行，需显式指定速度，通过故障、控制源和起点检查后在终端输入 `MOVE`。三种模式互斥。 |
| `--speed S` | 播放倍率，0 < S ≤ 1。不会改变 200 Hz 目标控制频率。 |
| `--seconds T` | 限制正式播放的经过时间，省略时播放全程。原速 parcel 为 1,167 帧、约 11.755 秒，flip 为 469 帧、约 15.600 秒。实际时间受倍率和采样影响，另有接近、稳定和制动时间。 |
| `--filter HZ` 或 `--filter-hz HZ` | 低通滤波截止频率，0 < HZ ≤ 30。默认或仅写 `--filter` 时为 10 Hz。 |
| `--collision BODY HAND` 或 `--clearance-mm BODY HAND` | 起点及运行时反馈模型的最小间距，身体 20–300 mm、手部 5–300 mm。省略或仅写 `--collision` 取 20 和 5 mm。可调高停止阈值，QP 避碰和制动约束保持原设置。模型不检测周围人员或外部障碍物。 |

设置仅对本次调用生效。日志位于 `wbc_22701ff/native/build-staged71/`，parcel 使用 `trial.*/`，flip 使用 `flip71.*/`。其中 `live.csv.result.txt` 记录轨迹、参数和退出原因。查询时带相同的 `--trajectory`。历史目录及日志仍可访问。

## Orin 上复跑，默认无机器人控制

以下命令适用于已部署依赖和数据的 Orin，使用现场构建的二进制。目录在当前分支根目录的 `wbc_alg/cpp`。不要进入另一个固定版本的 `alg-wbc/` 子工作树。

```bash
cd ~/Projects/tcp_ik_replay
B="$PWD/wbc_22701ff/native/build"
E="$PWD/wbc_22701ff/raw_episode_000071.hdf5"
bash wbc_alg/cpp/bench.sh "$B" "$E"
```

脚本每次新建独立的 bench 目录，四种模式各测 10 秒播放时间、半速，加接管前保持、接近和收尾。它只调用没有 ROS 依赖的 wbc_replay。单项示例及日志分析如下。

```bash
out=$(mktemp -d "$B/single.XXXXXXXX")
"$B/wbc_replay" "$E" --model "$B/models" --speed .5 --seconds 10 --filter --collision --log "$out/result.csv"
python3 wbc_alg/cpp/timing.py "$out/result.csv"
```

- 默认只空跑，默认关闭滤波及自碰撞。--filter 为 10 Hz，--filter-hz 可指定 (0,30]。--source-hz 只调目标输入，--speed 只调播放倍率。--seconds 按播放阶段的经过时间计，按下一次输入采样截断。
- --fixed 使用虚拟时钟进行可复现对照，**不能用于评估实际调度**。默认按单调时钟绝对截止时间等待，不在延迟后连续突发补发。可选 --spin-us 1～500 调整最后一段忙等，默认 0，不设置系统优先级、功耗或 CPU 亲和性。
- 按 22701ff 的 ROBOT.md 和 run_robot.py 计时。实时时钟下，完成且 `missed_ticks=0`、最大求解时间小于 5 ms 返回 0。回放完成但等待前迟到超过 5 ms 或最大求解时间达到 5 ms 返回 2。中断和错误仍返回 1。固定时钟仅做数值验证。
- 当前 `missed_ticks` 与兼容字段 `pre_wait_missed` 都按等待前的 `ready_late_ms > 5` 计数。旧版本的 `missed_ticks` 对应现在的 `wake_late_ticks`（等待后 `late_ms >= 5`）。唤醒迟到、反馈到计算结束的耗时和相邻提交间隔仅供记录，不决定退出码。原有超过 20 ms 的停顿处理、反馈和跟踪保护不变。退出时先看 `reason`。
- CSV 记录模拟或实际提交时间、求解墙钟与线程 CPU 时间、反馈至计算结束耗时、等待前和唤醒后迟到量、反馈时间戳、命令与反馈、双手目标。flags 为 8 初始化、0 正常、1 目标变旧、4 制动。cmd0～16 与 feedback0～16 依次是升降(m)、pitch、yaw、左臂7轴、右臂7轴(rad)。头部单独记录。新日志使用独占创建，循环退出后写盘，强制杀进程可能留下空文件。
- 循环内仍有 Eigen 和 DAQP 的动态内存分配，普通 Linux 线程调度可能被抢占。该实现不承诺硬实时。

## 从源码构建

需要 CMake 3.18+、C++17、Eigen 3.4、HDF5 C++ 开发库、Python 与 MuJoCo wheel。Python 用于查找共享库、导出当前架构和版本的碰撞模型以及运行对照工具。参考代码需要 numpy、scipy、h5py、daqp。CMake 固定 DAQP 0.12.1 并校验源码包 SHA-256。网络可用时自动下载，也可设置 DAQP_ARCHIVE 为同版本 PyPI 源码包的绝对路径。DAQP 的 MIT 许可证在构建目录 DAQP-LICENSE.txt。

在 Orin 上使用独立的 MuJoCo 3.17.0，不修改系统采集环境。换 Python、MuJoCo 或 CPU 架构请用新的构建目录重新生成模型。

```bash
cd ~/Projects/tcp_ik_replay
source wbc_22701ff/env.sh
export PYTHONPATH="$PWD/wbc_22701ff/mj317_dry:$PWD/wbc_alg:$PWD/scripts/tcp_ik:$PYTHONPATH"
export DAQP_ARCHIVE="$PWD/wbc_22701ff/native/daqp-wbc.tar.gz"
B="$PWD/wbc_22701ff/native/build"
E="$PWD/wbc_22701ff/raw_episode_000071.hdf5"
WBC_ROS2=ON bash wbc_alg/cpp/configure.sh "$B"
"$B/test_control" "$B/models" "$E"
"$PY" wbc_alg/cpp/test_replay.py --exe "$B/wbc_replay" --model "$B/models" --episode "$E"
"$PY" wbc_alg/cpp/test_clearance.py --exe "$B/solver_probe" --model "$B/models" --episode "$E" --stress-only --jobs 1
```

最后一条命令依次运行六组接近自碰撞的合成动作，检查速度、加速度和模型间距。耗时仅包括 C++ 的 `Solver::step`，不含输入滤波、间距复查、等待或发送。耗时仅作报告，返回值检查数值和间距等条件。实际周期另用 `bench.sh` 检查。

在 PC 上从仓库根目录运行。先激活已安装上述依赖的 Python 环境。下例使用本分支的 Python 参考和随测试结果保存的 1,167 帧 Parcel 对齐样本。早期 7,565 拍对照使用另含准备段的原始 1,664 帧文件，拍数不同。

```bash
B="$PWD/wbc_alg/cpp/build"
export PY="$(command -v python3)"
REF="$PWD/wbc_alg"
E="$PWD/work/orin_wbc/ep71_1x_comparison/data/trial._q14jw69/episode71_aligned.hdf5"
bash wbc_alg/cpp/configure.sh "$B" "$REF"
bash wbc_alg/cpp/check.sh "$B" "$E" "$REF"
```

离线构建前可将 `DAQP_ARCHIVE` 设为 DAQP 0.12.1 源码包的绝对路径。默认从 PyPI 获取并校验摘要。入口参数另用 `"$PY" -B wbc_alg/cpp/test_ep71_entry.py` 检查。

check.sh 包括输入布局、异常处理、制动和距离梯度、整段时钟回放、双层 QP、六项压力与四十项随机测试。可用 INITIAL_CSV 指向原作者的 ik_replay_specified/initial.csv。缺该表时以所选 episode 首帧为压力测试起点，不等同于原作者数据集。原始 hard 和 regression 的完整验证仍需独立数据。

## ROS 2 是单独的可选构建目标

默认 WBC_ROS2=OFF，wbc_replay 无 ROS 通信且拒绝 --execute。编译 wbc_ros 需要 ROS Humble、rclcpp、sensor_msgs、std_msgs 和 marvin_msgs。只读观察命令如下。

```bash
source /etc/apex/apex_ros_env.sh
"$B/wbc_ros" "$E" --model "$B/models" --observe --filter --collision
```

--observe 只订阅 /tj/joint_states，核对 19 关节名称、顺序、时间戳及有限性，输出起点偏差和可选的模型间距，不创建控制发布器或输入切换客户端。

独立 wbc_ros 的运动路径需要显式 --execute、新日志和交互输入 MOVE，不允许与 --fixed 或 --observe 并用。保留 50 拍初始保持、输入 3 和回退到 0、反馈与跟踪检查、运动限制、异常制动和两次中断语义。输入切换超时也尝试回退。它不调用清故障、使能或模式准备服务。头部保持实测值，无夹爪订阅、检测或指令，夹爪几何仍用于自碰撞。没有环境、桌面、负载检测。已记录的运动测试范围和中断原因见页首总报告。
