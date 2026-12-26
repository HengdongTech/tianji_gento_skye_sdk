# 方案五＋570 mm 预先求解对照版

**实时逆解请使用 [online.sh 在线版](Reach570_Online.md)。** 本页的 `run.sh` 保留用于预先求解对照。

部署在 Orin 的 `~/Projects/tcp_ik_replay/reach570/`。每条只运行一次，不自动回 Home。没有改写原来的方案五或 WBC 可执行文件。三组已通过 Orin 的模拟发送与停止测试。Flip 71 有一条完成的预先求解真机日志 `logs/flip71.OigoYXxs/`。

## 现场步骤

由熟悉设备的人员操作，确认空载、全程净空，人员退出可达范围，现场人员掌握物理急停。模型没有桌面、周边物体或人员信息。下列步骤中的回 Home 和确认后的回放都会运动。先确认现场的 Home 配置和回程路径，尤其注意上次中断后的姿态。单独执行每段，故障、异响或异常中止后先排除原因。

```bash
ssh "nvidia@${ORIN_HOST:?请先设置现场 Orin 主机名}"
```

```bash
cd ~/Projects/tcp_ik_replay/reach570
source /etc/apex/apex_ros_env.sh
```

每次回放前，在控制源空闲、设备就绪且现场允许时使用控制器的回 Home 服务。此命令独立于回放程序，执行即可能运动。等服务成功、机器人完全停止。若控制器配置的 Home 与录制的 NewHome 不符，使用现场核准的 NewHome，勿放宽起点检查。

```bash
ros2 service call /tj/control/go_home std_srvs/srv/Trigger "{}"
```

1. 首先复测原方案五的 `MoveFlipOneNewHome_20261026_1040_env` 第 71 条。提示时输入 `MOVE flip71`。

   ```bash
   bash run.sh flip71 --observe && bash run.sh flip71 --execute
   ```

2. 第一条正常结束并回到 NewHome 后，运行 `MoveFlipParcelHandToHand_20261103_1045` 第 49 条。提示时输入 `MOVE 000049`。

   ```bash
   bash run.sh 000049 --observe && bash run.sh 000049 --execute
   ```

3. 第二条正常结束并再次回到 NewHome 后，运行同批第 1 条。提示时输入 `MOVE 000001`。

   ```bash
   bash run.sh 000001 --observe && bash run.sh 000001 --execute
   ```

`--observe` 只读关节。执行入口重新检查反馈、故障、控制模式、启动姿态及 ROS 话题。只在确认后才请求输入 3。没有自动清故障、使能、强制切换模式或夹爪读写。头部保持实测角度。首帧过渡 2 秒，正式段结束后保持并检查收敛。普通中断按一次 Ctrl+C，程序沿原路径减速，可能继续前移。二次中断、反馈异常或 20 ms 停顿会中止发送，接管后尝试恢复输入 0。紧急情况使用物理急停。遇到 `FAILED TO RESTORE INPUT 0` 必须现场核实控制状态。

查看最近一轮。正常显示 `reason=completed`，仅表示程序走完指令且末端收敛检查通过。日志包含原解、限速和间距修正后的计划、实际发布指令与反馈，位于 `logs/轨迹编号.随机后缀/`。

```bash
bash run.sh flip71 --last
bash run.sh 000049 --last
bash run.sh 000001 --last
```

## 算法与验证结果

[原作者的 Scheme5](../wbc_alg/scheme5_reach.py) 取自 `22701ff`，文件未改动。用 Orin 本机 ARM SDK 独立求解，保持 570 mm 躯干投影、原时间轴 200 Hz、双手 10 Hz 滤波和历史 702 条的输入对齐方式。Flip 71 用 469 帧 action，另两条直接使用已对齐的 states，避免二次裁切。双手相对滤波目标的原始解均无 1 mm 或 0.5° 超限。没有在线运行 Python IK 或 WBC-QP。

为完成现场连续运动，额外加入四分之一速时间重采样、局部关节平滑、按碰撞模型距离梯度修正双臂。几何修正保留躯干和两腕最后两轴。C++ 以 200 Hz 逐拍发布，独立检查关节、腕部耦合、速度、加速度、身体和手部间距。反馈保护沿用 20/5 mm。手指几何仍包含在模型中，几何间距不是实测净空。新增修正改变了部分 TCP 目标跟踪结果。

| 轨迹 | 正式计划时长 | 原解→计划最大臂单步 | 计划最小身体/手间距 mm | 计划峰值位置/姿态误差 | 计划在原时间轴超限步 |
|---|---:|---:|---:|---:|---:|
| flip71 | 63.40 s | 5.155° → 0.310° | 33.51 / 10.84 | 3.290 mm / 0.393° | 56 / 3121 |
| 000049 | 105.40 s | 4.993° → 0.216° | 30.44 / 10.82 | 6.792 mm / 0.729° | 120 / 5221 |
| 000001 | 72.68 s | 13.980° → 0.304° | 24.88 / 10.86 | 8.906 mm / 1.120° | 221 / 3585 |

计划时长含首尾平滑余量，不含实测起点过渡和结束保持。计划误差按原始 200 Hz 时间轴采样，相对作者滤波目标计算。实测反馈相对上一条命令的偏差另计，包含时延。旧版方案五使用 30 Hz 关键帧和不同的时间策略，不能将上述数字直接当作同速实测对比。

## 复核入口

- [原解生成](../wbc_alg/prepare_reach570.py) 校验三份 HDF5 的 SHA-256，SDK 工作进程在连接 ROS 前退出。
- [指令准备](../wbc_alg/condition_reach570.py) 保存原解、修正量和计划。可用 `cd plans && sha256sum --check *.sha256` 验证。
- [C++ 执行程序](../wbc_alg/cpp/reach570.cpp) 的 `--verify` 走模拟接口，包含峰值处中断和反馈故障注入。`--clock` 按实际时钟模拟。两者都不连接 ROS。
- [单次启动](../wbc_alg/cpp/run_reach570.sh) 和 [日志分析](../wbc_alg/report_reach570.py) 分别对应 Orin 的 `run.sh` 和 `wbc_alg/report_reach570.py`。原解保存在 `*.raw.npz`，修正及命令在 `*.planned.npz`，实际发送记录为 `live.csv`。阶段 0、1、3、2、5 分别表示保持、接近、起点等待、正式回放和终点等待，4 表示中断减速。
