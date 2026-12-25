# 真机操作

目前只有 WBC-QP 可以用于真机。程序尚未在真机或 Orin 运行。操作时须有人握住紧急停止按钮；程序不知道桌面、物体或手持物。

PC 验证和算法细节见 [README.md](README.md)，必须先通过 PC 验证。

## 选项

| 模式 | 选项 | 什么时候用 | PC 最慢 ms |
|---|---|---|---:|
| raw | 不加 | 只空跑比较；关节会震动，不要首先用于真机 | 2.80 |
| ＋滤波 | `--filter` | 第一次上真机 | 2.34 |
| ＋碰撞 | `--collision` | 只空跑比较 | 7.12 |
| ＋滤波＋碰撞 | `--filter --collision` | 第 5 步 | 6.53 |

`--filter` 为 10 Hz，双手约延迟 23 ms。没有 `--collision` 就没有自碰撞保护。
加速度限制一直打开；头和夹爪保持启动时的值。每拍 5 ms。

## 准备

将整个 `wbc_alg/` 和 `scripts/tcp_ik/` 拷贝到机器人电脑，维持 `wbc_alg` 和 `scripts` 并排。另拷贝选用的 HDF5 episode。安装 `mujoco`、`daqp`、`numpy`、`scipy`、`h5py`；aarch64 尚未测试。在包含 `wbc_alg` 的文件夹运行指令，将 `EP` 设为选用的 episode。

```bash
ssh nvidia@6.6.7.100
source /etc/apex/apex_ros_env.sh
PY=~/Projects/openpi_tj_data_collector/Collector/collect_env/bin/python
export PYTHONPATH=~/tcp_ik_replay:$PYTHONPATH
cd ~/tcp_ik_replay
EP=raw_episode_000071.hdf5  # MoveParcelNew_20261027_2100
```

## 上机步骤（只有 WBC-QP）

前一步没通过就不要做下一步。

1. **Orin 空跑。** 不加 `--execute`，机器人不动。先运行测试，再把四种模式各空跑一次：

   ```bash
   $PY wbc_alg/test_realtime.py
   $PY wbc_alg/run_robot.py "$EP" --seconds 10 --speed 0.5
   $PY wbc_alg/run_robot.py "$EP" --seconds 10 --speed 0.5 --filter
   $PY wbc_alg/run_robot.py "$EP" --seconds 10 --speed 0.5 --collision
   $PY wbc_alg/run_robot.py "$EP" --seconds 10 --speed 0.5 --filter --collision
   ```

   通过条件是 missed ticks 为 0，最大单步时间小于 5 ms。若只有加 `--collision` 的空跑未通过，后续不加 `--collision`，并跳过第 5 步。

2. **量夹爪。** 记录型号、外部尺寸、从法兰面到指尖的长度，以及夹爪数值的单位。目前模型使用机器人 TCP 到指尖 169 mm；TCP 在法兰外 7 mm。

3. **真机，关闭自碰撞。** 使用双手保持距离的 `MoveParcelNew_20261027_2100` 的 `raw_episode_000071`。离线测试中，开关自碰撞的结果相同。不要从 `FlipMoveLeft_20261029_1520` 的 `raw_episode_000005` 开始，该轨迹的双手会接触。先将机器人移回 episode 的起始姿态，确认数据和机器人的姿态相符。接着让机器人进入可动状态（空跑不需要）：

   ```bash
   ros2 service call /tj/control/clear_fault std_srvs/srv/Trigger "{}"
   ros2 service call /tj/control/set_ready std_srvs/srv/Trigger "{}"
   ros2 service call /tj/control/set_mode marvin_msgs/srv/Int "{data: 3}"
   ```

   依次运行半速 5 秒、半速整段、全速整段。每次使用新的日志文件，并在提示时输入 `MOVE`。比较日志中的命令和反馈，查看延迟及关节差异：

   ```bash
   $PY wbc_alg/run_robot.py "$EP" --execute --log half5.npz --speed 0.5 --seconds 5 --filter
   $PY wbc_alg/run_robot.py "$EP" --execute --log half_all.npz --speed 0.5 --filter
   $PY wbc_alg/run_robot.py "$EP" --execute --log full_all.npz --speed 1.0 --filter
   ```

4. **测停止。** 半速运行时按一次 Ctrl+C，确认平稳停止。

5. **真机，打开自碰撞。** 只有第 1、2 步都通过才运行。先用相同 episode 加 `--filter --collision` 半速运行，再选一条双手缓慢靠近的 episode 半速运行。观察是否提早停止、抖动或有异响。每次使用新的日志文件。

## 停止行为

Ctrl+C、SIGTERM、目标逾时、电脑卡顿超过 20 ms 或求解器异常会规划减速至停止，再切回输入 0。反馈缺失或过期、跟踪误差过大、发送失败，或再次按 Ctrl+C，会立即停止发送并尝试切回输入 0。这些功能不能取代紧急停止按钮。

## 带回的数据

另开终端录制数据：

```bash
source /etc/apex/apex_ros_env.sh
ros2 bag record -o ~/tcp_ik_replay/bag_wbc \
  /tj/joint_states /tj/control/user/joint_cmd_A \
  /tj/control/user/joint_cmd_B /tj/control/user/joint_cmd_body
```

带回每次运行的 `--log` 文件、rosbag、视频，以及振动、异响和意外停止的记录，包含时间和原因。也带回使用的 commit hash（`git rev-parse --short HEAD`）、每次运行打印的最后一行、Orin 开关 `--collision` 时的单步时间，以及夹爪测量数据。

## 开碰撞要稳定 200 Hz：需改写成 C++

目前是 Python，只在 x86 PC 上验证过（i5-13400F，单核），每拍上限 5 ms。Orin 尚未测量。

| Python，x86 | 平均 ms | 最慢 ms | 超过 5 ms |
|---|---:|---:|---:|
| 不开碰撞 | 1.4 | 2.8 | 0% |
| 开碰撞，2 条录制轨迹 | 1.9 | 3.8 | 0% |
| 开碰撞，6 段快速且接近碰撞的动作 | 2.8 | 7.1 | 1～2% |

不开碰撞时，Python 在 x86 上足够。开碰撞时，Python 不能保证每拍都在 5 ms 内，要在真机上稳定使用，应改写成 C++。

超过 5 ms 的那些拍，平均 5.4 ms，其中 3.2 ms 是刹车检查（`solver.py` 的 `stop_safe`），所以先改这部分，再改 `collision.py` 的距离计算和整个控制循环。改写后用 `README.md` 的「验证」重跑，结果要和 Python 一致。
