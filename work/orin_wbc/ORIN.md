# Orin 上的 WBC-QP 早期 Python 验证

本页保存移植前的 Python 排查过程。命令基于当时的独立部署和[实验补丁](alg-wbc-orin.patch)。当前 C++ 版本及运动实测见[总报告](../../docs/Gento_WBC-QP_C++移植与Orin验证_20261226.md)。

本地修改基于 alg-wbc 22701ff。请在 ~/Projects/tcp_ik_replay 根目录运行。wbc_22701ff 下的 wbc_alg 和 scripts 是旧版链接，旧 dry_run.sh、check_start.py 和 START.md 不适用于新版。只从该目录取数据和依赖环境。

## 无运动的检查

```bash
cd ~/Projects/tcp_ik_replay
source wbc_22701ff/env.sh
export PYTHONPATH="$PWD/scripts/tcp_ik:$PYTHONPATH"
EP="$PWD/wbc_22701ff/$EP"
"$PY" wbc_alg/test_joint_only.py
"$PY" wbc_alg/check_start.py "$EP" --live
"$PY" wbc_alg/test_realtime.py
"$PY" wbc_alg/bench_orin.py "$EP"
```

test_joint_only.py 使用 ROS 消息类型，模拟所有通信。check_start.py --live 仅订阅 /tj/joint_states，打印一次姿态快照。bench_orin.py 仅使用模拟反馈，固定半速、10 秒、10 Hz 滤波。每次在数据旁的 timing.* 中输出 dry.npz 和 steps.csv，失速、漏拍或单步 >= 5 ms 均返回非零。可另加 --collision 测量自碰撞版本。每拍经过时间包含调度等待，thread_cpu_ms 仅计当前线程 CPU。检查日志间隔和结束原因，单看 missed ticks 不足以确认实时性。基准未覆盖 ROS 收发、硬件响应和制动。

## 夹爪

此工作树的 wbc_alg/run_robot.py 固定禁用夹爪通信，不创建任何夹爪订阅或发布器。21 维真机日志保留索引 7 和 15，填零占位，gripper_io 为 false。零值不代表真实开度。其他程序沿用原有默认行为。关节名称、时序、跟踪、运动限制和夹爪碰撞几何保留。不要假设其他控制源或硬件在切换模式时也会保持夹爪。

## 当前不满足真机运动条件

PC 用固定 5 ms 步长回放 MoveParcelNew 71 半速滤波，6,708 拍 17 轴与旧版逐项一致。完整回归仍缺外部数据。Orin 绑 CPU 5 的三次半速滤波空跑平均 2.108、2.059、2.080 ms，最慢 13.998、6.981、7.059 ms，见 wbc_22701ff/bench.RarjJcLO。开启自碰撞实测最慢 9.390 ms。分离 CPU 时间的复测出现超过 20 ms 的循环停顿。系统为 RT 内核，未更改调度权限、优先级、系统功耗或其他机器人进程。应在维护窗口由现场人员评估控制线程专用核、IRQ 分配、CPU 频率及优先级，再在正常负载下重复压测。不能通过放宽 5 ms 或停顿阈值使测试通过。

Orin 的 MuJoCo 3.8.1 跑 test_collision.py 未通过（164/200，36 次特征切换），静止姿态 200 帧最低间距报告 0 mm；PC MuJoCo 4.2.0 处理相同快照最低约 46.21 mm。快照在 wbc_22701ff/opt.ZXW9yGQR/snapshots.npy。未确定原因，不将任一数值当作现场实际间距。需在匹配库和硬件上复核，未关闭或调低几何保护。不要进入运动阶段。
