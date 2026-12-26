# 000049 的 WBC-QP 与方案五对照

**两种方法均完成计算。按作者的逐步跟踪标准，开启 10 Hz 滤波后，方案五超限 167 步，WBC-QP 开启自碰撞约束后超限 47 步，减少 71.9%。** WBC-QP 没有复现方案五的大幅关节跳变，双手靠近时仍有一段误差超限。

原始文件为 `MoveFlipParcelHandToHand_20261103_1045/raw_episode_000049.hdf5`。从最接近首条动作时间戳的实测第 480 帧开始，用原始关节初始化，保留至最后一帧。共 2,526 帧、26.104 秒，1 倍速。以下均为 PC 离线 MuJoCo 结果，未连接真机。

## 作者原版的同频对照

使用 `22701ff` 的 [run.py](../wbc_alg/run.py) 和 [作者比较标准](../wbc_alg/comparison.md)。两种方法使用同一模型和 200 Hz 双手参考，共 5,221 步。任一手对算法收到的目标有位置误差大于 1 mm 或姿态误差大于 0.5°，就计该步失败。滤波时比较滤波后目标。手臂单步数值取限速发送前的关节解。方案五为原版，无 570 mm 扩展。

|方法|滤波|超限步数|最大位置误差|最大姿态误差|最大臂单步|超过关节加速度限制的步数|
|---|---|---:|---:|---:|---:|---:|
|方案五|10 Hz|167|24.196 mm|3.038°|58.728°|477|
|WBC-QP 开避碰|10 Hz|47|1.638 mm|1.031°|0.701°|0|
|方案五|关|167|24.214 mm|3.018°|58.834°|1,209|
|WBC-QP 开避碰|关|88|4.211 mm|0.812°|0.720°|0|

两组 10 Hz 对照中，方案五超限时间为 17.880–18.710 秒，WBC-QP 为 17.970–18.200 秒。WBC-QP 两层 QP 求解失败计数均为 0，自碰撞相关约束活跃 77 步，触发 4 次保护性制动，随后继续回放。滤波后 WBC-QP 对原始未滤波轨迹的最大位置误差为 11.24 mm，估计滤波延迟为 20 ms。

![交接附近的误差和最小间距](WBC49.png)

18.105 秒时 WBC-QP 手部模型最小间距 4.926 mm，略低于 5 mm 参考值。保持 10 Hz 滤波，仅在离线诊断中去掉自碰撞约束，超限降至 0 步，手部模型出现 5 步负间距，最小 −0.048 mm。该对照说明此处避碰约束影响跟踪精度。模型间距不能直接判定实际接触。

## C++ 回放和伺服仿真

C++ `wbc_replay --fixed --speed 1 --filter --collision` 以 30 Hz 输入、200 Hz 控制，求解完整轨迹。按同拍关节指令正解对当拍滤波目标计分，正式播放前 26.104 秒内超限 49 步。第一层 QP 失败 0 次，第二层在 1.850 秒同一拍的两次求解失败，沿用第一层解。保护性制动发生在 18.145、18.155、18.160、18.165 秒。逐拍重放日志目标得到与 C++ 回放一致的关节指令。改用 200 Hz 输入、10 Hz 滤波及避碰时，超限 47 步，与作者原版数量一致。

上次方案五统计的 76 帧是原始采样下退回躯干仍无解的帧数。本次按原采样复跑，原始第 2,204–2,279 帧及 57.27° 单步跳变均复现。200 Hz 统一评测的时间网格和失败判据均有变化。

以下为原始 2,526 个时刻的跟踪误差。对两种方法分别应用相同的 Apex 位置伺服模型、1 ms 积分和延迟标定。目标为原始 SDK 双手轨迹，逐帧取左右手较大位置误差。WBC-QP 采用 C++ 30 Hz 输入、10 Hz 滤波及避碰，方案五沿用原始反馈频率和限速插值。输入周期和滤波会影响跟踪延迟。

|方案|伺服 P95|伺服峰值|加延迟 P95|加延迟峰值|
|---|---:|---:|---:|---:|
|方案五|15.65 mm|112.63 mm|69.73 mm|165.54 mm|
|WBC-QP|33.79 mm|43.95 mm|87.18 mm|115.82 mm|

WBC-QP 降低了峰值，但在这套输入配置下 P95 变大。伺服与延迟是离线估计，未模拟抓取、物体接触或实际调度。

[200 Hz 超限区间](WBC49_200Hz.csv) · [C++ 事件](WBC49_events.csv) · [跟踪汇总](WBC49_summary.csv) · [逐帧明细](WBC49_frames.csv)

## 复现

项目根目录下将 EP 设为上述 HDF5 原文件。使用已有 PC 构建和 Apex 标定。下列命令均为离线计算。C++ 汇总中的 full 表示 30 Hz 输入和 10 Hz 滤波，direct 为 200 Hz 输入无滤波，fastfilter 为 200 Hz 输入和 10 Hz 滤波，nofilter 为 30 Hz 输入无滤波。四组均开启自碰撞约束。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
B="$PWD/wbc_alg/cpp/build"
.venv/bin/python sim/compare_wbc49.py "$EP" > sim/out/apex/wbc49_run.log
D=$(head -1 sim/out/apex/wbc49_run.log)
for method in scheme5 wbc-qp; do
  options=()
  if [[ $method == wbc-qp ]]; then options=(--collision); fi
  for hz in 0 10; do
    "$B/.venv/bin/python" wbc_alg/run.py regression --method "$method" --filter "$hz" --tag "f$hz" --hz 200 --jobs 1 --data "$D/aligned.hdf5" --out "$D/author" "${options[@]}"
  done
done
"$B/.venv/bin/python" wbc_alg/run.py regression --method wbc-qp --filter 10 --tag diag --hz 200 --jobs 1 --data "$D/aligned.hdf5" --out "$D/author"
.venv/bin/python sim/score_wbc49.py "$D" "$D/author"
```
