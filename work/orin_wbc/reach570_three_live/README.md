# Gento 两种方法的 Orin 实测与调参数据 · 2026-12-26

[方案一 WBC-QP 总报告](../../../docs/Gento_WBC-QP_C++移植与Orin验证_20261226.md) · [方案二 Reach570 总报告](../../../docs/Gento_Reach570_方案二移植与Orin验证_20261226.md) · [真机复盘与 Home 对照 PDF](../../../docs/Reach570_Three_Live.pdf) · [2,454 条 MuJoCo 对照](../../../docs/MuJoCo2454/README.md) · [方案二代码与构建](../../../wbc_alg/cpp/reach570/README.md)

**建议先看 000049。** 离线关掉 570 mm 投影后，录制 17.86 s 的右臂 J2 无合法候选。开启投影的真机回放走完了，但正式段 25.019 s 的右 J7 跟踪差到了 9.806°。这两个时刻分别使用录制时间和实际播放时间，对应两个不同问题。

## 直接取数据

- **按 Home 查看离线失败样本**　[旧 Home 约 540 mm · 521 条](../mujoco2454_failures/by_home/old_home/README.md) · [新 Home 约 660 mm · 321 条](../mujoco2454_failures/by_home/new_home/README.md) · [分组依据及起点差异](../mujoco2454_failures/by_home/README.md)。本页三次真机测试均属新 Home。

- [下载三次一倍速真机数据 ZIP](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/reach570_three_live/reach570-live-1x.zip)（三份 HDF5、全部 IK、指令和反馈、摘要、评分、关键片段与 PDF） · [ZIP 校验值](zip.sha256)
- [下载三个方法共同超限的 6 条输入](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/all_three.zip) · [842 条失败或中断录制及索引](../mujoco2454_failures/README.md)
- [方案一和历史方案五的 EP71 同源数据](../trajectories/README.md) · [Flip71 真机对照](../../../docs/Reach570_Flip71_Live.md) · [三条逐项复盘](../../../docs/Reach570_Three_Live.md)

| 1× 真机录制 | 输入 | 完整日志 | 逐拍简表 | 建议重点看 |
|---|---|---|---|---|
| MoveFlipOneNewHome 71 | [469 帧 action](logs/data/episode_MoveFlipOneNewHome_ep71_recorded.hdf5) | [Flip71](logs/online_logs/flip71-1x.ezENY2XX) | [CSV](flip71.csv) | 7.40 s 附近的进度差。历史原五完成两次，方案一三次均提前退出 |
| MoveFlipParcelHandToHand 49 | [2,526 帧 states](logs/data/raw_episode_000049.hdf5) | [000049](logs/online_logs/000049-1x.8OLLJbpu) | [CSV](000049.csv) | [右 J7 连续复用反馈时间戳以及恢复的 7 拍](000049_J7.csv) |
| 同批第 1 条 | [1,761 帧 states](logs/data/raw_episode_000001.hdf5) | [000001](logs/online_logs/000001-1x.gCZb7Itv) | [CSV](000001.csv) | 18.340 s 左臂 L5 与躯干 torso2 的反馈模型距离 20.577 mm |

三条均为 `--execute speed=1 reason=completed`，每条只计一次，夹爪 I/O 关闭。另有 [Flip71 预解低速对照](../reach570_flip71_1x/data/logs/flip71.OigoYXxs) 和 [Orin 模拟时钟摘要](orin_clock/summaries.txt)，请分开统计。

## 怎样核对

- [metrics.json](metrics.json) 记录每条的 `timing`、`scores`、`guard`、`compare` 和 `final`。[projection.json](projection.json) 给出投影开关复算，[clearance-orin.json](clearance-orin.json) 给出 Orin 模型最近几何体、时刻和最小距离。
- 每个日志目录的 `ik.csv` 是在线求解结果，含原解、修正后的关节和滤波目标。`sent.csv` 为指令和发送前读取的反馈，`result.txt` 为退出摘要。17 轴依次为升降（米）、pitch、yaw、左 J1–J7、右 J1–J7（角度列为弧度）。`feedback_ns` 应当按 64 位整数或文本读取。反馈跟踪比较本拍反馈与**上一拍**指令。
- 正式段取 `phase=2`。简表以首拍为零点，`input_s` 为录制输入进度，`path_s` 为下发路径进度，`new_feedback=0` 表示时间戳没有更新。反馈 TCP 由关节正解得到。模型间距不含外部障碍。
- 从此目录运行 `sha256sum -c sources.sha256` 核对 12 份输入和原始日志。用 [analyze_live.py](analyze_live.py) 和 [projection.py](projection.py) 离线重算。两者会在脚本所在目录写出结果，建议在独立副本复核。[clearance.py](clearance.py) 另需对应版本的模型和配对表。[PC 模拟验证与故障注入输出](pc_checks/clean-build.txt) 可独立于 Orin 查看。
