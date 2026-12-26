# EP71 真机轨迹与中断复核

[下载两条轨迹和六次运行的 ZIP](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/trajectories/EP71_trajectories.zip) · [总报告第 9 节](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/alg-wbc/docs/Gento_WBC-QP_C%2B%2B移植与Orin验证_20261226.md#9-flip-真机与方案五同轨迹对照) · [控制循环与退出条件](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/00edaa56255d2c4f24c1f148595b9eeb37eb192c/wbc_alg/cpp/loop.cpp#L50-L115)

**先看 Flip 正式播放约 6.06 秒处的左臂。** MoveFlipOneNewHome 的 469 帧录制在三次 WBC 试验中完全相同，17 轴输入与方案五保存的录制值逐帧一致。方案五两遍均发到终点，WBC 三次提前退出。两套程序的关节指令、发布节奏与退出条件有差异。

## 三次中断分别发生了什么

| 运行 | 最后成功发布 | 日志证据 |
|---|---:|---|
| [W1](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/alg-wbc/work/orin_wbc/flip71_live/data/flip71._wkk5mr8/live.csv.result.txt) | 1.644 s | 两次等待返回间隔 20.517 ms，超过 20 ms。控制器丢弃待发指令，已发指令的最大间隔为 14.308 ms。停顿来源未确定。 |
| [W2](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/alg-wbc/work/orin_wbc/flip71_live/W2_tracking.csv) | 6.064 s | 反馈无效或跟踪超限。已记录的左臂 J3 跟踪差峰值 9.801°。 |
| [W3](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/alg-wbc/work/orin_wbc/flip71_live/W3_tracking.csv) | 6.067 s | 同一退出信息。已记录的左臂 J5 跟踪差峰值 9.990°。 |

WBC 运行时把本拍反馈与**上一条已发指令**逐轴比较，角度上限为 10°，升降上限为 20 mm。W2、W3 最后发布的时刻只相差 3.6 ms。两次都在左臂快速运动时接近角度上限，优先排查动态跟踪滞后和反馈更新。三次摘要均为 `qp_fail=0/0`、`col_stop=0`。

检查先于发布和写日志，触发退出的那一拍没有保存。现有数据无法确认具体触发轴，也无法排除无效反馈。下一次应在抛出异常前记录触发项、轴名、上一条指令、反馈值、时间戳及反馈年龄。

![Parcel 横移与 Flip W2、W3 退出前的逐拍跟踪差](../../../docs/figures/gento-wbc-ep71-feedback.svg)

## 方案五为什么能发完

历史方案五没有使用本次 WBC 相同的逐轴退出条件。为了看清两套程序在同一段动作中的表现，选取 **5.85–6.05 s**，将指令与反馈分别线性插值至每 10 ms 一个点，计算同一时刻两者的绝对角度差。下表为 21 个采样点中的最大值，未作时移补偿。

| 运行 | 左 J3 | 左 J5 |
|---|---:|---:|
| WBC W2 | 9.42° | 8.36° |
| WBC W3 | 8.70° | 9.34° |
| 方案五 A | 10.35° | 7.41° |
| 方案五 B | 10.08° | 7.20° |

方案五也出现了约 10° 的左 J3 偏差。能发完只能说明指令到达末帧。这里采用同步插值，两套日志的时钟来源也不同，不能用这些数值判定任一程序实际触发了保护。可在 [flip_window.csv](https://github.com/HengdongTech/tianji_gento_skye_sdk/blob/alg-wbc/work/orin_wbc/trajectories/flip_window.csv) 查看每个时刻的指令、反馈和绝对差。复核 WBC 逐拍检查请用 ZIP 中的 `tracking.csv` 和 `live.csv`。

## 下载包内容

两条录制都编号为 71，任务不同。MoveParcelNew 仅作 WBC 一倍速完成案例，正式段平均发布 199.26 Hz，计时未达标。MoveFlipOneNewHome 才是和方案五比较的输入。

| 路径 | 内容 |
|---|---|
| `input/MoveParcelNew_raw_episode_000071.hdf5` | 原始 1,664 帧状态，含准备段 |
| `input/MoveParcelNew_ep71_aligned.hdf5` | 从原始 `states[497]` 开始的 1,167 帧，约 11.755 s |
| `input/episode_MoveFlipOneNewHome_ep71_recorded.hdf5` | 两套方案共用的 Flip 录制，469 帧，15.600 s |
| `Parcel_WBC/` | 正式段 2,346 条指令、1,168 条新反馈 |
| `Flip_W1/`、`Flip_W2/`、`Flip_W3/` | 正式段分别有 321 / 1,207 / 1,208 条指令，162 / 603 / 601 条新反馈。均截至最后成功发布 |
| `Flip_V5A/`、`Flip_V5B/` | 从[方案五 ROS bag](https://github.com/HengdongTech/tianji_gento_skye_sdk/tree/alg-wbc/Gento全身逆解真机轨迹_20261221/02_方案五/bag_wbrt_sdk_1)提取，两遍各 3,277 条指令，1,533 / 1,531 条反馈 |

每次运行的 `command.csv` 和 `feedback.csv` 均按秒、升降（m）、腰部 pitch / yaw（rad）、左臂 J1–J7 和右臂 J1–J7（rad）排列。头部和夹爪没有纳入这两张表。**按时间对齐，切勿按行号配对。** 这些表供离线分析，未补齐中断后的动作。

- WBC 以正式段第一拍的 `time_s` 为零点，指令用发布返回的 `sent_s`，反馈用每个新 `stamp_ns` 首次被观察到的 `time_s`。每次还保留含准备段和重复反馈的 `live.csv` 以及退出摘要 `result.txt`。Flip 的 `tracking.csv` 中 `guard` 是已通过检查的偏差，`if_reused` 为假设下一拍反馈不变时的计算值。
- 方案五按 ROS 消息头时间戳合并躯干和双臂的命令。每遍取最后 3,277 条，以第一条为零点，保留这段时间内的关节反馈。发布值包含关键帧插值和限步处理。

解压后运行 `sha256sum -c SHA256SUMS` 可核对包内文件。在仓库根目录用 Python 3.10+ 和项目依赖 NumPy、h5py、MuJoCo 运行 `python -B work/orin_wbc/trajectories/export.py` 可从已有文件重新生成 ZIP 和对照表。脚本全程离线。
