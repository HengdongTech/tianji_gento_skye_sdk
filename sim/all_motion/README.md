# 三方案离线回归

[报告](../../docs/MuJoCo2454/README.md) · [交互筛选](../../docs/MuJoCo2454/index.html)

本次按 `docs/IK_Home_screen.csv` 的 2,454 个相对文件名取并集。原 702 条为 `aligned_match=True`，新增组取补集。每条从与首动作时间戳最近的反馈开始，最大允许偏差 20 ms。保留后续全部实测关节帧。不同任务下的同一 EP 编号分别计数。

## 两个测试问题

1. 相同目标下的原始关节解能否跟上双手。使用原作者 22701ff 的 `Robot`、`TargetFilter` 和 `Scheme5`，将时间网格固定为半开区间 `[0, t_last)`、步长 5 ms。给三个方案完全相同的目标和起点。方案一使用本地 C++ `Solver::step`，含避碰。方案五与方案二原解的唯一区别是是否投影至 570 mm 肩腕距离。三个方案均以 MuJoCo 做正解和逐拍碰撞距离检查。所有条目均评到末帧，逆解失败时保留算法本身的回退逻辑。
2. 最新方案二在 1× 指令处理后能否完成。按 `online_reach570.py` 的步长 4 单独求解，所有 5 ms 目标均进入滤波，IK 每 20 ms 更新一次。离线适配器使用录制起点作种子，头部置零，模拟反馈直接跟随已发指令。复用 `reach_online.cpp` 的 `run()`、`Fake`、校验和刹停逻辑。按 `report_online.py` 比较输入时刻和路径进度。批量程序先保存 SDK 解，按请求顺序供给，不模拟进程等待或真实电机。该适配仅在离线程序中扩展输入范围，不改变真机启动器。

## 复核范围

[按 Home 分组的失败输入](../../work/orin_wbc/mujoco2454_failures/by_home/README.md) 按首动作对应的反馈升降和双臂 J1、J3 方向判定。脚本中的批次变量 `OLD`、`NEW` 分别指原 702 条、补测 1,752 条。查 Home 请使用 [home_points.csv](../../docs/MuJoCo2454/home_points.csv) 的 `home` 字段。

在仓库根目录运行 `python3 -B sim/all_motion/home_groups.py --pack` 可从已有失败包、起点表和各条评分重新分包，无需原始录制库。若有全量对齐输入，可使用装有 h5py 与 NumPy 的 Python，另加 `--measure sim/out/all_motion/input` 逐条核对数据哈希并重建起点表。

已发布的 CSV 足以复核每条轨迹及退出计数。[失败样本包](../../work/orin_wbc/mujoco2454_failures/README.md) 提供 842 条对齐输入，另有 [三条真机实测输入](../../work/orin_wbc/reach570_three_live/logs/data)。重新执行全量回归还需原始录制库、旧批缓存和本机 SDK 环境。本次没有分发整个录制库和中间缓存。

## 在已准备好的本机重建

仓库根目录使用 `wbc_alg/cpp/build/.venv`（Python 3.12、MuJoCo 4.2.0、DAQP 0.12.1、NumPy 2.5.5、SciPy 1.18.1、h5py 3.16.0）。依赖已编译的非 ROS `libskye.a`、`libdaqp.a`、对应的 `models/`、[上次 702 条运行](../../docs/Home702_four.md) 的 `sim/out/apex/home702/{ref,input,manifest.json,scheme5,reach570/verified.json,reach570/regression_reach}` 和本机记录目录。使用 [独立构建](../../wbc_alg/cpp/reach570/README.md) 的集成源码构建库。21:59 的源码快照由 `prepare.sh` 在临时目录的 `frozen/` 下还原，校验和见 [frozen.sha256](frozen.sha256)。批处理对每条轨迹独立保存中间结果，可按原配置续算。重新编译或更换算法时请使用独立的输出目录，避免旧缓存被当作新结果。

```bash
set -e
PY="$PWD/wbc_alg/cpp/build/.venv/bin/python"
D="$PWD/sim/out/all_motion"
: "${DATA:?请先将 DATA 设为 record_data 目录的绝对路径}"
if [[ ! -d "$D/frozen" ]]; then
  R=$(bash wbc_alg/cpp/reach570/prepare.sh)
  mkdir -p "$D"
  cp -r "$R/frozen" "$D/frozen"
fi
mkdir -p "$D"/{targets,v5,r570,r50,metrics,stream_results}
(cd "$D/frozen" && sha256sum -c --quiet sources.sha256)
"$PY" -B sim/all_motion/prepare.py "$DATA"
bash sim/all_motion/build.sh
"$PY" -B sim/all_motion/solve_batch.py v5 r570 r50 --workers 18
"$PY" -B sim/all_motion/evaluate.py score stream --workers 8
"$PY" -B sim/all_motion/check_reference.py
"$PY" -B sim/all_motion/summarize.py
"$PY" -B sim/all_motion/report.py
"$PY" -B sim/all_motion/view.py
```

实际运行时求解与评分并行，评分程序使用 `--follow` 读取完成的条目。单独按上述顺序执行即可。模拟下发对照可运行 `check_stream.py`，文件头给出两组已有 Flip71 日志的路径。所有脚本仅读写文件或运行本机数值程序，未连接 ROS。

## 输出字段

- `summary.csv` 按批次、数据集及方法汇总。`dataset=*` 为该批总计。`qp` 为方案一开避碰，`v5` 为原方案五，`r570` 为方案二的 200 Hz 原解。`all_three_clear` 同时要求跟踪达标、模型无重叠、加速度无超限。
- `episodes.csv` 每个文件、方法各一行。`start` 是原文件起始帧索引，时间从该处归零。`max_mm/max_deg` 相对滤波目标，`max_raw_*` 相对未滤波参考。`overlap_steps` 为身体或手部负间距步数，`below_20_5_steps` 为身体低于 20 mm 或手部低于 5 mm 的步数。`level1_or_ik/level2_or_timeout` 分别为 WBC 的两层求解失败计数，或 SDK 方法的逆解失败及躯干求解超时计数。`stop` 是 WBC 内部制动计数。
- `intervals.csv` 把跟踪超限步合并为连续区间。步号从 0 开始，区间两端均包含。各区间超限步数合计与逐条结果一致。
- `publisher.csv` 每条一倍速模拟一行。`ok` 为控制器完成标记。`requested/accepted` 是目标与已接收关键帧数，`sent` 含接近、保持及收尾。`matched/over` 是路径进度对齐后的已覆盖及超限点数，`input_*` 对应未补偿进度差的结果。中断时只评已经走过的区间。无覆盖时峰值字段的 0 是占位值。首个异常解索引由 `ik_failure_index` 给出，实际退出原因看 `reason`。`remaining_grid_steps` 为最后一个 50 Hz 关键帧之后剩余的 5 ms 网格步数。
- `sim/out/all_motion/metrics/*.npz` 中三个方法的逐拍数组按列存储左手 mm/°、右手 mm/°、对未滤波参考的同四列、身体和手部最小间距（m，截断到 0.3 m）。另存各方法 17 轴速度和计数器，`qp_q` 为方案一关节解。新数据的其余关节解保存在 `v5/`、`r570/` 和 `r50/`。
