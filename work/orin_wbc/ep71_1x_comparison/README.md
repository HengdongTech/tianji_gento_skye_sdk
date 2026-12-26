# EP71 全速实测与对照

[交互报告](report.html) · [五页 PDF](output/pdf/EP71_WBC_vs_V5.pdf) · [本次退出摘要](data/trial._q14jw69/live.csv.result.txt)

这次真机用 MoveParcelNew 71。方案五真机历史为 MoveFlipOneNewHome 71，不把它当作同任务实验。全部复算在本机读取已有日志，没有连接 ROS。报告对应已归档的这一轮数据和源文件，更换输入后需重新检查文字和图中标注。

## 复核

在当前 alg-wbc 工作区根目录，使用已有的 Python 虚拟环境和本机 SDK，即可复算下列指标。

```bash
D=work/orin_wbc/ep71_1x_comparison
sha256sum --check "$D/sources.sha256"
.venv/bin/python -B "$D/analyze.py"
.venv/bin/python -B "$D/paired/compare.py"
.venv/bin/python -B "$D/paired/keyframes.py" > "$D/paired/keyframes.json"
.venv/bin/python -B "$D/render.py"
```

- [metrics.json](metrics.json) 含 WBC 及两遍方案五的统计。[WBC.csv](WBC.csv)、[V5a.csv](V5a.csv)、[V5b.csv](V5b.csv) 按不同反馈帧统计。时间单位 s，角度用度，位置用 mm。输入来自 [本地记录](data/)、[方案五 ROS bag](../../../Gento全身逆解真机轨迹_20261221/02_方案五/bag_wbrt_sdk_1/) 和 [WBC 模型](../../../wbc_alg/urdf/Gento_Skye_wbc.urdf)。
- [tracking.csv](tracking.csv) 按正式播放 2,346 个循环统计。time_s 为该拍读反馈后、求解前相对正式段开始的时间。send_gap_ms 为本拍与上一拍发送完成时刻的间隔，第一行跨入正式段，不计入段内统计。[events.csv](events.csv) 收集全程求解耗时 ≥5 ms、等待前迟到 >5 ms、等待结束迟到 ≥5 ms 或发布间隔 ≥10 ms 的并集，行号从 0 起，正式段前的相对时间为负数。
- [right.csv](right.csv) 列出右手 Y 分量和两手间距。时移为前后曲线最佳平移，对齐绝不修改原始值。拟合在 0–350 ms 固定范围与公共重叠区间，另用前半段拟合、后半段检验。均方根为三维误差范数的 RMS。常规分位数线性插值，终端单步 P99 按 C++ 的向下取整索引单列。
- [clip_a.csv](clip_a.csv) 与 [clip_b.csv](clip_b.csv) 比较方案五关键帧解与实际发布值。NPZ 与第二遍匹配最好，第一遍重建误差在报告中单列。
- [paired/paired.json](paired/paired.json) 和 [逐拍数据](paired/paired.csv) 记录同一滤波目标下的运动学对照，关节位置原值用 m 和 rad。[keyframes.json](paired/keyframes.json) 为模拟旧版 30 Hz 关键帧与限步的数值对照。两者均未测量方案五执行本次任务的物理反馈。
