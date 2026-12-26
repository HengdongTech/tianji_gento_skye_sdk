# MoveFlipOneNewHome 71 同轨迹真机复核

[交互图](report.html) · [三页 PDF](output/pdf/Flip71_WBC_vs_V5.pdf) · [前两次统计](findings.json) · [第三次补充统计](W3_findings.json) · [固定步长复算](fixed_flip.json)

第三次 W3 为 [flip71.uvpbf_ha](data/flip71.uvpbf_ha/live.csv.result.txt)，最后一条发布距正式开始 6.067 s，同样提前退出。[逐拍记录](W3_tracking.csv) 中左 J5 的已通过检查峰值为 9.990°。第三次不在原两次实验的 HTML 和 PDF 中。

- W1 对应 [flip71._wkk5mr8](data/flip71._wkk5mr8/live.csv.result.txt)，W2 对应 [flip71.gzkszmz8](data/flip71.gzkszmz8/live.csv.result.txt)。均为 1 倍速，均提前退出。文件名中没有轨迹编号的 WBC_common.csv 使用 W2。
- W1_tracking.csv 和 [W2_tracking.csv](W2_tracking.csv) 按正式段控制周期统计，prev 为上一条已发指令，guard 为本次已通过检查的绝对差。if_reused 只表示下一拍若反馈不变可能出现的差值。row 从源 CSV 数据行 0 起。触发保护的周期不在原始 CSV 中。
- W1_timing.csv 和 W2_timing.csv 记录等待前迟到大于 5 ms、等待结束迟到至少 5 ms、求解至少 5 ms 或发布间隔至少 10 ms 的已保存行。负的相对时间对应正式段前。
- WBC_common.csv、V5A_common.csv、V5B_common.csv 使用 0.02–6.05 s。early_* 使用四组共有的 0.02–1.62 s。V5 由 [历史 bag](../../../Gento全身逆解真机轨迹_20261221/02_方案五/bag_wbrt_sdk_1/) 重新解析，按每遍最后 3,277 条三路同时间戳命令切分，另外核对关键帧和旧的 NPZ。
- WBC 指令按发布返回时刻对齐，反馈按不同时间戳的首个读到时刻对齐。方案五按各消息时间戳。每 10 ms 线性插值关节后经同一模型计算双手 TCP，录制参考使用位置线性插值和姿态球面插值。时移在 0–350 ms 公共重叠区间按 1 ms 网格最小化位置均方差，仅用于诊断。
- 所有时间单位 s，角度 °，距离 mm，除非列名另有说明。模型间距非物理量测，截断上限 300 mm。不根据退出前最后一拍推定机器人停稳姿态。

在项目根目录按以下命令复核已有数据。脚本复用上一轮目录中的运动学与 bag 读取函数，未调用真机控制程序。末行脚本会单独核对第三次的输入、退出摘要和 CSV。

```bash
D=work/orin_wbc/flip71_live
sha256sum --check "$D/sources.sha256"
.venv/bin/python -B "$D/diagnose.py"
.venv/bin/python -B "$D/report.py"
.venv/bin/python -B "$D/supplement.py"
```
