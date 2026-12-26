# Gento 方案一 WBC-QP 验证材料

[测试总报告](../../docs/Gento_WBC-QP_C++移植与Orin验证_20261226.md) · [C++ 源码与构建](../../wbc_alg/cpp/README.md) · [MuJoCo 702 条对照](../../docs/Home702_four.md)

| 内容 | 证据与复核方法 |
|---|---|
| C++ 与 Python 一致性 | [首轮完整 Parcel 记录](cpp_results/pc_check2.log) 使用 1,664 帧。用本次发布的 [1,167 帧对齐样本](ep71_1x_comparison/data/trial._q14jw69/episode71_aligned.hdf5) 重新构建的 [PC 对照日志](cpp_results/pc_aligned_check.log) 包含 5,558 个固定时钟回放拍和 57,325 步压力及随机动作。两次强扰动测试中 C++ 均比 Python 多一次二级 QP 回退 |
| Orin 计时 | [初版四模式](cpp_results/orin.log) · [半速整段迟到明细](cpp_results/full.ioxAkU5Y/events.csv) · [六组压力动作](cpp_results/orin_stress.log)。早期日志字段对应关系见[计时说明](../../wbc_alg/cpp/VALIDATION.md) |
| Parcel 71 真机 | [1× 完成，计时未达标](ep71_1x_comparison/README.md) · [PDF](ep71_1x_comparison/output/pdf/EP71_WBC_vs_V5.pdf)。报告中历史方案五采用另一条轨迹，同轨迹对照请看 Flip |
| Flip 71 真机 | [前两次 PDF](flip71_live/output/pdf/Flip71_WBC_vs_V5.pdf) · [第三次数据](flip71_live/W3_findings.json) · [复算脚本说明](flip71_live/README.md)。三次均提前退出。第二、三次约在正式段 6.06 s 报反馈无效或关节跟踪超限，触发拍未记入 CSV |

EP71 目录包含复算所需的关节数值样本、时戳、命令、反馈和退出摘要。报告里的 TCP 由模型正解计算。HTML 图表需下载后在本地打开。批量回归仅提供结果和脚本，重新跑全批需要另外提供原始采集数据。

[Python 实验补丁](alg-wbc-orin.patch)、[排查记录](ORIN.md) 和 [计时工具](timing_report.py) 对应移植前的独立实验，补丁以 22701ff 为基线，未应用到本分支源码。编译或复核 C++ 时直接使用仓库中的 Python 参考实现。
