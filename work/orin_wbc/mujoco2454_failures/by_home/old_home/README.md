# 旧 Home · 521 条失败录制

约 540 mm 起点，左 J1 为负、右 J1 为正。1,746 条中，363 条原解跟踪超限，357 条方案二 1× 模拟下发中断，两者重叠 199 条。三种原解都超限的 6 条全部在这一组。

[分包索引](index.csv) · [三种方法评分](scores.csv) · [超限区间](intervals.csv) · [模拟下发](publisher.csv) · [仅中断](interrupted.csv) · [分组规则与校验](../README.md)

| 下载 HDF5、评分和区间 | 条数 |
|---|---:|
| [OpenSmall / opensmall](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/by_home/old_home/old_open.zip) | 57 |
| [PickBig / PickSmall](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/by_home/old_home/old_pick_sizes.zip) | 145 |
| [Replace / ReplaceBig](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/by_home/old_home/old_replace.zip) | 137 |
| [其他任务，含 Flip、Pick / pick 和 ReplaceHandToHand](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/by_home/old_home/old_other.zip) | 182 |

模拟下发中断以速度或加速度限制（179 条）与逆解不可用（148 条）为主。建议先看 [原包中的 6 条共同超限样本](../../all_three.zip)，这 6 条已包含在上面的分包内。
