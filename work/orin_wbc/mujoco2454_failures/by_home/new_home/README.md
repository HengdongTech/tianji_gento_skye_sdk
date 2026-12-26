# 新 Home · 321 条失败录制

[下载 321 条 HDF5、评分和区间](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/by_home/new_home/new_home.zip)

约 660 mm 起点，左 J1 为正、右 J1 为负。708 条中，216 条原解跟踪超限，160 条方案二 1× 模拟下发中断，两者重叠 55 条。方案二 200 Hz 原解全部通过末端跟踪检查，下发中断里有 113 条为局部限速积压。

[索引](index.csv) · [三种方法评分](scores.csv) · [超限区间](intervals.csv) · [模拟下发](publisher.csv) · [仅中断](interrupted.csv) · [分组规则与校验](../README.md)

原严格匹配 702 条中有 316 条入包。另有 6 条属于新 Home 姿态但未通过严格起点筛选，其中 5 条入包，见 [偏移清单](../new_home_offsets.csv)。若只分析严格匹配子集，筛选 `new_home_match=1`。

原方案五唯一跟踪超限的 000049 位于 MoveFlipParcelHandToHand_20261103_1045。该条开启 570 mm 投影的方案二已完成一倍速真机测试，详见 [原始日志与复盘](../../../reach570_three_live/README.md)。
