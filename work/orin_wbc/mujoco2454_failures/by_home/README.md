# 失败轨迹按旧 Home、新 Home 分组

[旧 Home · 521 条](old_home/README.md) · [新 Home · 321 条](new_home/README.md) · [全量起点表](../../../../docs/MuJoCo2454/home_points.csv) · [汇总 CSV](summary.csv) · [校验值](SHA256SUMS)

**842 条录制逐条按首个动作对应的实测姿态归组。** 分组沿用原有失败条件，三种方法任一原解跟踪超限，或方案二 1× 模拟下发中断。这里统计的是离线回归，不能当作 842 次真机故障。

| 录制类型 | 总数 | 方案一超限 | 原五超限 | 方案二原解超限 | 任一原解超限 | 模拟中断 | 两类重叠 | 去重后入包 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 旧 Home | 1,746 | 191 | 182 | 160 | 363 | 357 | 199 | **521** |
| 新 Home | 708 | 216 | 1 | 0 | 216 | 160 | 55 | **321** |
| 全量 | 2,454 | 407 | 183 | 160 | 579 | 517 | 254 | **842** |

## 从哪里下载

每个包可独立解压。旧 Home 分四包，每条只收录一次。新 Home 一包包含全部 321 条。

| 录制组 | 数据及直接下载链接 | 条数 |
|---|---|---:|
| 新 Home | [全部任务](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/by_home/new_home/new_home.zip) | 321 |
| 旧 Home | [OpenSmall / opensmall](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/by_home/old_home/old_open.zip) | 57 |
| 旧 Home | [PickBig / PickSmall](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/by_home/old_home/old_pick_sizes.zip) | 145 |
| 旧 Home | [Replace / ReplaceBig](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/by_home/old_home/old_replace.zip) | 137 |
| 旧 Home | [其他任务，含 Flip、Pick / pick 和 ReplaceHandToHand](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/by_home/old_home/old_other.zip) | 182 |

## Home 的区别

| 首个动作对应的关节反馈 | 旧 Home | 新 Home |
|---|---:|---:|
| 数据集 | 31 | 9 |
| 升降中位数 | 540.0 mm | 660.0 mm |
| 实际升降范围 | 522.3 至 544.6 mm | 648.1 至 660.0 mm |
| 左 / 右 J1 中位数 | −66.42° / +66.39° | +89.83° / −89.87° |
| 左 / 右 J3 中位数 | +64.92° / −64.84° | −67.49° / +67.69° |
| 左 / 右 J5 中位数 | −92.36° / +92.29° | −24.34° / +24.27° |

分组反映录制时采用的起始姿态。新 Home 升降约高 120 mm，双臂 J1 和 J3 方向均反转。旧 Home 内也有变体，例如 294 条左 J5 落在 −66.5° ± 2°。表中是录制统计，不能作为回零指令。两组任务、频率和动作范围不同，无法把结果差异单独归因于 Home。

1. 原录制有准备段。用离首个动作时间戳最近的反馈，允许时间差不超过 20 ms。已裁切输入直接使用第一个 state。若误取原文件第 0 帧，仅按高度会把 MoveParcelHandToHand_20261029_1420 的第 43 和 46 条分错。
2. 用 540 与 660 mm 的中点 600 mm 分组，并核对左右 J1、J3 的符号。2,454 条的升降和四个关节方向全部一致，没有待定项。600 mm 只用于这批数据的分类。
3. 原 702 条通过 [新 Home 严格匹配筛选](../../../../docs/IK_Home_MuJoCo.md)。补测的 1,752 条包含 1,746 条旧 Home 和 [6 条新 Home 起点有偏移的录制](new_home_offsets.csv)，其中 5 条进入失败集。因此新组为 316 + 5 = 321 条，旧组为 526 − 5 = 521 条。原批次字段与原 ZIP 名里的 `new` 表示补测，查询 Home 以本目录的 `home` 字段为准。

## 怎样复核和选样

- 两个目录中的 `index.csv` 含姿态、原始起始帧、各方法超限步数、模拟退出原因、分包名与哈希。`new_home_match` 表示是否通过先前的新 Home 严格筛选。旧组该列为 0，不能据此判断旧 Home 自身是否有偏移。
- ZIP 内 `input/` 为已对齐的数值 HDF5，`results/<包名>/` 包含该包索引、三种方法评分、跟踪超限区间和模拟下发结果。可在解压目录运行 `sha256sum -c results/<包名>/SHA256SUMS`。保留完整数据集路径以区分重号 EP。
- [交互筛选](../../../../docs/MuJoCo2454/index.html) 下载后在浏览器打开。选择 Home 后可分开看原解超限和模拟中断。[全量对照及各项定义](../../../../docs/MuJoCo2454/README.md) · [分组脚本](../../../../sim/all_motion/home_groups.py)
