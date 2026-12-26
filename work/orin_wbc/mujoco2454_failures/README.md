# Gento MuJoCo 回归 · 失败轨迹

**按实际录制起点下载**　[旧 Home 约 540 mm，521 条](by_home/old_home/README.md) · [新 Home 约 660 mm，321 条](by_home/new_home/README.md) · [判据、起点表与全部分包](by_home/README.md)

下方保留原测试批次的下载方式。原 702 条严格匹配新 Home，补测 1,752 条里另有 6 条属于新 Home 姿态，其中 5 条进入失败集。原 ZIP 名的 `new` 指补测批次。两种分包方式覆盖同样的 842 条录制，任选一种即可。

**建议先下载 [三个方案都跟踪超限的 6 条轨迹（1.76 MiB）](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/all_three.zip)**。包内包含与本次测试完全一致的 HDF5 输入、三种方法的评分、超限区间和方案二 1× 模拟下发结果。

[842 条轨迹索引](index.csv) · [1,110 个跟踪超限区间](intervals.csv) · [517 条模拟下发中断记录](interrupted.csv) · [文件校验值](SHA256SUMS)

从 40 个数据集的 2,454 条录制中筛选。原解跟踪超限 579 条，方案二 1× 模拟下发提前中断 517 条，两者重叠 254 条。合并去重后有 842 条，其中新增批次 526 条，原 Home 批次 316 条。每份录制只存一次，同一编号在不同数据集下代表不同文件。

## 六条共同超限轨迹

三个数字列均为 200 Hz 控制步中的超限步数。六条在单独的方案二一倍速模拟中也都因逆解失败中断。

| 数据集 | EP | 方案一 WBC-QP 开避碰 | 原方案五 | 方案二 570 mm 原解 |
|---|---:|---:|---:|---:|
| FlipAndMove_20260929_1110 | 23 | 245 | 706 | 689 |
| FlipAndMove_20260929_1110 | 28 | 14 | 1,662 | 1,662 |
| ReplaceBig_20260822_1110 | 29 | 6 | 485 | 485 |
| ReplaceHandToHand_20260831_1835 | 15 | 829 | 962 | 962 |
| ReplaceHandToHand_20260831_1835 | 29 | 216 | 1,282 | 1,282 |
| ReplaceHandToHand_20260831_1835 | 52 | 245 | 383 | 383 |

## 分包下载

前七包按原解跟踪超限的方法组合分组，另两包收录三套原解均达标、但方案二模拟下发中断的轨迹。要查某次模拟中断，先从 [索引](index.csv) 的 `publish_1x` 列筛选，再按 `archive` 列下载。

| 跟踪超限的方法 | 数据范围 | 条数 | ZIP |
|---|---|---:|---|
| 全部三种 | 新增 | 6 | [all_three · 1.76 MiB](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/all_three.zip) |
| 方案一、原方案五 | 两批 | 5 | [wbc_v5 · 2.45 MiB](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/wbc_v5.zip) |
| 原方案五、方案二 | 新增 | 154 | [v5_reach570 · 45.33 MiB](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/v5_reach570.zip) |
| 仅原方案五 | 新增 | 18 | [v5_only · 11.14 MiB](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/v5_only.zip) |
| 仅方案一 | 新增 OpenSmall / opensmall | 36 | [wbc_only_new_open · 27.08 MiB](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/wbc_only_new_open.zip) |
| 仅方案一 | 新增其他任务 | 149 | [wbc_only_new_other · 39.32 MiB](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/wbc_only_new_other.zip) |
| 仅方案一 | 原 Home | 211 | [wbc_only_home · 26.42 MiB](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/wbc_only_home.zip) |
| 无，仅模拟下发中断 | 新增 | 159 | [publish_only_new · 40.34 MiB](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/publish_only_new.zip) |
| 无，仅模拟下发中断 | 原 Home | 104 | [publish_only_home · 11.87 MiB](https://raw.githubusercontent.com/HengdongTech/tianji_gento_skye_sdk/alg-wbc/work/orin_wbc/mujoco2454_failures/publish_only_home.zip) |

## 如何复核

解压单个包即可使用。也可将多个包解到同一目录。以下命令在下载目录执行。

```bash
unzip all_three.zip -d common_cases
cd common_cases
sha256sum -c results/all_three/SHA256SUMS
```

- `input/<数据集>/raw_episode_XXXXXX.hdf5` 已按首动作对应的实测帧裁掉准备段，保留从起点到文件末尾的全部反馈，**无需二次裁切**。仅含 `states/timestamp_ns` 和 `states/values` 两个数值数据集。21 通道顺序为左臂 7 轴、左夹爪、右臂 7 轴、右夹爪、升降、腰部 yaw / pitch、头部 yaw / pitch。评分使用 17 轴，升降为 m，角度为 rad，不包括头部和夹爪。
- `results/<包名>/index.csv` 给出原始起始帧号、时长、各方法超限步数和模拟下发状态。`hdf5_sha256` 校验整个 HDF5 文件，`data_sha256` 校验时间戳与关节数组按顺序拼接的原始字节。
- `scores.csv` 和 `intervals.csv` 的 `qp`、`v5`、`r570` 分别代表方案一 C++ 开避碰、原方案五、方案二 570 mm 原解。使用相同 200 Hz 时间网格、10 Hz 滤波和 MuJoCo 4.2.0 正解。任一手相对滤波目标的位置误差大于 1 mm 或姿态误差大于 0.5°，该步计一次超限。区间步号从 0 开始，含首尾，时间相对裁剪后的起点。仅下发中断的两个包没有超限区间表。
- `publisher.csv` 来自方案二单独的 1× 离线模拟。50 Hz 逆解，200 Hz 插值，含平滑、限速、间距和刹停检查。模拟反馈跟随上一条指令。`reason` 是退出原因，`completed` 只表示模拟走完。`tail_ms` 标记最后一个 50 Hz 关键帧之后剩余的 0–15 ms。这里只按原解跟踪超限或模拟中断筛选，未单独纳入加速度超限、平滑后精度偏差等其他情形。

这些输入用于离线诊断，未验证真机跟踪、外部接触或负载。文件中没有真机下发指令、图像或视频。
