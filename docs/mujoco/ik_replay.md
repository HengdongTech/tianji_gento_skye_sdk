# 方案五 IK 失败轨迹复跑

[全部 848 条参数与轨迹组合](all_episodes.csv) · [其中 128 条第 47 号追加复核记录](episodes.csv) · [90 组参数排名](old_k_body.csv)

旧模型共测 12 条轨迹，以下 8 条在部分参数下出现过失败。每条列出无超时记录中失败帧最多的一组，供复现。刚度按升降、pitch、yaw 排列。表中是整条轨迹的失败帧数，未记录失败帧下标。累计 3 次超时会提前结束，查看明细时请同时检查 frames 和 timeouts。

| 数据集 | 编号 | k_body | 失败帧 / 总帧 |
|---|---:|---|---:|
| FlipMoveLeft_20261029_1520 | 5 | 10/10/10 | 672 / 2069 |
| FlipMoveLeft_20261029_1520 | 31 | 10/10/10 | 577 / 1960 |
| MoveFlipParcelHandToHand_20261103_1550 | 5 | 10/10/10 | 674 / 1917 |
| MoveFlipParcelHandToHand_20261103_1550 | 31 | 3/10/10 | 1087 / 2107 |
| MoveParcelNew_20261027_2100 | 5 | 10/10/10 | 467 / 1595 |
| MoveParcelNew_20261027_2100 | 31 | 10/10/10 | 568 / 1500 |
| MoveParcel_20260928_1550 | 5 | 3/10/10 | 925 / 2427 |
| MoveParcel_20260928_1550 | 31 | 10/10/10 | 1768 / 3297 |

## 先复跑 MoveParcel 第 31 条

按 [仿真环境说明](../../sim/README.md) 安装依赖并运行 bash sim/prepare.sh。仓库仅含结果。将 DATA 指向原始 record_data 或单独提供的 ik_replay.zip 解压目录，在仓库根目录执行以下命令。

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python sim/yaw_probe.py "$DATA/MoveParcel_20260928_1550/raw_episode_000031.hdf5"
cat sim/out/yaw_probe.json
```

该脚本只测运动学，每次覆盖上述 JSON。历史上 0.5/3/1.5 关闭重试失败 169 帧，开启后为 0 帧，0.5/3/1 关闭重试也为 0 帧。修改 sim/yaw_probe.py 末尾 evaluate 的刚度列表可测表中组合，先关闭重试。比较 failed、timeouts 和 max_step_deg，保留完整时间顺序。

另有 MoveParcelNew_20261027_2100 第 71 条，默认 SDK 右臂失败 846/1664 帧，未计入刚度扫描。按 [历史对照](../MuJoCo_20261223_20261224.md) 和 sim/README.md 的 live.py 流程复跑。单独的关节数据包不含第 47 条，完整扫描需原始数据和延迟标定。
