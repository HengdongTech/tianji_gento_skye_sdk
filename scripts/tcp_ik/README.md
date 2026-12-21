# TCP 逆解回放和全身实时逆解脚本

离线双臂回放配合 [docs/Gento真机TCP逆解回放测试_20261221.md](../../docs/Gento真机TCP逆解回放测试_20261221.md)。全身实时逆解配合 [docs/Gento真机全身实时逆解测试指令_20261221.md](../../docs/Gento真机全身实时逆解测试指令_20261221.md)。厂家默认流程和方案五、方案六的改进见 [docs/Gento_SDK默认全身逆解方案.md](../../docs/Gento_SDK默认全身逆解方案.md)。方案六见 [docs/Gento方案六_全身实时逆解与测试_20261221.md](../../docs/Gento方案六_全身实时逆解与测试_20261221.md)。

在仓库根目录做离线求解：

```bash
python scripts/tcp_ik/gento_tcp_ik_prepare_replay.py \
    --input /path/to/episode.npz \
    --out-dir /path/to/out \
    --name episode_name
```

输入 npz 需要 `action`，形状 `[N, 21]`，以及 `ts`。脚本读取本仓库的 `SDK/00040701` 和默认 M6 配置。

回放前在真机上检查起点：

```bash
python scripts/tcp_ik/check_replay_start.py --episode-path episode_xxx_tcp_ik.hdf5
```

这个检查只订阅 `/tj/joint_states`，不发控制命令。

全身实时逆解在 Orin 上运行，调用真机上的 aarch64 SDK，不连接控制器。方案五：

```bash
python scripts/tcp_ik/replay_wholebody_ik_realtime.py \
    --episode-path episode_xxx_recorded.hdf5 --body-mode sdk \
    --speed 0.5 --control-rate 200
```

SDK 默认做法：

```bash
python scripts/tcp_ik/replay_wholebody_ik_sdk_default.py \
    --episode-path episode_xxx_recorded.hdf5 \
    --speed 0.5 --control-rate 200
```

加上 `--dry-run` 只计算、不发布。头没有逆解，头部关节角照抄输入文件。

方案六默认只空跑，不发布：

```bash
python scripts/tcp_ik/replay_wholebody_ik_v6.py \
    --episode-path episode_xxx_recorded.hdf5 \
    --dry-run --speed 0.5
```

真机执行需要 `--execute` 和新的 `--log`。先按方案六文档做离线验证和 Orin 空跑。当前方案六仍让双臂、躯干、头和夹爪共用同一条时间轴，只缩短每段拍数，不放宽速度和加速度上限。
