# TCP 逆解回放脚本

配合 [docs/Gento真机TCP逆解回放测试_20261221.md](../../docs/Gento真机TCP逆解回放测试_20261221.md) 使用。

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

这个检查只订阅 `/tj/joint_states`，不发控制命令。真正回放仍用采集仓库里的 `replay_collected_hdf5.py`。
