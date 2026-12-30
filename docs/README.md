# GentoSkye TCP 逆解文档

这里集中放 M6 单臂 TCP 逆解的讲解、离线测试和 2026-12-21 的真机回放、全身实时逆解记录。图在 [figures/](figures/)。

[两天的 MuJoCo 测试结论](MuJoCo_20261223_20261224.md) · [16 组结果](IK_MuJoCo_pilot.csv) · [Apex 先导实验与复跑方法](Gento全身IK_MuJoCo探索与选型方案.md#复跑先导实验)

## 建议阅读顺序

1. [GentoSkye M6：从夹爪 TCP 求七个关节角](GentoSkye_M6_TCP逆运动学讲解.md)：带数字的完整例子。
2. [GentoSkye M6：从 L1、L2 算到 J1～J7](GentoSkye_M6_从L1L2到J1J7.md)：同一套算法，不代入具体角度。
3. [FX_InvKine_Pilot 逐行讲解](FX_InvKine_Pilot逐行讲解.md)：对照 SDK 源码。
4. [一条 UMI 数据如何求 Gento 全身逆解](UMI到Gento全身逆解流程.md)：29 维 UMI 数据怎么拆到双臂。
5. [Gento SDK 默认全身逆解方案](Gento_SDK默认全身逆解方案.md)：厂家默认分层求解的逐步流程，以及方案五、方案六相对原方案的改进。

补充：[默认全身逆解的速度计算与控制命令后处理](Gento_默认全身逆解速度计算与命令后处理.md)：关节与 TCP 速度、关键帧插值、发布限步和 ROS 命令。

补充：[Gento Skye 硬件物理安全极限说明](Gento_硬件物理安全极限说明.md)：双臂/躯干/头部出厂标称位置、速度、加速度与力矩极限，及软件折减上限对比。

## 测试和改进

6. [UMI 真实数据的 TCP 逆解测试](UMI真实数据TCP逆解测试_20261221.md)
7. [Gento 实机轨迹的 TCP 逆解回环测试](Gento实机轨迹TCP逆解回环测试_20261221.md)
8. [Gento TCP 逆解的改进方案](Gento_TCP逆解改进方案_20261221.md)
9. [Gento TCP 逆解优化方案](Gento_TCP逆解优化方案.md)
10. [Gento 真机 TCP 逆解回放测试](Gento真机TCP逆解回放测试_20261221.md)
11. [Gento 真机全身实时逆解测试指令](Gento真机全身实时逆解测试指令_20261221.md)
12. [Gento 真机全身实时逆解测试结果](Gento真机全身实时逆解测试结果_20261221.md)
13. [Gento 方案六：全身实时逆解与测试](Gento方案六_全身实时逆解与测试_20261221.md)

真机回放和全身实时逆解用到的脚本在 [scripts/tcp_ik/](../scripts/tcp_ik/)：

- `gento_tcp_ik_prepare_replay.py`：离线把一段录制轨迹经 TCP 逆解重写成可回放 HDF5
- `check_replay_start.py`：回放前只读检查当前关节是否已经靠近第一帧
- `replay_wholebody_ik_realtime.py`：方案五，Orin 上实时求躯干和双臂
- `replay_wholebody_ik_sdk_default.py`：SDK 默认全身逆解，Orin 上实时求解
- `replay_tcp_ik_realtime.py`：方案五用到的双臂肘平面跟踪
- `replay_interp_200hz.py`：把关键帧插值到 200 Hz 下发
- `replay_collected_hdf5.py`：读取 HDF5，并发布关节、躯干、头和夹爪指令
- `wholebody_ik_v6.py`：方案六肘平面跟踪、躯干候选，以及共用时间轴上的双向速度规划
- `replay_wholebody_ik_v6.py`：方案六回放入口，默认空跑
- `test_wholebody_ik_v6.py`：方案六离线单元测试
