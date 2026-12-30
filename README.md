# tianji_gento_skye_sdk

天机 GentoSkye SDK `00040701`，以及 M6 TCP 逆解讲解和测试记录。

- V2 模型（1022_fixed） · [厂家原版](models/Gento%20Skye_V2.0_696M6S%20with%20gripper_hrs75becttr_SHW5G_URDF/urdf/Gento%20Skye_V2.0_696M6S%20with%20gripper_hrs75becttr_SHW5G_URDF_1022_fixed.urdf) · [SDK 适配 URDF](Gento_Skye_v2_mj_sdk.urdf) · [MuJoCo 双臂及夹爪场景](sim/skye_v2.xml) · [WBC 轻量模型](wbc_alg/urdf/Gento_Skye_wbc.urdf)
- [加载、重建与验证](sim/README.md) · 全仓库 Skye URDF 以厂家 V2.0 RAR 中的 `1022_fixed` 为准。
- SDK：`SDK/00040701`
- 默认配置：`控制器/00040701/cfg_default_040701`
- [两天的 MuJoCo 测试结论](docs/MuJoCo_20261223_20261224.md) · [16 组结果](docs/IK_MuJoCo_pilot.csv) · [Apex 先导实验与复跑方法](docs/Gento全身IK_MuJoCo探索与选型方案.md#复跑先导实验)
- 讲解和测试文档：[docs/README.md](docs/README.md)
- 真机回放和全身实时逆解脚本：[scripts/tcp_ik/](scripts/tcp_ik/)
- 其他讲义：[lecture-notes/](lecture-notes/)

全身实时逆解在 Orin 上按 TCP 求解躯干和双臂，头没有逆解。厂家默认流程，以及方案五、方案六相对原方案的改进，见 [docs/Gento_SDK默认全身逆解方案.md](docs/Gento_SDK默认全身逆解方案.md)。方案五测试指令见 [docs/Gento真机全身实时逆解测试指令_20261221.md](docs/Gento真机全身实时逆解测试指令_20261221.md)，真机结果和对比图见 [docs/Gento真机全身实时逆解测试结果_20261221.md](docs/Gento真机全身实时逆解测试结果_20261221.md)。方案六在方案五基础上改进肘平面跟踪、运动约束和 200 Hz 下发。当前版本保留 21 维共用时间轴，并用双向速度规划缩短动作时间，代码和复测说明见 [docs/Gento方案六_全身实时逆解与测试_20261221.md](docs/Gento方案六_全身实时逆解与测试_20261221.md)。
