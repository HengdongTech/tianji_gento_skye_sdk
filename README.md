# tianji_gento_skye_sdk

天机 GentoSkye SDK `00040701`，以及 M6 TCP 逆解讲解和测试记录。

- [下载完整 Skye M6 修正模型包（18 MB）](models/Gento_Skye_M6_SDK_00040701.zip) · [URDF](Gento_Skye_v1_mj_sdk.urdf) · [配套网格](sim/apex/meshes/)。请完整解压，保留目录结构。左右 TCP 已补偿 7 mm。
- SDK：`SDK/00040701`
- 默认配置：`控制器/00040701/cfg_default_040701`
- [两天的 MuJoCo 测试结论](docs/MuJoCo_20261223_20261224.md) · [16 组结果](docs/IK_MuJoCo_pilot.csv) · [Apex 先导实验与复跑方法](docs/Gento全身IK_MuJoCo探索与选型方案.md#复跑先导实验)
- 讲解和测试文档：[docs/README.md](docs/README.md)
- 真机回放和全身实时逆解脚本：[scripts/tcp_ik/](scripts/tcp_ik/)
- 其他讲义：[lecture-notes/](lecture-notes/)

全身实时逆解在 Orin 上按 TCP 求解躯干和双臂，头没有逆解。厂家默认流程，以及方案五、方案六相对原方案的改进，见 [docs/Gento_SDK默认全身逆解方案.md](docs/Gento_SDK默认全身逆解方案.md)。方案五测试指令见 [docs/Gento真机全身实时逆解测试指令_20261221.md](docs/Gento真机全身实时逆解测试指令_20261221.md)，真机结果和对比图见 [docs/Gento真机全身实时逆解测试结果_20261221.md](docs/Gento真机全身实时逆解测试结果_20261221.md)。方案六在方案五基础上改进肘平面跟踪、运动约束和 200 Hz 下发。当前版本保留 21 维共用时间轴，并用双向速度规划缩短动作时间，代码和复测说明见 [docs/Gento方案六_全身实时逆解与测试_20261221.md](docs/Gento方案六_全身实时逆解与测试_20261221.md)。
