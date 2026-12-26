# Reach570 独立构建与复核

[方案二总报告](../../../docs/Gento_Reach570_方案二移植与Orin验证_20261226.md) · [三次真机日志及输入](../../../work/orin_wbc/reach570_three_live/README.md) · [全量回归](../../../docs/MuJoCo2454/README.md)

方案二沿用 [Scheme5](../../scheme5_reach.py)。[在线计算](../../online_reach570.py) 与 [C++ 控制循环](../reach_online.cpp) 通过本地 Unix socket 通信。首帧用实际起点求解，运动中逐帧请求后续解。[平滑、限速与间距修正](../reach_stream.hpp) 在插值发送侧完成。[预解生成](../../prepare_reach570.py)、[计划处理](../../condition_reach570.py) 和 [预解播放](../reach570.cpp) 只用于早期对照。

## 从本次提交复核

在 Linux 仓库根目录操作。需要 CMake ≥ 3.18、C++17、Eigen3、HDF5 C++ 开发包、GNU patch、支持本机架构的 SDK、控制器 INI 和 Python 科学计算环境。版本见 [PC 环境与输入校验值](../../../work/orin_wbc/reach570_three_live/pc_checks/environment.txt)。首次配置由 CMake 获取并校验 DAQP 0.12.1 源码包，离线时可将 `DAQP_ARCHIVE` 设为本地源码包绝对路径。

```bash
# PY 指向已经安装 MuJoCo、NumPy、SciPy、h5py、DAQP 的解释器
export PY="$PWD/wbc_alg/cpp/build/.venv/bin/python"
bash wbc_alg/cpp/reach570/verify.sh
```

[verify.sh](verify.sh) 始终设定 `WBC_ROS2=OFF`，使用模拟反馈。每次在新建的临时目录构建，打印输出路径。先跑关节跟踪检查，再对三条录制分别做 1× 和 0.25× 验证。各条 1× 另测中断、非有限数、序号错乱、反馈异常、求解进程退出及超时。最后一项用真实时钟模拟，结果受主机负载影响。全程不发运动指令。

## 共享文件和两次构建

为了保留仓库原有 WBC，直接编译原来的 `wbc_alg/cpp/CMakeLists.txt` 只会得到原有目标。四个文件的实测改动集中在 [integration.patch](integration.patch)。[prepare.sh](prepare.sh) 在临时副本应用补丁并按 [部署源码校验表](deployed.sha256) 校验。若本地已经集成相同改动，跳过打补丁。脚本不会修改原目录。

| 共享文件 | 实测改动 |
|---|---|
| `CMakeLists.txt` | 新增在线与预解版本的非 ROS 检查程序和可选 ROS 2 目标 |
| `collision.hpp`、`collision.cpp` | 制动路径可传入身体及手部要求。方案二使用 20 / 5 mm，原调用默认值仍为 10 / 3 mm |
| `ros_transport.cpp` | 记录是否已发出接管请求，避免预检查失败时错误释放他人的输入源 |

只需要检查源码时执行以下命令。生成的目录通过软链接引用本仓库的 SDK、控制器配置、脚本和已归档输入，请保留原仓库。

```bash
R=$(bash wbc_alg/cpp/reach570/prepare.sh) && echo "$R"
```

- `$R/wbc_alg` 对应一倍速三条均可用的版本。Orin 的 `fullspeed-v2` 与 [本地源码清单](deployed.sha256) 的 19 项对应，部署侧把 `run_online.sh` 命名为 `online.sh`。可核对 [Orin 校验值](../../../work/orin_wbc/reach570_three_live/orin_clock/orin.sha256)。
- `$R/frozen` 按 [版本差异](../../../sim/all_motion/flip71-v1.patch) 复原 21:59 的批处理源码，逐文件校验 [33 项清单](../../../sim/all_motion/frozen.sha256)。首次 Flip71 在早版 `fullspeed` 完成。后两条使用 v2。两版在允许的 1× 录制、关键帧总数和末帧网格检查上有差异。
- [Orin 启动脚本](../run_online.sh) 和 [环境模板](../reach570_env.sh) 记录现场部署布局，依赖设备已有的 ROS 2、marvin_msgs、ARM SDK、模型与控制锁。它们不能直接在新克隆目录运行。ROS 目标为 `reach_online_ros`，设备侧需单独配置 `WBC_ROS2=ON`，按对应 MuJoCo 版本重新导出碰撞模型。仓库不另发设备二进制文件或本机环境。
