# 涵洞巡检机器人仿真 · S1

## 已归档分支与项目边界

| 入口 | 用途 |
| --- | --- |
| [S1.1](https://github.com/Nirvana110230/culvert-simulation/tree/codex/s1.1-real-culvert) | 代表段、传感器与场景基准 |
| [S2](https://github.com/Nirvana110230/culvert-simulation/tree/codex/s2-full-stack-sil) | 第二代软件在环、任务动作与重建流程 |
| [S2 估计诊断](https://github.com/Nirvana110230/culvert-simulation/tree/codex/fast-livo2-s2-estimation-diagnostics) | 估计异常与停止证据 |

S2 的 FAST-LIVO2 和 GICP 输入依赖由其分支清单固定。第三代 FAST-LIO2 RC1、Lite 定位和 V3-EVAL 独立验收。仿真真值用于评分，真实运动许可保持关闭。


Windows WSL2 上的 Gazebo Harmonic 物理平台。包括两套参数化涵洞、履带接触驱动、Livox Mid-360S 近似、刚体 IMU、海康相机、ROS 2 Humble 传感器桥、独立真值和冻结 FAST-LIVO2 P1 实时建图。

## Windows 运行

要求 Ubuntu 22.04 amd64 WSL2、WSLg 和 ROS 2 Humble Desktop。脚本构建在 Linux ext4。现有 Jammy 中如果安装了 Gazebo Classic，Harmonic 会通过独立 OverlayFS APT 环境加载，基础系统的 Classic 和 TurtleBot3 保留。

```powershell
.\wsl.ps1 -Action setup
.\wsl.ps1 -Action build
.\wsl.ps1 -Action start -Options @('--world','01','--profile','low','--gui','--rviz','--foreground')
```

第二个 PowerShell 窗口可执行以下命令。

```powershell
.\wsl.ps1 -Action view -Options @('teleop')
.\wsl.ps1 -Action view -Options @('topics')
.\wsl.ps1 -Action view -Options @('imu')
.\wsl.ps1 -Action stop
```

键盘使用 W/S 前进和倒车，A/D 转向，Q/E 弧线，空格停车，X 退出。无界面启动用 `--headless`，仍可使用 WSLg 为传感器提供 OpenGL。World 03 使用 `--world 03`。标准档使用 `--profile standard`。

## FAST-LIVO2 P1

`-Action shell` 进入独立运行层，再获取冻结 P1 的构建子树。已有验证过的 P1 snapshot 可使用 `S1_P1_SOURCE` 指向该目录。

```bash
bash ~/culvert-s1/source/p1.sh fetch
```

```powershell
.\wsl.ps1 -Action build-p1
.\wsl.ps1 -Action start -Options @('--world','01','--profile','low','--gui','--rviz','--p1','--foreground')
```

先让模型保持停车，等待 IMU 静止窗口和 P1 初始化。用 `view p1-rviz` 查看估计轨迹和彩色点云。每次运行目录下的 `p1/Log/pcd` 包含 P1 原生轨迹和点云。执行 `stop` 后等待保存完成。P1 构建使用与 Jammy PCL 一致的 x86 Eigen ABI，由工程侧 CMake include 注入。

## Linux 入口和复现

- `setup.sh`、`build.sh` 构建 Gazebo Harmonic 与 Humble 桥。已知环境版本由 `config/apt-roots.txt` 固定。
- `start.sh`、`status.sh`、`view.sh`、`stop.sh` 共用运行管理器。每次写入独立配置、日志和停机状态。
- `tools/world.py` 从参数和种子生成世界，`tools/scenarios.py` 生成支洞、碰撞及坡道验证配置。
- `tools/experiment.py` 采集传感器和真值并可执行确定性运动。 `tools/record.sh` 用 SQLite ROS Bag 录传感器、TF 与时钟。
- `tools/plot_tracks.py` 仅在评价侧对齐 P1 与真值。`tools/cloud_artifacts.py` 读取 P1 原生彩色 PCD，输出 XYZ 副本与预览。
- `tests/test_world.py` 验证场景开口、车宽、传感器模式与种子复现，运行 `python3 -m unittest discover -s tests`。

[ROS 2 接口](docs/ROS2.md) · [参数说明](docs/parameters.md) · [固定版本与来源](config/versions.json)

MIT 适用于本工程自编代码。兼容的 Livox 两项消息定义附有其原许可证。冻结算法独立存放，由原仓获取。
