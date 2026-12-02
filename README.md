# 涵洞巡检机器人仿真 · S2

## S2 软件在环

从 S1.1 冻结版本 `cb6c017acf7b3905f87e1785f9cdfc767e1ab134` 接续。支洞口附近 1.15 m 短程 RPP、连续定位与 C++ 仲裁闭环已完成。代表段标准档 `survey` 实走 246.12 m，覆盖支洞正进倒出、主洞终点掉头及正向返程，独立运动验收通过。P1 在正确工况下发散，原 GTSAM 和高程优化未恢复地图，代表段先验和自主任务为 NO-GO。历史主洞长倒车样本的任务验收资格已撤销。 [S2 操作与复现](docs/S2/操作与复现.md) · [短程实测摘要](docs/S2/measured.json) · [正确工况代表段实测](docs/S2/representative_survey.json) · [状态估计失稳复核](docs/S2/估计失稳复核.md)

## S1.1 冻结入口

真实涵洞场景用于验证 SLAM、重定位、连续定位、导航和履带底盘控制。默认场景为 `real-short`。固定前摄、Mid-360S 和 IMU 提供定位输入；独立真值用于评分。三路巡检相机、红外辅助深度图和巡检录像默认关闭。

[用户操作手册](docs/S1.1/用户操作手册.md) · [正式验收报告及截图](docs/S1.1/验收报告.md) · [长期环境基准](docs/environment/real_culvert_baseline.md) · [结构化参数](config/environment/real_culvert_baseline.json)

在已建好的 Windows/WSL 环境下运行代表段和 P1：

```powershell
.\wsl.ps1 -Action start -Options @('--world','real-short','--profile','low','--headless','--p1','--foreground')
```

历史 Benchmark 保留为 `01`、`03`，S1 基线提交 `3972c673459abecda1bbe1d1f8304d30fcd925aa`。以下保留原有入口。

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
