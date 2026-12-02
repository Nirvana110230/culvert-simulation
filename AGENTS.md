# 项目协作约定

使用简体中文。修改场景、车辆、传感器或巡检任务前，阅读 [真实涵洞环境与巡检任务基准](docs/environment/real_culvert_baseline.md) 和 [结构化参数](config/environment/real_culvert_baseline.json)。保留用户描述、图纸尺寸、设计取值、推导、仿真假设及未知字段各自的来源。实测修订注明日期和依据。

S1 的 01、03 是 Benchmark 场景，冻结提交为 `3972c673459abecda1bbe1d1f8304d30fcd925aa`。Realistic 默认用于算法联合仿真。按 v1.2 基准（2026-12-02，北京时间），固定前置海康 MV-CU013-A0UC、Mid-360S、IMU 和基本照明默认工作。S2 核心为 FAST-LIVO2（P1）、GTSAM、small_gicp R3.4 重定位、连续定位、Nav2 RPP 和运动仲裁。真值通过独立评价通道评分。

保留无灯主云台 ZK-TG3H8023-R 和上下两台海康 DS-2CD3T86FWDV3-LS 后摄的物理与碰撞包络。上后摄看远，下后摄看近。三路巡检 RGB、辅助红外深度渲染及巡检录像默认关闭。运行已有巡检演示时显式传 `--inspection-cameras`。相机渲染与灯具分别控制，车头两盏独立补光和后摄各自的一盏内置白光可同时开启，后摄红外独立控制。后摄补光距离按标称值记录，现场有效距离和安装角待测。

按入口朝终点定义局部物理 L/R。原件、私人资料链接、凭据、Bag 及大地图留在本地。

运行和验收入口见 [README](README.md)。
