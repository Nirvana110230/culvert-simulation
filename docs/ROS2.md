# 涵洞巡检机器人 S1 仿真系统架构及 ROS 2 接口

2026-12-02，北京时间。电脑端采用 Windows 11、Ubuntu 22.04.5 WSL2 的独立 OverlayFS 包环境、ROS 2 Humble 与 Gazebo Harmonic 8.15.0。源码工作区、编译前缀、运行记录均位于本机，仿真运行目录位于 WSL ext4。

```mermaid
flowchart LR
    K[键盘或实验命令] -->|ROS /s1/control/cmd_vel| B[仿真传感器与控制桥]
    B -->|Gazebo Transport| T[TrackedVehicle 与 TrackController]
    T --> D[Gazebo DART 刚体和接触]
    D --> S[GPU 深度雷达、刚体 IMU、RGB 相机]
    D --> G[独立真值系统]
    C[Gazebo 仿真时钟] --> B
    S --> B
    B -->|同钟三传感器| P[冻结 FAST-LIVO2 P1]
    B -->|PointCloud2、图像和静态 TF| V[RViz2]
    B --> R[原始传感器 Bag]
    P --> E[轨迹与点云评价]
    G -->|独立真值话题及 CSV| E
```

## ROS 2 话题

| 话题 | 类型 | 生产者与约束 |
| --- | --- | --- |
| `/clock` | `rosgraph_msgs/Clock` | 桥接 Gazebo `/world/culvert/clock`。只读仿真时钟，桥最多转发 250 Hz。 |
| `/s1/control/cmd_vel` | `geometry_msgs/Twist` | 仿真专用速度输入，线速度 X、角速度 Z。墙钟 450 ms 指令超时，限幅后用 Gazebo Transport 发到履带系统。 |
| `/s1/track/odom` | `nav_msgs/Odometry` | Gazebo TrackedVehicle 由履带速度积分的里程计，约 30 Hz。 |
| `/s1/livox/custom` | `livox_ros_driver2/msg/CustomMsg` | P1 原类型，按实际切片时间排序，可靠传输，目标 10 Hz。 |
| `/s1/livox/points` | `sensor_msgs/PointCloud2` | 同包点集，字段 x/y/z/intensity/offset_time/line，供 RViz2 和后续 Costmap。 |
| `/s1/imu` | `sensor_msgs/Imu` | 目标 200 Hz，测量角速度和比力。姿态标记不可用，`orientation_covariance[0]=-1`。 |
| `/s1/camera/image` | `sensor_msgs/Image` | RGB8，目标 10 Hz，坐标系 `sim_camera_optical`。 |
| `/s1/camera/camera_info` | `sensor_msgs/CameraInfo` | 和同一帧图像共戳，共用渲染像素内参。 |
| `/s1/eval/truth` | `nav_msgs/Odometry` | Gazebo link 六自由度，独立 `sim_world` 参考系，速度表达于车体，50 Hz。评价用 CSV/TUM 单独存档。 |
| `/s1/p1/odom`、`/s1/p1/path`、`/s1/p1/cloud` | Odometry、Path、PointCloud2 | 冻结 P1 实时输出，原生参考系 `camera_init`。 |
| `/tf_static` | TFMessage | 桥发布 `sim_base_link` 到 `sim_livox`、`sim_imu`、`sim_camera_optical`。 |
| `/s1/p1/tf` | TFMessage | P1 原生动态变换 `camera_init → aft_mapped`。 |

S1 使用 `ROS_DOMAIN_ID=86`、`ROS_LOCALHOST_ONLY=1` 和独立 Gazebo Transport partition。P1 和 RViz2 设置 `use_sim_time=true`。相机、IMU、雷达使用各自 Gazebo 测量事件的原始时间。评价侧读取真值话题并独立保存，ROS 导航的 `map → odom → base_link` 留给 S2 的定位和底盘适配。车体里程计在实测撞停时仍可能积分履带速度。

## P1 源码约定

- P1 实时入口订阅可靠型 `CustomMsg`、`Imu` 和 `Image`。`LIVMapper::livox_pcl_cbk` 从 `header.stamp` 取包首时间。`Preprocess::avia_handler` 用 `offset_time/1e6` 转为毫秒，随后融合窗口除以 1000 得到秒。适配层保证 `timebase` 与包首头戳同值，单位均为 ns，逐点偏移非递减。 [冻结 P1](https://github.com/Nirvana110230/culvert-fast-livo2/tree/076411d4aae7a640e225b3b59b3da32dc0255d14)
- `p_I = R_IL p_L + T_IL`。`p_C = R_CL p_L + T_CL`，C 为光学坐标。`world.py` 对二者求逆得到以车体为父的传感器 SDF 位姿，Gazebo 相机本体轴按前、左、上旋到光学轴。仿真相机的 P1 时间偏置为 0，现场 `+100 ms` 来自现场采集链。 [P1 现用配置](https://github.com/Nirvana110230/culvert-simulation/blob/main/config/p1_field_defaults.yaml)
- P1 启动前等到 80 条连续、静止的模拟 IMU。桥接器和 P1 沿用相同时间戳，初始化窗口经过仿真 0.5 s 且加速度模长和陀螺读数达到阈值。门控只读 IMU 测量。 [门控源码](https://github.com/Nirvana110230/culvert-simulation/blob/main/tools/wait_imu.py)
- S2 接续时，仿真暂停和低实时因子会让仿真时间与单调墙钟分离。连续定位与运动仲裁的既有单调时钟看门狗须单独验证，尤其是暂停期间的超时、恢复后的新观测及运动许可续租。 [连续定位冻结版](https://github.com/Nirvana110230/culvert-navigation/commit/22c96a4aea4a642287a26c537d1ef5b35fa5446b)

## 运行产物

每次 `start.sh` 创建新的 `~/culvert-s1/runs/<北京时间>`。目录含世界 SDF、解析后参数、各进程日志与 `stop.json`。试验工具可生成真值及估计 CSV/TUM、资源采样、像素投影复核、地图和轨迹叠图。相机和雷达时间基准均为同一仿真秒。原始 Bag 的采集进程写入接收时间，同时保留消息头的测量戳与独立 `/clock`。
