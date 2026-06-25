# campus_autonomous_navigation

[![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)](https://docs.ros.org/en/humble/)
[![Platform](https://img.shields.io/badge/Platform-Intel%20N100-green)](https://www.intel.com/)
[![License](https://img.shields.io/badge/License-MIT-yellow)](LICENSE)

基于 ROS2 Humble 的室外全自主导航机器人系统。融合 **FAST-LIO2 激光惯性里程计**、**Livox Mid-360 固态激光雷达**、**UM982 双天线 RTK GPS** 和 **Nav2 导航框架**，实现校园场景下的高精度定位与无图自主导航。

> ROS2 Humble · Ubuntu 22.04 · Intel N100 (x86)

## 硬件配置

| 硬件 | 接口 | 默认端口/IP |
|------|------|------------|
| 计算平台 | Intel N100 (x86, 四核) | — |
| 底盘 | 亚博智能 X3 (STM32 差速驱动) | `/dev/ttyUSB0` |
| 激光雷达 | Livox Mid-360 (固态) | 雷达 `192.168.1.100` · 主机 `192.168.1.5` |
| RTK GPS | 大唐联芯 UM982 (双天线) | `/dev/ttyUSB1` @ 921600 |
| IMU | 底盘内置 BMI160 | `/dev/ttyUSB0` (与底盘共用) |

## 功能包

| 子工作空间 | 功能包 | 语言 | 功能 |
|-----------|--------|------|------|
| `myslam_car/` | `myslam_car_driver` | Python | 底盘驱动 · 静态 TF · 键盘遥控 |
| `livox/` | `livox_ros_driver2` | C++ | Livox Mid-360 激光雷达驱动 |
| `rtk_um982/` | `um982_ros2_driver` | Python | UM982 RTK GPS 驱动 |
| `fastlio2/` | `fastlio2` · `hba` · `pgo` · `localizer` | C++ | FAST-LIO2 激光惯性里程计 + 回环 + 重定位 |
| `spatio_temporal/` | `spatio_temporal_voxel_layer` | C++ | STVL 3D 代价地图插件 (OpenVDB) |
| `carplanning_code/` | `carplanning_code` | 配置 | 启动文件 · EKF 配置 · Nav2 参数 · 诊断脚本 |

## 快速开始

### 1. 安装依赖

```bash
# ROS2 基础包
sudo apt install ros-humble-tf2-ros ros-humble-tf-transformations \
                 ros-humble-nav-msgs ros-humble-sensor-msgs \
                 ros-humble-nav2-bringup ros-humble-robot-localization

# Python 包
pip install tf-transformations pyproj pyserial
```

### 2. 编译

六个子工作空间**按依赖顺序分别编译**：

```bash
source /opt/ros/humble/setup.bash

# ① 底盘驱动
cd myslam_car && colcon build && cd ..

# ② Livox 雷达驱动（需先安装 Livox-SDK2）
cd livox/src/livox_ros_driver2 && ./build.sh humble && cd ../../..

# ③ RTK GPS 驱动
cd rtk_um982 && colcon build && cd ..

# ④ STVL 代价地图插件（首次编译 5-10 分钟）
cd spatio_temporal && colcon build --packages-select spatio_temporal_voxel_layer && cd ..

# ⑤ FAST-LIO2（依赖 livox_ros_driver2 消息接口）
source livox/install/setup.bash
cd fastlio2 && colcon build && cd ..

# ⑥ 导航启动包（依赖 spatio_temporal_voxel_layer 头文件）
source spatio_temporal/install/setup.bash
cd carplanning_code && colcon build --packages-select carplanning_code && cd ..
```

### 3. 运行

```bash
# 先 source 所有工作空间
source /opt/ros/humble/setup.bash
source myslam_car/install/setup.bash
source livox/install/setup.bash
source rtk_um982/install/setup.bash
source spatio_temporal/install/setup.bash
source fastlio2/install/setup.bash
source carplanning_code/install/setup.bash

# 一键启动全部节点
ros2 launch carplanning_code bringup.launch.py
```

更详细的文档见 [CLAUDE.md](CLAUDE.md) 和各子包内的 `CLAUDE.md`。

## 系统架构

### 数据流

```
Livox Mid-360 (/livox/lidar, CustomMsg)
    ├──► FAST-LIO2 (紧耦合融合 /livox/imu) → /fastlio2/lio_odom (odom 帧)
    │         └──► map ← odom (静态 identity) ⇒ LiDAR 里程计 = 全局位姿
    │
    └──► livox_to_pc2 (C++ 节点) → /livox/pointcloud2
              └──► STVL 3D 代价地图 → Nav2 → /cmd_vel → 底盘
```

### TF 坐标树

```
map ══(静态 identity)══► odom ──(底盘轮式里程计)──► base_footprint ──► base_link
                                                                         │
                                              ┌──────────────────────────┤
                                              │                          │
                                        livox_frame                    gps
                                     (LiDAR, x=0.14, z=0.26)    (天线, x=-0.14, z=0.12)
```

### 当前定位方案

- **FAST-LIO2** 提供激光惯性里程计，发布 `/fastlio2/lio_odom`
- `map → odom` 为**静态 identity**，FAST-LIO2 里程计直接作为全局位姿
- **GPS 未融合**（EKF + navsat 配置文件存在但未集成到 bringup）
- 长时间运行会有里程计漂移累积

### 主要话题

| 话题 | 类型 | 发布者 | 频率 |
|------|------|--------|------|
| `/odom` | `nav_msgs/Odometry` | 底盘驱动 | 10 Hz |
| `/imu/data_raw` | `sensor_msgs/Imu` | 底盘驱动 | 10 Hz |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 / 键盘 | — |
| `gps/fix` | `sensor_msgs/NavSatFix` | UM982 驱动 | 20 Hz |
| `gps/utmpos` | `nav_msgs/Odometry` | UM982 驱动 | 20 Hz |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | Livox 驱动 | 10 Hz |
| `/livox/pointcloud2` | `sensor_msgs/PointCloud2` | livox_to_pc2 | 10 Hz |
| `/fastlio2/lio_odom` | `nav_msgs/Odometry` | FAST-LIO2 | ~33 Hz |

## 常用命令

### 单独启动节点

```bash
# 底盘驱动
ros2 run myslam_car_driver driver_node

# 键盘遥控 (i 前进, , 后退, j/l 旋转, k 急停)
ros2 run myslam_car_driver keyboard_node

# RTK GPS
ros2 launch um982_ros2_driver um982_ros2_driver.launch.py port:=/dev/ttyUSB1 baud:=921600

# FAST-LIO2
ros2 launch fastlio2 lio_launch.py
```

### 发送导航目标

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 5.0, y: -1.0, z: 0.0}, \
   orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}"
```

### 诊断工具

```bash
# GPS RTK 质量监控
python3 test_python/gps_monitor.py --rate 2.0 --csv gps_log.csv

# 发送精确位置指令 (PID 闭环)
python3 test_python/move_exact.py

# 话题监控
ros2 topic hz /fastlio2/lio_odom
ros2 topic echo /odom
```

## 关键注意事项

- **底盘坐标系非标准** — Yahboom X3 底盘 `set_car_motion(vy, vx, vz)` 参数顺序为 (y, x, z)，且物理轴与 ROS 约定反向。修改前务必在 RViz 中验证。
- **FAST-LIO2 协方差为零** — `lio_odom_relay.py` 注入协方差后发布到 `/lio_odom/relay`，但当前无消费者（EKF 未运行）。
- **GPS 仅为监控用途** — `/gps/fix` 和 `/gps/utmpos` 正常发布，但无节点将其融合到定位。
- **`history_length` 必须是浮点数** — `ekf.yaml` 中 `history_length: 2.0`，写 `2` 会导致 EKF 崩溃。
- **Rviz2 可在 N100 上运行** — N100 比 Xavier NX 有更多算力余量，但所有节点同时运行时注意 CPU 占用。

## 项目结构

```
campus_autonomous_navigation/
├── myslam_car/            # 底盘驱动子工作空间
├── livox/                 # Livox LiDAR 子工作空间
├── rtk_um982/             # RTK GPS 子工作空间
├── fastlio2/              # FAST-LIO2 子工作空间
├── spatio_temporal/       # STVL 代价地图子工作空间
├── carplanning_code/      # 导航启动与配置 (核心编排)
│   └── src/
│       ├── launch/        # bringup.launch.py + 辅助 launch 文件
│       ├── config/        # ekf.yaml · nav2_params.yaml · navsat.yaml
│       ├── scripts/       # lio_odom_relay · livox_to_pc2 · wait_for_tf · drift_monitor · ekf_probe
│       └── docs/          # 详细项目文档
├── test_python/           # 测试脚本 (goto · move_exact · gps_monitor)
├── docs/                  # 渲染后的 HTML 文档
├── CLAUDE.md              # AI 助手指南
└── README.md              # 本文件
```

## 相关链接

- [FAST-LIO2 论文](https://github.com/hku-mars/FAST-LIO)
- [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2)
- [STVL 插件](https://github.com/SteveMacenski/spatio_temporal_voxel_layer)
- [Nav2 文档](https://docs.nav2.org/)
- [robot_localization](https://docs.ros.org/en/humble/p/robot_localization/)

## License

MIT
