# FASTLIO2 ROS2 (Xavier NX 优化版)

本仓库是 [FASTLIO2 ROS2](https://github.com/liangheming/FASTLIO2_ROS2) 的 fork，针对 **Jetson Xavier NX + Livox Mid-360 + Yahboomcar** 平台进行了性能调优。

## Fork 改动

| 改动 | 原值 | 新值 | 说明 |
|------|------|------|------|
| `lidar_filter_num` | 6 | 10 | 每 10 点取 1，大幅降低输入点数 |
| `lidar_max_range` | 30 m | 20 m | 缩小有效距离，减少远处噪声 |
| `scan_resolution` | 0.15 | 0.3 | 体素降采样加倍 |
| `map_resolution` | 0.3 | 0.5 | 地图分辨率降低 |
| `cube_len` | 300 m | 100 m | 缩小 ikd-Tree 边界框 |
| `det_range` | 60 m | 30 m | 缩小检测范围 |
| `near_search_num` | 5 | 3 | 最近邻搜索点数减半 |
| `ieskf_max_iter` | 5 | 3 | 最大迭代次数减少 |
| 定时器 | 20 ms | 30 ms | 主循环 50→33 Hz |
| `body_frame` | `body` | `base_link` | 统一坐标系命名 |
| `world_frame` | `lidar` | `odom` | 统一坐标系命名 |
| RViz | launch 中启动 | 移除 | Xavier NX 资源不足 |

## 主要特性

1. 重构 [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) 适配 ROS2 Humble
2. 回环检测：基于位置先验 + ICP，GTSAM 位姿图优化（`pgo` 包）
3. 重定位：由粗到细两阶段 ICP（`localizer` 包）
4. 一致性地图优化：基于 [HBA](https://github.com/hku-mars/HBA)（`hba` 包）

## 环境依赖

- Ubuntu 22.04
- ROS2 Humble

## 编译依赖

```
PCL, Eigen3, Sophus, GTSAM, yaml-cpp, OpenMP
livox_ros_driver2 (自定义消息接口)
```

## 编译步骤

### 1. 编译 Livox-SDK2

```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2 && mkdir build && cd build
cmake .. && make -j
sudo make install
```

### 2. 编译 livox_ros_driver2

```bash
mkdir -p ws_livox/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git ws_livox/src/livox_ros_driver2
cd ws_livox/src/livox_ros_driver2
source /opt/ros/humble/setup.sh
./build.sh humble
```

### 3. 编译 Sophus

```bash
git clone https://github.com/strasdat/Sophus.git
cd Sophus && git checkout 1.22.10
mkdir build && cd build
cmake .. -DSOPHUS_USE_BASIC_LOGGING=ON
make && sudo make install
```

> 新版 Sophus 依赖 fmt，可在 CMakeLists.txt 中添加 `add_compile_definitions(SOPHUS_USE_BASIC_LOGGING)` 去除（本 fork 已添加）。

### 4. 编译 FASTLIO2

```bash
# 作为 carplannning_workspace 子模块
cd fastlio2
source /opt/ros/humble/setup.bash
source ../livox/install/setup.bash
colcon build
```

## 使用

### 1. 激光惯性里程计

```bash
ros2 launch fastlio2 lio_launch.py
ros2 bag play your_bag_file
```

发布话题：
- `/fastlio2/lio_odom` (`nav_msgs/Odometry`) — 激光惯性里程计（**covariance = 0！**）
- `/fastlio2/registered_cloud` (`sensor_msgs/PointCloud2`) — 配准点云

> 本 fork 已从 launch 中移除 RViz 节点，在 Xavier NX 上请勿运行 RViz。

### 2. 里程计 + 回环

```bash
# 启动回环节点
ros2 launch pgo pgo_launch.py
ros2 bag play your_bag_file

# 保存地图
ros2 service call /pgo/save_maps interface/srv/SaveMaps \
  "{file_path: 'your_save_dir', save_patches: true}"
```

### 3. 里程计 + 重定位

```bash
# 启动重定位节点
ros2 launch localizer localizer_launch.py

# 设置重定位初始值
ros2 service call /localizer/relocalize interface/srv/Relocalize \
  "{pcd_path: 'your_map.pcd', x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0}"
```

### 4. 一致性地图优化 (HBA)

```bash
ros2 launch hba hba_launch.py

# 调用优化服务（需要保存地图时设置了 save_patches: true）
ros2 service call /hba/refine_map interface/srv/RefineMap \
  "{maps_path: 'your maps directory'}"
```

## 性能说明

ROS2 中的 timer、subscriber、service 回调默认运行在同一线程上。在 Xavier NX 等性能受限平台，建议将耗时回调（如 timerCB）独立到单独线程中执行，避免阻塞。本 fork 已通过降低采样率和迭代次数来缓解此问题。

## 特别感谢

- [FAST-LIO2](https://github.com/hku-mars/FAST_LIO)
- [FASTLIO2 ROS2](https://github.com/liangheming/FASTLIO2_ROS2)（上游）
- [BALM](https://github.com/hku-mars/BALM)
- [HBA](https://github.com/hku-mars/HBA)
