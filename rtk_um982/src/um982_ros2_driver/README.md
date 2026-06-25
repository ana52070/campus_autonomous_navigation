# UM982 ROS2 Driver

大唐联芯 UM982/UM980 双天线 RTK GPS 的 ROS2 Humble 驱动。解析 `#PVTSLNA`（定位）、`$GNHPR`（双天线航向）和 `#BESTNAVA`（速度）三种 NMEA 扩展语句，发布标准 ROS2 导航消息。

## 特性

- 支持 UM982 / UM980 设备
- 解析三种协议语句：`PVTSLN` (CRC32)、`GNHPR` (NMEA XOR)、`BESTNAV` (CRC32)
- 发布标准 ROS2 消息：
  - `sensor_msgs/NavSatFix` — WGS84 经纬度 + 协方差
  - `nav_msgs/Odometry` — UTM 平面坐标 + 双天线航向
- 协方差精度分级（可用于 RTK 质量判定）
- 串口读取使用 `io.BufferedReader(buffer_size=4096)` 批量 syscall，降低 CPU 占用

## 环境依赖

- ROS2 Humble (Ubuntu 22.04)
- Python 包：`pyproj`、`pyserial`

## 安装

### 从 carplannning_workspace 子模块构建

```bash
cd ~/ros2_ws/workspace
git clone --recurse-submodules https://github.com/ana52070/carplannning_workspace.git
cd rtk_um982
source /opt/ros/humble/setup.bash
colcon build
```

### 独立编译

```bash
cd ~/ros2_ws/src
git clone https://github.com/ana52070/um982_ros2_humble_driver.git um982_ros2_driver

# 安装依赖
sudo apt install ros-humble-tf-transformations python3-pyproj python3-serial

# 编译
cd ~/ros2_ws
colcon build --packages-select um982_ros2_driver
source install/setup.bash
```

## 使用

### 1. 配置 UM982 设备

使用 UPrecise（仅限 Windows）或其他串口工具连接设备，发送以下指令：

```
config com3 115200
PVTSLNA com3 0.05
GPHPR com3 0.05
BESTNAVA com3 0.05
```

> 以上配置 COM3 以 115200 波特率输出三种语句，频率 0.05s (20Hz)。

### 2. 启动驱动

```bash
# 使用 launch 文件
ros2 launch um982_ros2_driver um982_ros2_driver.launch.py port:=/dev/ttyUSB1 baud:=921600

# 或直接运行节点
ros2 run um982_ros2_driver um982_node --ros-args -p port:=/dev/ttyUSB1 -p baud:=921600
```

## 参数

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `port` | string | `/dev/ttyUSB0` | 串口设备路径 |
| `baud` | int | `921600` | 波特率 |
| `frame_id` | string | `gps` | GPS 消息 frame ID |
| `child_frame_id` | string | `base_link` | 里程计消息子 frame ID |
| `publish_rate` | double | `20.0` | 发布频率 (Hz) |
| `invert_heading` | bool | `false` | 双天线安装反序时设为 true |

## 发布话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `gps/fix` | `sensor_msgs/NavSatFix` | WGS84 经纬度/海拔，含 position_covariance（用于精度分级） |
| `gps/utmpos` | `nav_msgs/Odometry` | UTM XY 坐标 + 双天线航向（pose.orientation） + 速度（twist） |

## 精度分级

UM982 驱动将 `PVTSLNA` 中的 `bestpos_*std` 写入 `position_covariance[0]`（lat_std²）和 `position_covariance[4]`（lon_std²）。可据此进行 RTK 精度分级：

| 等级 | Cov_H (m²) | 水平精度 | 导航可用 |
|------|-----------|---------|---------|
| RTK_FIXED | < 0.001 | < 3cm | ✅ |
| RTK_GOOD | < 0.01 | < 10cm | ✅ |
| RTK_FLOAT | < 0.25 | < 50cm | ⚠️ |
| DGPS | < 4.0 | < 2m | ❌ |
| SPP | ≥ 4.0 | ≥ 2m | ❌ |

> ⚠️ 注意：`NavSatFix.status.status` 在 UM982 驱动中反映的是 `$GNHPR` 的航向质量，并非定位精度。定位精度应通过 `position_covariance` 判定。详见 `test_python/gps_monitor.py`。

## 协议说明

| 语句 | 校验方式 | 内容 |
|------|---------|------|
| `#PVTSLNA` | CRC32 | `bestpos_lat`, `bestpos_lon`, `bestpos_hgt`, `bestpos_latstd`, `bestpos_lonstd`, `bestpos_hgtstd` |
| `$GNHPR` | NMEA XOR | 双天线 `heading`, `pitch`, `roll`, `quality` |
| `#BESTNAVA` | CRC32 | `vel_hor`, `vel_head`, `vel_vert` |

UTM 区域变换器在收到首次定位后初始化，并在会话期间保持不变。

## 许可

GPL License

## 致谢

- 基于 [UM982Driver](https://github.com/sunshineharry/UM982Driver) 开发
- 上游参考：[ironoa/um982_ros2_driver](https://github.com/ironoa/um982_ros2_driver)
- 教程视频：[Ocean Exploration Lab](https://www.youtube.com/watch?v=jqYMHWi4KoI&list=PLlxhE8mLdQdHq4C_DjIz_UhQR9dJWjFJM)
