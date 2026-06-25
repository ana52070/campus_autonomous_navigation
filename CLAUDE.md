# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Git Submodule Structure

Three packages are **git submodules** (not inlined source). The rest are inlined in this repo.

```bash
# Clone with all submodules
git clone --recurse-submodules https://github.com/ana52070/carplannning_workspace.git

# Update submodules after switching branches or pulling
git submodule update --init --recursive
```

| Path | Remote | Branch |
|------|--------|--------|
| `carplanning_code/src/` | `github.com/ana52070/carplanning_code` | `hardware` |
| `rtk_um982/src/um982_ros2_driver/` | `github.com/ana52070/um982_ros2_humble_driver` | (default) |
| `fastlio2/src/FASTLIO2_ROS2/` | `github.com/ana52070/FASTLIO2_ROS2` | (default) |

When working on submodule code, `cd` into the submodule directory first -- changes committed there update the submodule pointer in the parent repo.

## Workspace Layout

This git repo lives at `/home/ubuntu/ros2_ws/workspace/`. The parent directory `/home/ubuntu/ros2_ws/` also contains:

| Directory | Purpose |
|-----------|---------|
| `Livox_SDK2/` | Pre-built Livox SDK2 (C library for Livox LiDAR communication) |
| `install_package/py_install/` | Python dependency install scripts |
| `mylogs/` | Navigation test logs and `nav_motor.py` (motor test script) |
| `zip_source/` | Source zip archives (`livox_ros_driver2_v1.2.5.zip`, `Livox_SDK2_v1.3.0.zip`) |
| `workspace_bf/` | Backup/snapshot of the workspace (not actively used) |
| `workspace/` | **The active git repository** (this directory) |

The `workspace/docs/` directory contains rendered HTML documentation (`PROJECT_OVERVIEW.html`, `NAV2_CONFIG_GUIDE.html`) generated from the Markdown files in `carplanning_code/src/docs/`.

> **Note:** The `README.md` files describe an older configuration: they reference the Jetson Xavier NX (the current platform is an Intel N100), mention EKF as part of bringup (it is **not** — `bringup.launch.py` uses a static `map→odom` identity), and instruct manual `livox_to_pc2.py` execution (the C++ `livox_to_pc2` node is now auto-launched). Trust this CLAUDE.md and the actual launch files over the READMEs for current behavior.

## Overview

This is a ROS2 workspace for an autonomous mobile robot (Yahboom/CarPlanning chassis, currently **Intel N100**; READMEs still reference the older Jetson Xavier NX). It contains **six** independent colcon sub-workspaces, each with its own `src/`, `build/`, `install/`, and `log/` directories:

| Directory | Package | Language | Purpose |
|-----------|---------|----------|---------|
| `myslam_car/` | `myslam_car_driver` | Python | Chassis driver + keyboard teleop + static TF |
| `livox/` | `livox_ros_driver2` | C++ | Livox LiDAR driver (HAP / MID360) |
| `rtk_um982/` | `um982_ros2_driver` | Python | UM982/UM980 RTK GPS driver |
| `fastlio2/` | `fastlio2`, `hba`, `pgo`, `localizer`, `interface` | C++ | FAST-LIO2 LiDAR-inertial odometry + loop closure + localization |
| `spatio_temporal/` | `spatio_temporal_voxel_layer` | C++ | STVL 3D costmap plugin for Nav2 (OpenVDB-based) |
| `carplanning_code/` | `carplanning_code` | Config-only | Orchestration: launch files, YAML configs, relay/diagnostic scripts |

Target ROS2 distro: **Humble** (Ubuntu 22.04).

> **Detailed architecture:** The `carplanning_code/src/CLAUDE.md` contains in-depth documentation of the navigation stack data flow, node startup order, and known issues. Read it for any non-trivial work on the navigation pipeline.

---

## Build Commands

Each sub-workspace must be built independently in the correct order (dependencies first). Source the ROS2 environment first.

```bash
source /opt/ros/humble/setup.bash

# 1. Chassis driver (no external deps)
cd myslam_car && colcon build && cd ..

# 2. Livox LiDAR driver (uses custom build.sh)
cd livox/src/livox_ros_driver2
./build.sh humble      # or ROS2 for Foxy
cd ../../..

# 3. RTK GPS driver (no external deps)
cd rtk_um982 && colcon build && cd ..

# 4. Spatio-temporal voxel layer (OpenVDB -- slow first build, ~5-10 min)
cd spatio_temporal && colcon build --packages-select spatio_temporal_voxel_layer && cd ..

# 5. FAST-LIO2 (depends on livox_ros_driver2 custom msg interfaces)
source livox/install/setup.bash
cd fastlio2 && colcon build && cd ..

# 6. Carplanning orchestration (depends on spatio_temporal_voxel_layer headers)
source spatio_temporal/install/setup.bash
cd carplanning_code && colcon build --packages-select carplanning_code && cd ..
```

After building, source all install overlays before running nodes:
```bash
source /opt/ros/humble/setup.bash
source myslam_car/install/setup.bash
source livox/install/setup.bash
source rtk_um982/install/setup.bash
source spatio_temporal/install/setup.bash
source fastlio2/install/setup.bash
source carplanning_code/install/setup.bash
```

**Incremental builds (single package):**

```bash
# Rebuild only the chassis driver after editing
cd myslam_car && colcon build --packages-select myslam_car_driver && cd ..

# Rebuild only carplanning_code (e.g., after editing launch files)
source spatio_temporal/install/setup.bash
cd carplanning_code && colcon build --packages-select carplanning_code && cd ..

# Use symlink install for Python-only packages to skip rebuild on script changes
cd myslam_car && colcon build --symlink-install && cd ..
```

**First-time Livox SDK2 build (outside the workspace):**

```bash
cd /home/ubuntu/ros2_ws/Livox_SDK2
mkdir -p build && cd build
cmake .. && make -j$(nproc)
sudo make install
# This installs liblivox_sdk_shared.so to /usr/local/lib
```

---

## Running Nodes

### Full bringup (hardware)

```bash
# Start everything: chassis + LiDAR + GPS + FAST-LIO2 + Nav2
ros2 launch carplanning_code bringup.launch.py
```

This single launch command starts all nodes with proper startup order and timing delays (see `carplanning_code/src/launch/bringup.launch.py` for exact sequencing):

1. Chassis driver (immediate)
2. Static TF publishers: `map -> odom` (identity), `base_link -> gps`, `base_link -> livox_frame` (immediate)
3. LiDAR driver (2s delay)
4. RTK GPS driver (2s delay)
5. FAST-LIO2 LiDAR-inertial odometry (4s delay)
6. LIO covariance relay (5s delay)
7. Livox CustomMsg -> PointCloud2 converter (5s delay, C++ node)
8. wait_for_tf blocks until `odom -> base_link` TF is available, then triggers Nav2

### Individual nodes

```bash
# Chassis driver (serial port defaults to /dev/ttyUSB0)
ros2 run myslam_car_driver driver_node

# Static TF publisher (IMU, laser, wheel frames)
ros2 run myslam_car_driver robot_static_tf_pub_node

# Keyboard teleop
ros2 run myslam_car_driver keyboard_node

# RTK GPS driver (serial port defaults to /dev/ttyUSB1)
ros2 launch um982_ros2_driver um982_ros2_driver.launch.py port:=/dev/ttyUSB1 baud:=921600

# Livox LiDAR (ROS2, MID360 example)
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# FAST-LIO2 LiDAR-inertial odometry
ros2 launch fastlio2 lio_launch.py
```

### Utility scripts (in `test_python/`)

```bash
# Drive forward exactly N meters using wheel odometry (simple version)
python3 test_python/goto.py

# Drive to exact pose with PID closed-loop control (more precise)
python3 test_python/move_exact.py

# GPS RTK quality monitor -- real-time precision grading, drift analysis, CSV logging
python3 test_python/gps_monitor.py --rate 2.0 --csv gps_log.csv
```

### Isolated debugging (single node)

When diagnosing issues, test nodes in isolation before running the full bringup:

```bash
# 1. Source only the workspaces needed for the node under test
source /opt/ros/humble/setup.bash
source myslam_car/install/setup.bash   # for chassis driver

# 2. Run just the chassis driver to verify serial/odometry
ros2 run myslam_car_driver driver_node --ros-args -p serial_port:=/dev/ttyUSB0

# 3. Verify topics in another terminal
ros2 topic echo /odom
ros2 topic hz /imu/data_raw

# 4. For Livox LiDAR testing (needs Livox SDK + livox overlay)
source livox/install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# 5. For FAST-LIO2 testing (needs LiDAR running)
source fastlio2/install/setup.bash
ros2 launch fastlio2 lio_launch.py

# 6. For Nav2-only testing (no hardware, using rosbag playback)
source spatio_temporal/install/setup.bash
source carplanning_code/install/setup.bash
ros2 launch nav2_bringup navigation_launch.py params_file:=<path_to_nav2_params.yaml>
```

---

## Architecture

### Full-system TF tree

```
map ══(static identity)══► odom ──(chassis wheel odom)──► base_footprint ──► base_link
                                                                                   │
                                                ┌──────────────────────────────────┤
                                                │                                  │
                                          livox_frame                            gps
                                       (LiDAR frame,                          (GPS antenna
                                        x=0.14, z=0.26)                       x=-0.14, z=0.12)
```

- `map -> odom`: **Static identity transform** (`0 0 0 0 0 0`), published by `static_transform_publisher` in bringup. FAST-LIO2 publishes its odometry in the `odom` frame, and since `map` is identity with `odom`, the LiDAR odometry effectively serves as the global localization.
- `odom -> base_footprint`: chassis driver publishes this from wheel odometry
- `base_link -> livox_frame` / `base_link -> gps`: static transforms published by bringup launch

### Data flow (simplified)

```
Livox Mid-360 (/livox/lidar, CustomMsg)
    ├──► FAST-LIO2 (tightly coupled with /livox/imu) -> /fastlio2/lio_odom (in odom frame)
    │         └──► map <-> odom (static identity) => LiDAR odometry IS global pose
    │
    └──► livox_to_pc2 (C++ node, auto-launched) -> /livox/pointcloud2
              └──► STVL 3D costmap layer -> Nav2 costmap -> Navfn + DWB -> /cmd_vel -> Chassis
```

The system currently has a **single localization pipeline**:

- **FAST-LIO2** (primary): LiDAR-inertial odometry, publishes `/fastlio2/lio_odom` in the `odom` frame. Since `map -> odom` is a static identity, the LIO odometry directly provides the robot's global pose for Nav2 navigation.

**GPS is NOT fused** for localization in the current bringup. The RTK GPS driver publishes `/gps/fix` and `/gps/utmpos`, but neither `robot_localization` (EKF) nor `navsat_transform_node` are launched. GPS topics are available for monitoring/diagnostics only.

**Chassis wheel odometry** (`/odom`) publishes the `odom -> base_footprint` TF only. It is NOT fused with FAST-LIO2.

### Future: EKF-based GPS fusion

The configuration files for EKF-based GPS fusion exist but are **not currently loaded** by bringup:

- `carplanning_code/src/config/ekf.yaml` -- EKF node parameters (tuned for N100, 10 Hz)
- `carplanning_code/src/launch/localization.launch.py` -- standalone launch file for `robot_localization ekf_node`

To enable GPS fusion, these would need to be integrated into bringup (launching EKF + navsat_transform_node), and the static identity `map -> odom` would be replaced with EKF-published transforms.

### Published Topics (chassis driver, 10 Hz)

| Topic | Type | Notes |
|-------|------|-------|
| `/odom` | `nav_msgs/Odometry` | Wheel odometry |
| `/imu/data_raw` | `sensor_msgs/Imu` | Raw IMU (no orientation estimate) |
| `/imu/mag` | `sensor_msgs/MagneticField` | Magnetometer |
| `/vel_raw` | `geometry_msgs/Twist` | Encoder-derived velocity in ROS frame |
| `/voltage` | `std_msgs/Float32` | Battery voltage |
| `/joint_states` | `sensor_msgs/JointState` | Wheel joint angles |

### Published Topics (RTK GPS driver, 20 Hz default)

| Topic | Type | Notes |
|-------|------|-------|
| `gps/fix` | `sensor_msgs/NavSatFix` | WGS84 lat/lon/alt with covariance |
| `gps/utmpos` | `nav_msgs/Odometry` | UTM XY position + orientation (from dual-antenna heading) |

### Published Topics (FAST-LIO2)

| Topic | Type | Notes |
|-------|------|-------|
| `/fastlio2/lio_odom` | `nav_msgs/Odometry` | LiDAR-inertial odometry, **covariance = 0!** |
| `/fastlio2/registered_cloud` | `sensor_msgs/PointCloud2` | Registered pointcloud in odom frame |

### Hardware Coordinate Quirk

The Yahboom Rosmaster chassis has a non-standard axis mapping. The `set_car_motion(vy, vx, vz)` API takes arguments in `(y, x, z)` order, and the physical axes are inverted relative to ROS convention:

```python
# cmd_vel_callback: sends negated and swapped axes to hardware
self.car.set_car_motion(-vy_ros, -vx_ros, angular_ros)

# pub_data: inverse mapping for encoder readback
vx_ros = -vy_hw
vy_ros = -vx_hw
angular_ros = angular_hw
```

Do not change this mapping without re-validating physical motion against RViz display.

### UM982 Serial Protocol

`um982.py` parses three sentence types from the GPS receiver:
- `#PVTSLNA` -- position fix (lat/lon/alt + std devs), uses CRC32
- `$GNHPR` -- dual-antenna heading/pitch/roll, uses NMEA XOR checksum
- `#BESTNAVA` -- velocity, uses CRC32

The serial reader wraps `pyserial` in `io.BufferedReader(buffer_size=4096)` to batch syscalls. The UTM zone transformer is initialized from the first fix and remains fixed for the session.

### Livox LiDAR Driver

- LiDAR IP and network ports are configured in JSON files under `livox/src/livox_ros_driver2/config/`.
- Default host IP assumed to be `192.168.1.5`; LiDAR default `192.168.1.100`.
- `xfer_format` parameter: `0` = Livox PointXYZRTLT, `1` = Livox CustomMsg (used by FAST-LIO2), `2` = standard PCL PointXYZI.
- If `liblivox_sdk_shared.so` cannot be found at runtime: `export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:/usr/local/lib`.

### FAST-LIO2

FAST-LIO2 is a computationally efficient LiDAR-inertial odometry system using an iterated extended Kalman filter (IESKF) and an incremental kd-tree (ikd-Tree) for map management. The `fastlio2/` workspace contains five packages:

| Package | Purpose |
|---------|---------|
| `fastlio2` | Core SLAM: IESKF + ikd-Tree, publishes `/fastlio2/lio_odom` |
| `hba` | Hierarchical BA (bundle adjustment) for loop closure with GTSAM |
| `pgo` | Pose graph optimization for loop closure with GTSAM |
| `localizer` | ICP-based global localization against a prior map |
| `interface` | Shared ROS2 msg/srv definitions for inter-package communication |

Key config (`fastlio2/config/lio.yaml`), tuned for Intel N100:
- LiDAR topic: `/livox/lidar` (CustomMsg format)
- IMU topic: `/livox/imu`
- `body_frame: base_link`, `world_frame: odom`
- LiDAR extrinsic: `t_il: [-0.011, -0.02329, 0.04412]` (translation from IMU to LiDAR)
- Downsampling: `lidar_filter_num: 10` (keep 1/10 points), `scan_resolution: 0.3`
- IESKF: `ieskf_max_iter: 3`, `near_search_num: 3`
- Map limits: `cube_len: 100`, `det_range: 30`

### Spatio-Temporal Voxel Layer (STVL)

A Nav2 costmap plugin that uses OpenVDB for efficient 3D volumetric obstacle representation with temporal decay. Observes `/livox/pointcloud2` in `map` frame. Configured via `carplanning_code/src/config/nav2_params.yaml`.

### Carplanning orchestration (`carplanning_code/`)

A configuration-only package that integrates all drivers and the Nav2 stack. See `carplanning_code/src/CLAUDE.md` for full details on:
- Node startup order and timing (with delays)
- Known issues and diagnostic procedures

Deeper documentation lives in `carplanning_code/src/docs/`:
- `01_PROJECT_OVERVIEW.md` -- Hardware specs, sensor positions, parameter reference
- `03_CURRENT_ISSUES.md` -- Active bugs with verification steps
- `04_DRIFT_DIAGNOSIS_AND_FIX.md` -- Drift-specific debugging

### Relay and Utility Scripts

| Script | Function | Status |
|--------|----------|--------|
| `carplanning_code/src/scripts/lio_odom_relay.py` | Copies `/fastlio2/lio_odom` -> `/lio_odom/relay`, injecting covariance (FAST-LIO2 outputs zeros) | Auto-launched by bringup. Currently has **no consumer** -- no EKF node is running to subscribe to `/lio_odom/relay`. It is dead output in the current configuration. |
| `carplanning_code/src/scripts/livox_to_pc2.py` | Legacy Python version of Livox CustomMsg -> PointCloud2 converter | **Not used.** Bringup (line 118-125) auto-launches the C++ `livox_to_pc2` node (`Node(package='carplanning_code', executable='livox_to_pc2')`) instead. The C++ executable is built by `carplanning_code`'s CMakeLists.txt. Keep the Python script for reference/debugging only. |
| `carplanning_code/src/scripts/covariance_relay.py` | Legacy: injects covariance into wheel `/odom` + `/imu/data_raw`. Used in pre-FAST-LIO2 EKF v2. | Not used in current bringup. |
| `carplanning_code/src/scripts/wait_for_tf.py` | Blocks until `odom -> base_link` TF is available, used in bringup to delay Nav2 launch | Auto-launched by bringup |
| `carplanning_code/src/scripts/drift_monitor.py` | Detects static drift by tracking position/heading variance over a sliding window | Diagnostic only |

### Diagnostic Commands

```bash
# EKF real-time probe (topic frequencies, delays, TF health, GPS quality)
# NOTE: Only useful when EKF is running (currently it is not loaded by bringup)
python3 carplanning_code/src/scripts/ekf_probe.py --rate 2.0

# One-shot diagnostic snapshot
bash carplanning_code/src/scripts/ekf_quick_check.sh

# Launch all diagnostics together
# NOTE: ekf_diagnostic.launch.py assumes EKF is running -- adjust if using identity-map-only mode
ros2 launch carplanning_code ekf_diagnostic.launch.py

# GPS RTK quality monitor (real-time precision grading + drift analysis + CSV)
python3 test_python/gps_monitor.py --rate 2.0 --csv gps_log.csv

# Send navigation goal
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 5.0, y: -1.0, z: 0.0}, \
   orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}"
```

---

## Key Parameters

### Chassis driver (`carplanning_driver.py`)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `serial_port` | `/dev/ttyUSB0` | STM32 serial device |
| `car_type` | `X3` | `X3`/`X1` (diff-drive) or `R2` (mecanum) |
| `imu_link` | `imu_link` | IMU frame ID |
| `xlinear_limit` | `1.0` m/s | Forward velocity clamp |
| `ylinear_limit` | `1.0` m/s | Lateral velocity clamp |
| `angular_limit` | `5.0` rad/s | Angular velocity clamp |

### RTK GPS driver (`um982_ros2_driver`)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `port` | `/dev/ttyUSB1` | GPS serial device |
| `baud` | `115200` | Baud rate (device may need 921600) |
| `publish_rate` | `20.0` Hz | Publishing frequency |
| `invert_heading` | `false` | Negate heading sign if antenna order is reversed |

### EKF (exists but NOT loaded by bringup)

The file `carplanning_code/src/config/ekf.yaml` contains `robot_localization` EKF parameters tuned for N100 (10 Hz, differential mode). The standalone launch file `carplanning_code/src/launch/localization.launch.py` can launch it, but it is **not included** in `bringup.launch.py`. GPS fusion via `navsat_transform_node` is similarly not configured in the current bringup.

---

## Critical Gotchas

- **`map -> odom` is static identity** -- There is no EKF providing global corrections. FAST-LIO2 drift is not bounded by GPS. The robot's global pose is purely LiDAR-inertial odometry. Accumulated drift will eventually cause navigation errors on long runs.
- **FAST-LIO2 outputs covariance = 0** -- `lio_odom_relay.py` injects covariance and publishes to `/lio_odom/relay`, but the relay has no consumer (no EKF node). It is dead output in the current configuration.
- **GPS is published but not fused** -- The RTK GPS driver publishes `/gps/fix` and `/gps/utmpos`, but no node consumes them for localization. GPS data is available for monitoring only.
- **Rviz2 may be CPU-heavy on N100** -- The N100 is x86 with more headroom than a Jetson Xavier NX, but running Rviz2 alongside all navigation nodes can still cause frame drops. Consider running Rviz2 remotely on another machine if performance degrades.
- **Build order matters** -- `fastlio2` depends on `livox_ros_driver2` custom messages; `carplanning_code` depends on `spatio_temporal_voxel_layer` headers. Source the respective install overlays before building dependents.
- **`use_odometry_yaw: false` in navsat.yaml** (if/when EKF is enabled) -- the UM982 dual antennas provide absolute heading; setting this to `true` loses the GPS heading reference and uses EKF's internally propagated yaw.

---

## N100 Performance Notes

The Intel N100 (x86, quad-core) has more compute headroom than the previous Jetson Xavier NX platform, but CPU contention can still occur when all nodes run simultaneously.

Key optimizations already applied:
- **FAST-LIO2**: `lidar_filter_num: 10` (keep 1/10 points), `scan_resolution: 0.3`, `ieskf_max_iter: 3`, `cube_len: 100`, `det_range: 30`
- **Nav2**: Global frequency limits in `nav2_params.yaml` (controller, planner, costmap rates tuned for real-time performance)
- **STVL**: `voxel_size` and observation buffer tuned for onboard processing

Further tuning options (apply incrementally):

```bash
# 1. Switch to CycloneDDS -- often 20-30% lower CPU than default FastRTPS
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# 2. Pin critical nodes to specific CPU cores
taskset -c 0-1 ros2 run nav2_controller controller_server --ros-args ...
taskset -c 2-3 ros2 run fastlio2 fastlio_mapping --ros-args ...

# 3. Reduce STVL resolution (cuts 75% voxel count)
# Edit nav2_params.yaml -> spatio_temporal_voxel_layer.voxel_size: 0.05 -> 0.1

# 4. Reduce Rviz2 update rate (or run remotely)
# Edit rviz config: lower Global Options -> Fixed Frame rate
```

---

## Known Issues

Detailed diagnosis and step-by-step verification procedures live in `carplanning_code/src/docs/03_CURRENT_ISSUES.md`. Summary of active problems:

1. **Costmap rotation / spiral distortion** -- Under navigation, obstacles in the costmap appear rotated relative to reality, causing DWB to find no valid trajectories. Likely TF yaw chain issue (LiDAR-imu extrinsic calibration or `odom -> base_link` yaw drift). Status: unresolved.

2. **No GPS fusion means unbounded drift** -- FAST-LIO2 drift accumulates over time/distance with no absolute correction. The EKF + navsat_transform configuration exists (`ekf.yaml`, `localization.launch.py`) but is not yet integrated into bringup. On long autonomous runs, the robot's global pose will deviate from reality.

3. **Static drift without RTK fix** -- When GPS quality is DGPS (not RTK FIX), position may slowly drift. This resolves once RTK fix is achieved.

4. **Navigation spin-loop** -- Robot repeatedly spin/backup/wait recovery behaviors. This is a symptom of issue #1 (costmap rotation), not an independent bug.

Read `carplanning_code/src/docs/04_DRIFT_DIAGNOSIS_AND_FIX.md` for drift-specific debugging steps.
