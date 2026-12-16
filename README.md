# FAST-LIVO2 (ROS 2 port)

## FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry

**This fork is a ROS 2 (Humble) port.** It also aligns the world frame with gravity and limits the memory of the visual
map. See [Changes in this fork](#6-changes-in-this-fork) for the full list. The original ROS 1 version is
[hku-mars/FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2).

### 📢 News

- 🔓 **2025-01-23**: Code released!  
- 🎉 **2024-10-01**: Accepted by **T-RO '24**!  
- 🚀 **2024-07-02**: Conditionally accepted.

### 📬 Contact

For further inquiries or assistance, please contact [zhengcr@connect.hku.hk](mailto:zhengcr@connect.hku.hk).

## 1. Introduction

FAST-LIVO2 is an efficient and accurate LiDAR-inertial-visual fusion localization and mapping system, demonstrating significant potential for real-time 3D reconstruction and onboard robotic localization in severely degraded environments.

**Developer**: [Chunran Zheng 郑纯然](https://github.com/xuankuzcr)

<div align="center">
    <img src="pics/Framework.png" width = 100% >
</div>

### 1.1 Related video

Our accompanying video is now available on [**Bilibili**](https://www.bilibili.com/video/BV1Ezxge7EEi) and [**YouTube**](https://youtu.be/6dF2DzgbtlY).

### 1.2 Related paper

[FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry](https://arxiv.org/pdf/2408.14035)  

[FAST-LIVO2 on Resource-Constrained Platforms](https://arxiv.org/pdf/2501.13876)  

[FAST-LIVO: Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry](https://arxiv.org/pdf/2203.00893)

[FAST-Calib: LiDAR-Camera Extrinsic Calibration in One Second](https://www.arxiv.org/pdf/2507.17210)

### 1.3 Our hard-synchronized equipment

We open-source our handheld device, including CAD files, synchronization scheme, STM32 source code, wiring instructions, and sensor ROS driver. Access these resources at this repository: [**LIV_handhold**](https://github.com/xuankuzcr/LIV_handhold).

### 1.4 Our associate dataset: FAST-LIVO2-Dataset
Our associate dataset [**FAST-LIVO2-Dataset**](https://connecthkuhk-my.sharepoint.com/:f:/g/personal/zhengcr_connect_hku_hk/ErdFNQtjMxZOorYKDTtK4ugBkogXfq1OfDm90GECouuIQA?e=KngY9Z) used for evaluation is also available online. These are ROS 1 bags — convert them to rosbag2 (e.g. with `rosbags-convert`) before use.

### 1.5 Our LiDAR-camera calibration method
The [**FAST-Calib**](https://github.com/hku-mars/FAST-Calib) toolkit is recommended. Its output extrinsic parameters can be directly filled into the YAML file. 

## 2. Prerequisites

### 2.1 Ubuntu and ROS 2

Tested on Ubuntu 22.04 with ROS 2 Humble ([installation](https://docs.ros.org/en/humble/Installation.html)), plus:

```bash
sudo apt install \
  ros-humble-pcl-conversions ros-humble-cv-bridge ros-humble-tf2-ros \
  ros-humble-nav-msgs ros-humble-visualization-msgs
```

### 2.2 PCL && Eigen && OpenCV && Boost && OpenMP

```bash
sudo apt install libpcl-dev libeigen3-dev libopencv-dev libopencv-contrib-dev libboost-all-dev libomp-dev
```

PCL>=1.8, Eigen>=3.3.4, OpenCV>=4.2 — all satisfied by the Ubuntu 22.04 packages.

### 2.3 Sophus and Vikit — bundled, nothing to install

Upstream asked you to install Sophus system-wide and to clone `rpg_vikit` into your catkin workspace. Neither is needed
here:

- `thirdparty/vikit_common` is an `ament_cmake` port of `rpg_vikit`'s `vikit_common` (the camera models and math
  helpers). It also bundles and exports the old **non-templated** Sophus (`strasdat/Sophus` @ `a621ff2`) that vikit and
  FAST-LIVO2 are written against, so a system Sophus is neither required nor used.
- `vikit_ros` is gone entirely. Its only use was the camera loader, which is now
  [`include/utils/camera_loader.h`](include/utils/camera_loader.h) reading the node's `camera.*` parameters.

### 2.4 Livox messages

The node depends on a **ROS 2 `livox_ros_driver` interface package** providing `livox_ros_driver/msg/CustomMsg`. It is a
hard dependency even if you only run a non-Livox LiDAR, because the message type is named in the code. Upstream vendored
plain C++ headers for it (`include/livox_ros_driver/*.h`); that does not work under ROS 2, which needs generated
typesupport to deserialize the message — so those headers were deleted and the real package is used instead. Any ROS 2
`livox_ros_driver` package with `CustomMsg` will do; in this workspace the one vendored in the `faster-lio` submodule
(`thirdparty/faster-lio/thirdparty/livox_ros_driver`) is reused so there is a single definition rather than two that can
drift apart.

## 3. Build

The package is `ament_cmake` and builds with colcon. **colcon does not descend into a package directory**, so the
vendored `thirdparty/vikit_common` has to be moved next to `fast_livo` in the workspace rather than left nested inside
it:

```bash
mkdir -p ~/ros2_ws/src
cp -r FAST-LIVO2 ~/ros2_ws/src/fast_livo
cp -r <path-to>/livox_ros_driver ~/ros2_ws/src/livox_ros_driver

mv ~/ros2_ws/src/fast_livo/thirdparty/vikit_common ~/ros2_ws/src/vikit_common
rm -rf ~/ros2_ws/src/fast_livo/thirdparty

cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

`docker/lunarleaper-state-estimation/fast-livo2/Dockerfile` in `lunarleaper-rsl` does exactly this and is the reference
build.

Build options:

- `-DFAST_LIVO_NATIVE_ARCH=ON` — add `-march=native` / `-mcpu=native -mtune=native -ffast-math`. Upstream did this
  unconditionally, which is wrong whenever the binary is built somewhere other than where it runs (Docker images, CI,
  cross-builds for the Pi, a different NUC generation). **Off by default**; turn it on only for a build on the target
  machine itself. The `ARM_ARCH` / `X86_ARCH` defines still follow `CMAKE_SYSTEM_PROCESSOR` either way.
- mimalloc is used if `find_package(mimalloc)` succeeds, otherwise silently skipped (unchanged from upstream).

After the build you get `fastlivo_mapping` in `install/fast_livo/lib/fast_livo` (runnable with `ros2 run`) and the
`config/` directory in `install/fast_livo/share/fast_livo`.

## 4. Run

`fastlivo_mapping` is a normal ROS 2 node (node name `laserMapping`). All configuration comes from the node's parameter
interface:

```bash
ros2 run fast_livo fastlivo_mapping --ros-args --params-file /path/to/your_params.yaml
```

Then play a rosbag2 in another terminal with `ros2 bag play`.

### 4.1 Parameter files

**The `config/*.yaml` files shipped here are still the upstream ROS 1 `rosparam` format and cannot be passed to
`--params-file`.** They are kept for their values (extrinsics, per-dataset tuning). A ROS 2 params file mirrors their
layout, but the whole thing must be wrapped in the ROS 2 preamble, and nested keys become dot-separated parameter names
(`common: {lid_topic: ...}` → `common.lid_topic`):

```yaml
/**:
  ros__parameters:
    common:
      lid_topic: /livox/lidar
      imu_topic: /livox/imu
      img_topic: /left_camera/image
      img_en: 1
      lidar_en: 1
    camera:
      cam_model: Pinhole
      cam_width: 640
      cam_height: 400
      cam_fx: 401.28
      # ...
    preprocess:
      lidar_type: 1
      scan_line: 6
      blind: 0.8
    # ...
```

Three things to watch when converting a `config/*.yaml` by hand:

- **The camera block moved into the same file.** Upstream loaded `config/camera_*.yaml` into the node's private ROS 1
  namespace and read it through `vikit_ros`. Here the camera model is read from `camera.*` parameters on the node, so
  the contents of `camera_pinhole.yaml` & co. belong under a `camera:` key in the params file.
- **Types are strict.** ROS 2 has no float parameter type, so everything upstream declared as `float` is declared as a
  `double`. Write `sigma_num: 3.0`, not `3` — an int where a double is declared is a hard failure at startup. This bites
  on `lio.sigma_num`, `vio.img_point_cov`, `vio.outlier_threshold`, `debug.plot_time` and `local_map.sliding_thresh`.
  `lio.layer_init_num` is the one integer array (`[5, 5, 5, 5, 5]`).
- **Topics are absolute, outputs are relative.** `common.lid_topic` / `common.imu_topic` / `common.img_topic` are used
  verbatim, while every publisher uses a relative name and therefore lands under the node's namespace.

A complete, working example for a Hesai + VectorNav + OAK-D rig is
`config/fast_livo2/hesai_vectornav_oak.yaml` in
`lunarleaper-state-estimation`.

### 4.2 Namespacing

Because the publishers are relative now, a namespace remap gives the whole estimator its own subtree — which is how it
runs in this workspace:

```bash
ros2 run fast_livo fastlivo_mapping --ros-args \
  --remap __ns:=/fast_livo2 \
  --params-file .../hesai_vectornav_oak.yaml
```

### 4.3 Topics

Published (shown without namespace):

| topic | type | notes |
| --- | --- | --- |
| `cloud_registered` | `sensor_msgs/msg/PointCloud2` | world cloud; RGB-coloured in LIVO mode |
| `aft_mapped_to_init` | `nav_msgs/msg/Odometry` | the estimated pose, in the **IMU** frame |
| `path` | `nav_msgs/msg/Path` | |
| `rgb_img` | `sensor_msgs/msg/Image` | visual-map debug view; LIVO mode only |
| `mavros/vision_pose/pose` | `geometry_msgs/msg/PoseStamped` | |
| `cloud_effected` | `sensor_msgs/msg/PointCloud2` | only with `publish.pub_effect_point_en` |
| `planes` | `visualization_msgs/msg/MarkerArray` | only with `publish.pub_plane_en` |
| `LIVO2/imu_propagate` | `nav_msgs/msg/Odometry` | only with `uav.imu_rate_odom` |

`Laser_map`, `cloud_visual_sub_map_before`, `visualization_marker`, `planner_normal`, `voxels`, `dyn_obj`,
`dyn_obj_removed` and `dyn_obj_dbg_hist` are advertised but never published to — dead publishers inherited from
upstream, kept so the port stays a diff of the original.

Subscriptions use `rclcpp::SensorDataQoS()` (best effort, keep-last 200 for LiDAR and images, 2000 for IMU), which is
compatible with both reliable and best-effort publishers. The LiDAR subscription is `livox_ros_driver/msg/CustomMsg`
when `preprocess.lidar_type` is `AVIA` (1) and `sensor_msgs/msg/PointCloud2` otherwise, decided at startup.

The node also **always** broadcasts `camera_init` → `aft_mapped` on `/tf`; there is no option to disable it. Keep that
in mind if something else in your system owns that edge.

### 4.4 Output files

Everything the node writes — `Log/pcd/`, `Log/image/`, `Log/result/`, `Log/Colmap/` and the debug matrices — goes to a
path relative to `ROOT_DIR`, which CMake bakes in as the **source** directory at build time. Keep the source tree and
its existing `Log/` subdirectories around if you enable `pcd_save.pcd_save_en`,
`image_save.img_save_en` or `evo.pose_output_en`; the node does not create the directories itself.

## 5. License

The source code of this package is released under the [**GPLv2**](http://www.gnu.org/licenses/) license. For commercial use, please contact me at <zhengcr@connect.hku.hk> and Prof. Fu Zhang at <fuzhang@hku.hk> to discuss an alternative license.

## 6. Changes in this fork

Most of the diff is the port from ROS 1 to ROS 2. Two changes affect the estimate itself: the world frame is aligned with
gravity, and old visual map points are deleted.

### 6.1 Estimator

**Gravity-aligned world frame.** The z-axis of `camera_init` points up, also when the robot starts on a slope. Upstream
uses the orientation of the IMU at startup as the world frame, so a tilted start gives a tilted trajectory and map. The
direction of gravity comes from the averaged accelerometer readings during initialization, so keep the robot still until
it is done.

**Visual map with limited memory.** Upstream never deletes a visual map point, and every point keeps the camera images it
was seen in. Memory grew by about 0.5 GB per minute (640×400 at 20 Hz) until the computer ran out. Now a point is deleted
when it has not been in view for `vio.map_point_max_age` seconds (default `30.0`, `0` keeps all points). Points that come
back into view are created again from the LiDAR map. `test/test_visual_map_pruning.cpp` covers this.

### 6.2 What is different when you use it

| | Upstream (ROS 1) | This fork (ROS 2) |
|---|---|---|
| Build | catkin | colcon, `ament_cmake` |
| Sophus and `rpg_vikit` | installed separately | included in `thirdparty/vikit_common` ([2.3](#23-sophus-and-vikit--bundled-nothing-to-install)) |
| Livox messages | headers in `include/` | separate `livox_ros_driver` package ([2.4](#24-livox-messages)) |
| Optimized for the build machine | always | only with `-DFAST_LIVO_NATIVE_ARCH=ON` ([3](#3-build)) |
| Parameter names | `common/lid_topic` | `common.lid_topic` ([4.1](#41-parameter-files)) |
| Camera model | separate `camera_*.yaml` | `camera.*` in the same parameter file |
| Output topics | absolute, `/cloud_registered` | relative, so a namespace moves all of them ([4.2](#42-namespacing)) |
| Input queues | 200000 messages | 200 for LiDAR and images, 2000 for the IMU. Older messages are dropped if the node falls behind |
| `rgb_img` | also compressed, through `image_transport` | raw image only |

### 6.3 Small fixes

- An empty cloud from a Hesai XT32 no longer causes an out-of-bounds read.
- Publishing the plane map (`publish.pub_plane_en`) no longer makes the mapping thread sleep.
- `time_list` in `IMU_Processing.h` is `inline`. It was defined in a header, which can break linking.
- `Preprocess::pub_func` is removed. It built a message that was never published.

### 6.4 Where to look in the code

| File | Content |
|---|---|
| [`include/utils/ros2_compat.h`](include/utils/ros2_compat.h) | Replacements for ROS 1 time, quaternion and logging functions |
| [`include/utils/camera_loader.h`](include/utils/camera_loader.h) | Reads the camera model from the `camera.*` parameters, replaces `vikit_ros` |
| [`src/LIVMapper.cpp`](src/LIVMapper.cpp) | Parameters, subscriptions and publishers |
| [`src/IMU_Processing.cpp`](src/IMU_Processing.cpp) | Gravity alignment, in `IMU_init` |
| [`src/vio.cpp`](src/vio.cpp) | Deletion of old map points, in `pruneVisualMap` |

### 6.5 Not ported

These are still the ROS 1 files. They are kept for reference and do not work as they are:

- `launch/*.launch`
- `rviz_cfg/fast_livo2.rviz`
- `scripts/colmap_output.sh`, which looks for the package with `rospack`. Leave `pcd_save.colmap_output_en` off.
- `config/*.yaml`, see [4.1](#41-parameter-files) for how to convert them
