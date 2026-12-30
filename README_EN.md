<h1 align="center">Odom to MAVROS</h1>

<p align="center">Odometry bridge · Body transforms · Fault detection and LAND mode confirmation</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS-1-22314E?style=flat-square" alt="ROS1">
  <img src="https://img.shields.io/badge/C%2B%2B-11-00599C?style=flat-square" alt="C++11">
  <img src="https://img.shields.io/badge/Platform-Linux-555555?style=flat-square" alt="Linux">
  <img src="https://img.shields.io/badge/License-MIT-green?style=flat-square" alt="MIT License">
</p>

<p align="center">
  <a href="#quick-start">Quick start</a> ·
  <a href="#interfaces-and-frames">Interfaces and frames</a> ·
  <a href="#odometry-faults">Odometry faults</a> ·
  <a href="README.md">简体中文</a></p>

---

Forward the pose from any compatible `nav_msgs/Odometry` source to MAVROS. The bridge preserves measurement timestamps, validates incoming poses and compensates for the mounting offset between bodies. On PX4, it can request `AUTO.LAND` after an odometry fault and confirm the mode through flight controller feedback.

![Pose validation and body transformation feed MAVROS. Odometry health and flight controller state govern landing requests.](docs/architecture-en.svg)

## Quick start

Use a Linux shell with ROS 1 sourced. For forwarding only, set `enable_vision_pose_timeout_protection` to `false` in the [configuration](config/odom_to_mavros.yaml) before launch.

```bash
sudo apt install ros-${ROS_DISTRO}-mavros ros-${ROS_DISTRO}-mavros-extras ros-${ROS_DISTRO}-diagnostic-msgs libeigen3-dev
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/kevintjq/odom_to_mavros.git
cd ..
catkin_make
source devel/setup.bash
```

Check the transform and topic names. Start MAVROS and your odometry source, then run `roslaunch odom_to_mavros odom_to_mavros.launch`.

> **Landing protection is enabled by default.** An existing fault can trigger a request immediately upon arming, even on the ground. PX4 multicopters need a usable local position estimate to enter [Land mode](https://docs.px4.io/main/en/flight_modes_mc/land). Verify position loss and pilot takeover in SITL first.

## Interfaces and frames

| Default interface | Purpose |
| --- | --- |
| `/Odometry` | Receive `nav_msgs/Odometry` with acquisition timestamps synchronized to the ROS clock |
| `/mavros/vision_pose/pose` | Publish position and orientation only as `geometry_msgs/PoseStamped` |
| `/mavros/state` | Read connection status, arming status and flight mode |
| `/mavros/set_mode` | Request a PX4 mode change |
| `/diagnostics` | Inspect drop counts, input rate and `land_state` |

Edit `input_topic`, `output_topic` and `frame_id` in the [launch file](launch/odom_to_mavros.launch). The world frame must already follow MAVROS ENU conventions. Changing the label does not rotate coordinates. For multiple vehicles, remap both state and mode service to the corresponding controller.

The [extrinsic transform](config/odom_to_mavros.yaml) describes the odometry body S in flight controller body B (forward, left, up). Use meters for translation and `Rz(yaw) Ry(pitch) Rx(roll)` for rotation in `deg` or `rad`. Use zero offsets only when both origins and axes coincide.

`T_world_B = T_world_S × inverse(T_B_S)`

## Odometry faults

The bridge rejects invalid timestamps, nonfinite poses, invalid quaternions and abnormal covariance. Default motion limits are `2 × max_flight_speed` (10 m/s) and `max_angular_speed` (180°/s). Odometry alone cannot reliably detect gradual drift.

| Fault | Default threshold |
| --- | --- |
| Startup timeout | No valid first pose within 5 s |
| Stale measurement | Last valid measurement reaches 0.2 s of age, including transport delay |
| Consecutive rejects | At least 3 consecutive rejects and 0.05 s since the first |
| Intermittent rejects | At least 70% rejected among 10 or more samples spanning at least 0.05 s within 0.2 s |

The controller must be connected and armed with a nonempty mode and state younger than 2.5 s. Once triggered, the task persists through odometry recovery. Retries require a new heartbeat with unchanged mode and are spaced at least 2 s apart. A stale state or lost connection pauses retries.

`Confirmed` means the controller reported `AUTO.LAND`. It does not indicate touchdown. A different mode change while waiting sets `ModeChanged` and stops retries. A valid disarmed state resets the task.
