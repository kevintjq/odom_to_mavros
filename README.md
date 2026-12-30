<h1 align="center">Odom to MAVROS</h1>

<p align="center">通用里程计桥接 · 机体外参转换 · 定位异常监测与 LAND 模式确认</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS-1-22314E?style=flat-square" alt="ROS1">
  <img src="https://img.shields.io/badge/C%2B%2B-11-00599C?style=flat-square" alt="C++11">
  <img src="https://img.shields.io/badge/Platform-Linux-555555?style=flat-square" alt="Linux">
  <img src="https://img.shields.io/badge/License-MIT-green?style=flat-square" alt="MIT License">
</p>

<p align="center">
  <a href="#快速开始">快速开始</a> ·
  <a href="#接口与外参">接口与外参</a> ·
  <a href="#定位失效保护">定位失效保护</a> ·
  <a href="README_EN.md">English</a></p>

---

将任意兼容的 `nav_msgs/Odometry` 中的位置和姿态转换为飞控机体位姿，通过 MAVROS 转发给飞控。桥接节点保留采集时间戳，检查数据质量，支持安装外参补偿。使用 PX4 时，可在定位失效后请求 `AUTO.LAND` 并确认模式。

![里程计经位姿校验和外参补偿后转发，定位监测与飞控状态共同控制降落请求](docs/architecture-zh.svg)

## 快速开始

在已加载 ROS 1 环境的 Linux 终端中执行。仅需位姿转发时，启动前将[配置文件](config/odom_to_mavros.yaml)中的 `enable_vision_pose_timeout_protection` 设为 `false`。

```bash
sudo apt install ros-${ROS_DISTRO}-mavros ros-${ROS_DISTRO}-mavros-extras ros-${ROS_DISTRO}-diagnostic-msgs libeigen3-dev
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/kevintjq/odom_to_mavros.git
cd ..
catkin_make
source devel/setup.bash
```

确认外参和话题，先启动 MAVROS 与里程计，再执行 `roslaunch odom_to_mavros odom_to_mavros.launch`。

> **默认开启降落保护。** 解锁时若故障仍在，节点可立即请求降落，即使飞机尚未离地。PX4 多旋翼进入 [Land 模式](https://docs.px4.io/main/en/flight_modes_mc/land)需要可用的本地位置估计。请先在 SITL 验证失定位和人工接管行为。

## 接口与外参

| 默认接口 | 用途 |
| --- | --- |
| `/Odometry` | 输入 `nav_msgs/Odometry`，使用与 ROS 时钟同步的采集时间 |
| `/mavros/vision_pose/pose` | 输出 `geometry_msgs/PoseStamped`，仅转发位置与姿态 |
| `/mavros/state` | 读取连接、解锁状态与飞行模式 |
| `/mavros/set_mode` | 请求 PX4 切换模式 |
| `/diagnostics` | 查看丢帧计数、输入频率和 `land_state` |

在[启动文件](launch/odom_to_mavros.launch)修改 `input_topic`、`output_topic` 和 `frame_id`。输入世界系须与 MAVROS 所需的 ENU 一致，修改标签不会旋转坐标。多机部署时，将状态话题和模式服务同时映射到对应飞控。

[外参配置](config/odom_to_mavros.yaml)描述里程计参考机体 S 在飞控机体 B（前、左、上）中的位姿。平移单位为米，旋转顺序为 `Rz(yaw) Ry(pitch) Rx(roll)`，单位可选 `deg` 或 `rad`。仅在原点和轴向均重合时使用全零外参。

`T_world_B = T_world_S × inverse(T_B_S)`

## 定位失效保护

节点丢弃时间戳、数值、四元数或协方差异常的位姿。默认线速度上限为 `2 × max_flight_speed`（10 m/s），角速度上限为 `max_angular_speed`（180°/s）。单凭里程计无法可靠识别缓慢漂移。

| 默认判据 | 触发条件 |
| --- | --- |
| 启动超时 | 5 秒内未收到首帧有效位姿 |
| 测量过期 | 最后有效测量年龄达到 0.2 秒，含传输延迟 |
| 连续异常 | 至少连续拒绝 3 帧，距首次异常至少 0.05 秒 |
| 间歇异常 | 0.2 秒内至少 10 帧，跨度至少 0.05 秒，拒绝比例达到 70% |

触发任务需飞控已连接、已解锁、模式非空，且状态年龄小于 2.5 秒。任务触发后，定位恢复不会取消请求。收到新心跳且模式未变时，重试间隔至少 2 秒。断联或状态过期时暂停重试。

飞控回报 `AUTO.LAND` 后状态为 `Confirmed`，仅表示模式已确认。等待期间切换到其他模式时进入 `ModeChanged` 并停止重试。收到有效的上锁状态后复位。
