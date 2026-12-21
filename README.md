<h1 align="center">Odom to MAVROS</h1>

<p align="center">LIO 位姿桥接 · 机体外参转换 · 单次飞行 LAND 请求保护</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS-1-22314E?style=flat-square" alt="ROS1">
  <img src="https://img.shields.io/badge/C%2B%2B-11-00599C?style=flat-square" alt="C++11">
  <img src="https://img.shields.io/badge/Platform-Linux-555555?style=flat-square" alt="Linux">
  <img src="https://img.shields.io/badge/License-MIT-green?style=flat-square" alt="MIT License">
</p>

<p align="center">
  <a href="#快速开始">快速开始</a> ·
  <a href="#终端位姿对比">终端位姿对比</a> ·
  <a href="#接口与数据">接口与数据</a> ·
  <a href="#外参配置">外参配置</a> ·
  <a href="#失效保护">失效保护</a> ·
  <a href="#参数参考">参数参考</a> ·
  <a href="#常见问题">常见问题</a>
</p>

---

将 LIO 的 `nav_msgs/Odometry` 转换为 MAVROS 可用的完整位姿。节点在内部判断输入是否失效，触发后持续尝试发送 `AUTO.LAND`，成功发送一次即完成本次保护任务。

| 能力 | 说明 |
| --- | --- |
| 位姿桥接 | 发布位置与四元数，默认输出到 `/mavros/vision_pose/pose` |
| 外参转换 | 从 YAML 加载 LIO body 到 FCU body 的 6DoF 外参 |
| 终端对比 | 同屏查看 LIO 原始位姿、桥接输出和 PX4 本地估计 |
| 输入检查 | 检查时间戳、数值、协方差、运动连续性及窗口异常比例 |
| 单次任务 | 触发后保持待发送；成功发送一次后不再重复请求 |

## 快速开始

需要 **Linux、ROS1/catkin、Eigen、MAVROS**。先启动 MAVROS 和 LIO，并确保上游持续发布有效里程计。

### 1. 安装依赖

在已经加载 ROS 环境的终端中执行：

```bash
sudo apt install \
  ros-${ROS_DISTRO}-mavros \
  ros-${ROS_DISTRO}-mavros-extras \
  ros-${ROS_DISTRO}-diagnostic-msgs \
  libeigen3-dev
```

### 2. 获取代码

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/kevintjq/odom_to_mavros.git
```

### 3. 编译

```bash
cd ~/catkin_ws
catkin_make
```

### 4. 配置与启动

打开 [odom_to_mavros.yaml](config/odom_to_mavros.yaml)，按三组核对配置：

1. **安装外参**：填写标定的位置和姿态。只有两个机体坐标系的原点和轴向都重合时，才使用全零外参。
2. **飞行性能**：按机型填写正常飞行的最大线速度和角速度。这两项只用于过滤异常位姿，不会限制飞控速度。
3. **失效保护**：确认 LAND 开关、等待首帧的时间和有效测量超时。

需要更换话题时修改 [launch 文件](launch/odom_to_mavros.launch)。该启动文件会先清理节点私有参数，避免同名重启沿用旧外参；请勿依赖预先写入的私有参数。多机部署需分别配置输入、输出，并显式 remap 绝对服务名 `/mavros/set_mode`，仅设置命名空间不够。

加载工作空间环境：

```bash
source ~/catkin_ws/devel/setup.bash
```

启动桥接节点：

```bash
roslaunch odom_to_mavros odom_to_mavros.launch
```

> 默认开启保护。启动后 **5 秒**仍无首帧有效数据也会触发 LAND 请求，地面冷启动同样适用。请先运行上游，或按实际初始化时间调整 `startup_timeout`。

## 终端位姿对比

桥接节点运行后，新开一个终端标签页，加载同一个工作空间并启动看板。看板使用 ROS Noetic 和 Python 3，按 `Ctrl+C` 可退出该终端中的看板。

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch odom_to_mavros pose_compare.launch
```

| 列 | 数据来源 | 默认话题 |
| --- | --- | --- |
| `LIO` | 原始里程计 | `/Odometry` |
| `VISION OUT` | 外参转换后的桥接输出 | `/mavros/vision_pose/pose` |
| `PX4` | 飞控本地估计 | `/mavros/local_position/pose` |

同一行可对照 XYZ（米）与 Roll、Pitch、Yaw（度）。`Frame` 显示坐标系名称，`RX age` 显示距上次收包的时间。末尾可查看 PX4 的飞行模式、连接和解锁状态。

| 收包状态 | 含义 |
| --- | --- |
| `LIVE` | 最近 1 秒内收到数值有效的位姿 |
| `WAIT` | 等待首帧，对应数值显示 `--` |
| `INVALID` | 最新位姿数值无效，对应数值显示 `--` |
| `STALE` | 满 1 秒未收到更新，对应数值显示 `--` |

看板显示各话题最新收到的样本。逐轴比较数值前，请确认坐标轴方向和原点一致，并选取时间接近的样本。

<details>
<summary>直接运行脚本与自定义话题</summary>

加载工作空间后，也可以在仓库根目录执行 `python3 scripts/pose_compare.py`，或用 `rosrun odom_to_mavros pose_compare.py` 启动。

看板会读取同一命名空间下桥接节点的输入和输出话题。直接运行脚本时，可在命令后追加 `_input_topic:=...`、`_output_topic:=...`、`_px4_pose_topic:=...` 或 `_state_topic:=...` 覆盖订阅话题。

</details>

## 接口与数据

| 接口 | 类型 | 默认用途 |
| --- | --- | --- |
| `/Odometry` | `nav_msgs/Odometry` | LIO 输入 |
| `/mavros/vision_pose/pose` | `geometry_msgs/PoseStamped` | 转换后的完整位姿 |
| `/mavros/set_mode` | `mavros_msgs/SetMode` 服务 | 发送 `AUTO.LAND` |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 输入统计与请求状态 |

输入应满足：

- 使用与本机 ROS 时间一致的真实采集时间，不能用转发时间覆盖旧测量。
- 位置单位为米，姿态为有效四元数；里程计应描述配置中定义的 LIO body。
- MAVROS 1.x 的 vision_pose 插件需要世界 ENU、输出机体 FLU（前左上）。外参中的 FCU body 使用该 FLU 约定，不能直接套用飞控原生 FRD。核对上游输出参考点、轴向、原点与 PX4 外部视觉杆臂配置。`frame_id` 只是标签，不执行世界坐标转换。
- 确认 MAVROS 已启用 vision_pose 插件且订阅 PoseStamped。诊断中的订阅数、worker 就绪和服务成功均不证明 PX4 已接收或融合。

不要求额外的 LIO 健康话题，也不要求输入固定频率。节点自动估计输入频率，不发布 TF。

## 外参配置

配置填写 **`T_fcu_lio_body`**：

| 字段 | 含义 |
| --- | --- |
| `translation` | LIO body 原点在 FCU body 坐标系中的位置，米 |
| `rotation` | LIO body 相对 FCU body 的姿态 |
| `unit` | `deg` 或 `rad`，大小写敏感 |

```yaml
extrinsic:
  translation: {x: 0.12, y: -0.03, z: 0.08}
  rotation: {unit: deg, roll: 0.0, pitch: 0.0, yaw: 5.0}
```

以上仅为格式示例，实际值应来自安装测量或标定。旋转顺序为 `Rz(yaw) Ry(pitch) Rx(roll)`，输出关系为：

```text
T_world_fcu = T_world_lio_body × inverse(T_fcu_lio_body)
```

避免对已转换过的坐标系重复应用安装外参。启动时会拒绝非有限数值、错误类型和未知单位，并检查刚体变换。缺失数值默认零，缺失单位默认 `rad`；兼容 `degree/degrees/radian/radians`。

## 失效保护

### 什么时候触发

收到首帧有效位姿前，只有启动超时会触发保护。收到后，才判断测量过期、连续异常和间歇性异常。首帧前被拒绝的样本仍计入尚未过期的异常比例窗口。

| 判据 | 默认条件 |
| --- | --- |
| 启动超时 | 5 秒内没有首帧有效位姿 |
| 测量过期 | 最后有效测量年龄达到 0.2 秒，包含传输延迟 |
| 连续异常 | 至少 3 帧被拒绝，自第一帧异常起至少 0.05 秒 |
| 间歇性异常 | 最近 0.2 秒内至少 10 帧、跨度至少 0.05 秒，异常比例达到 70% |

检查覆盖零/重复/倒序/过旧/明显超前时间戳、NaN/Inf、无效四元数、异常协方差、非法外参变换结果和不合理运动。单帧异常先丢弃；正常帧会清零连续计数，但不会清空异常比例窗口。

有效测量周期加链路延迟、抖动和调度余量应小于测量超时。默认 0.2 秒不能可靠支持 5 Hz。仅凭里程计不能可靠识别缓慢绝对漂移、时间戳正常更新的数值冻结或数值正常的坐标系错误。

### 触发后怎么处理

| 状态 | 行为 |
| --- | --- |
| `Monitoring` | 检查输入，转发有效位姿，提前准备请求进程 |
| `Pending` | 故障判定已成立；即使里程计恢复，也保持任务并继续重试 |
| `Sent` | 服务返回 `mode_sent=true`；本次请求任务完成，不再重复发送 |

**完成标准是 LAND 请求成功发送。** 本节点不确认飞控实际模式、不接管降落执行；下一次飞行需要重新启动节点。触发后，位姿过滤与转发仍按原有规则工作。

设置 `enable_vision_pose_timeout_protection: false` 时不启动看门狗线程和 LAND 工作进程，保留输入过滤和诊断。

## 参数参考

安装位置和姿态见[外参配置](#外参配置)。[默认配置](config/odom_to_mavros.yaml)中的飞行性能和失效保护参数如下：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `max_flight_speed` | `5.0` | 正常最大线速度，m/s；超过设定值的 2 倍时丢弃位姿 |
| `max_angular_speed` | `180.0` | 最大角速度，deg/s；超过设定值时丢弃位姿 |
| `enable_vision_pose_timeout_protection` | `true` | 定位失效时是否请求 LAND |
| `startup_timeout` | `5.0` | 等待首帧有效数据，秒 |
| `vision_pose_timeout` | `0.2` | 最后有效测量的保护超时，秒；单帧转发期限可能更短 |

<details>
<summary>可选参数：异常判定和 LAND 请求超时</summary>

以下参数未填写时仍按表中默认值生效。需要调整时，将对应项加到 YAML 顶层，与 `startup_timeout` 对齐。旧版 YAML 仍可使用。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `invalid_pose_min_count` | `3` | 连续异常条数下限 |
| `invalid_pose_timeout` | `0.05` | 连续异常最短持续时间，也是异常比例判定的最小样本跨度，秒 |
| `quality_window` | `0.2` | 异常比例统计窗口，秒 |
| `quality_min_samples` | `10` | 窗口样本数下限 |
| `max_invalid_ratio` | `0.7` | 窗口异常比例触发门限 |
| `land_worker_startup_timeout` | `2.0` | 请求进程准备超时，秒 |
| `land_service_timeout` | `0.3` | 唤醒后调用/退出超时，秒 |

</details>

话题参数 `input_topic`、`output_topic` 和消息标签 `frame_id` 位于现有 launch 的节点参数中，不是 launch 命令行参数。

<details>
<summary>实现说明：时钟、运动阈值与请求进程</summary>

**时钟与队列。** 看门狗使用独立回调队列和线程，每 10 ms 检查。超时、重试和频率统计使用单调时钟；ROS 时间用于判断采集时间。输入/输出队列均为 1，输入启用 TCP_NODELAY。

**测量期限。** 已延迟 0.15 秒的数据在 0.2 秒门限下只剩约 0.05 秒，不因刚转发就重新获得完整期限。容忍最多 0.1 秒的未来偏差，不因此延长有效期。

**转发期限。** 初始上限为 `vision_pose_timeout`。节点首次从跨度至少 1 秒的收包记录估计出频率 `f`（Hz）后，转发上限固定为 `min(vision_pose_timeout, max(0.2, 3 / f))` 秒。例如，输入为 30 Hz、保护超时设为 0.5 秒时，年龄达到 0.2 秒的单帧仍会被丢弃。

**运动阈值。** 默认允许线速度为 `max_flight_speed × 2`；单帧位移阈值随输入频率学习，并考虑实际有效测量间隔。输入低频本身只告警。六个协方差对角元素要求有限且非负，位置方差上限为 `4 m²`，姿态为 `1 rad²`。

**请求进程。** ROS1 同步服务调用可能一直阻塞。节点用 `posix_spawn` 预热一个可单独终止的子进程，避免阻塞位姿转发或看门狗。私有 socket 中 `R` 表示初始化完成，`L` 表示发起请求，`S` 表示收到成功响应。准备和调用分别计时；失败或超时后先回收，再等 0.5 秒重建。

服务成功后，工作进程在 ROS 清理前经本地 socket 发送成功标记。父进程回收时检查标记或正常退出码，避免仅因清理超时重试。超时不能撤销已经送出的命令，回执丢失仍可能再次发送 LAND。独立线程和预准备进程不提供硬实时保证；调度、系统负载、服务发现与通信仍会影响发送延迟。

</details>

## 常见问题

### 没有输出位姿

确认 LIO 输入频率：

```bash
rostopic hz /Odometry
```

再查看节点诊断：

```bash
rostopic echo /diagnostics
```

同时确认桥接输出频率：

```bash
rostopic hz /mavros/vision_pose/pose
```

查看一帧输出的位置、四元数与时间戳：

```bash
rostopic echo -n 1 /mavros/vision_pose/pose
```

若修改了 launch 中的话题名，请同步替换上述命令中的话题。输入有频率而输出没有时，可在 `/diagnostics` 中对照 `received_count`、`published_count` 与各项丢弃计数定位原因；输出正常仅表示桥接正在发布，不代表飞控已融合该位姿。

### 刚启动就触发 LAND

检查上游是否已就绪，以及 `startup_timeout` 是否覆盖 LIO 初始化时间。该规则对地面冷启动与空中重启都生效，本节点不判断飞机是否在空中。

### 数据恢复后还在重试

这是单次任务设计：判定失效后保持 Pending，直到成功发送。恢复输入不会取消任务。

## 许可证

本项目采用 [MIT License](LICENSE)。
