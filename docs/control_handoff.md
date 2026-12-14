# Docking_pkg 实车控制接口约定

本文面向底盘控制侧，约定二维码定位、底盘状态和规划控制命令之间的接口。
实车规划入口为：

```bash
ros2 launch Docking_pkg docking_hardware.launch.py
```

该入口不使用 `demo_sim_node`、RViz 或仿真自车位姿。规划器使用真实轮速和
IMU 横摆角速度积分自车运动。

## 1. `trackmsg/msg/BalanceDate` 字段约定

当前消息没有 `header`，订阅侧应以回调接收时间作为数据时间。

| 字段 | 类型 | 单位 | 约定 |
| --- | --- | --- | --- |
| `gyro` | `float32` | deg/s | 车身俯仰方向角速度 |
| `angle` | `float32` | deg | 车身俯仰角 |
| `gyro_z` | `float32` | deg/s | 横摆角速度；符号必须与目标横摆角速度一致 |
| `current_speed` | `float32` | m/s | 自车当前线速度；正值前进，负值后退 |
| `target_angle` | `float32` | deg | 当前平衡控制目标俯仰角 |
| `target_gyro` | `float32` | deg/s | 当前平衡控制目标俯仰角速度 |
| `left` | `float32` | mA | 左电机实际下发电流 |
| `right` | `float32` | mA | 右电机实际下发电流 |
| `target_speed` | `float32` | m/s | 底盘当前目标线速度 |
| `target_yaw_rate` | `float32` | deg/s | 底盘当前目标横摆角速度 |
| `battery_soc` | `float32` | % | 电池 SOC；无数据时为 `0` |
| `battery_temperature` | `float32` | degC | 电池温度；无数据时为 `0` |

推荐发布话题：

```text
/balance_date_b1
```

推荐发布频率：`100~200 Hz`，QoS 至少保留 `0.30 s` 数据。

`gyro_z` 正方向目前必须通过实车转向试验确认。规划器假设：

```text
gyro_z > 0
```

对应 ROS 平面航向角 `yaw` 增大。若实车相反，必须在底盘发布前统一符号，
不要在规划器和控制器两端分别取反。

## 2. 输入/输出话题表

### 规划器输入

| 话题 | 类型 | 方向/单位 | 频率 | 必需 | 说明 |
| --- | --- | --- | --- | --- | --- |
| `/camera_link_state` | `nav_msgs/msg/Odometry` | m | 约 10 Hz | 是 | 二维码相对相机位姿；光轴为 `position.z` |
| `/balance_date_b1` | `trackmsg/msg/BalanceDate` | 见表 1 | 100~200 Hz | 是 | 实车轮速和 IMU 状态 |
| `/docking/enable` | `std_msgs/msg/Bool` | 无 | 事件 | 是 | `true` 开始规划，`false` 停止命令 |

`/camera_link_state` 的关键字段：

| 字段 | 相机光学坐标含义 |
| --- | --- |
| `pose.pose.position.x` | 二维码中心向右偏移，m |
| `pose.pose.position.y` | 二维码中心向下偏移，m |
| `pose.pose.position.z` | 沿相机光轴向前距离，m |
| `header.frame_id` | `camera_optical_frame` |

规划器只使用二维码位置，不依赖 `/camera_link_state` 中的速度字段。

### 规划器输出

| 话题 | 类型 | 单位 | 频率 | 说明 |
| --- | --- | --- | --- | --- |
| `/docking/target_speed` | `std_msgs/msg/Float64` | m/s | 20 Hz | 非负目标线速度 |
| `/docking/target_yaw_rate` | `std_msgs/msg/Float64` | deg/s | 20 Hz | 目标横摆角速度 |
| `/docking/auto_cmd_vel` | `geometry_msgs/msg/Twist` | m/s、rad/s | 20 Hz | 同一控制命令的 Twist 形式 |
| `/docking/finished` | `std_msgs/msg/Bool` | 无 | 20 Hz | `true` 表示已经进入 `DOCKED` |
| `/docking/hardware/status` | `std_msgs/msg/String` | 无 | 约 5 Hz | 阶段、剩余距离、横向误差、航向误差 |
| `/planning/path` | `nav_msgs/msg/Path` | m | 10 Hz | 当前实车规划轨迹 |
| `/hardware/ego_trajectory` | `nav_msgs/msg/Path` | m | 10 Hz | 轮速/IMU 积分得到的自车历史轨迹 |
| `/planning/markers` | `visualization_msgs/msg/MarkerArray` | m | 10 Hz | 自车、目标车、对接点和预瞄点 |

默认限制：

```text
target_speed <= 0.35 m/s
|target_yaw_rate| <= 45 deg/s
```

可通过 launch 参数 `max_speed`、`max_yaw_rate_deg` 降低。

`target_yaw_rate` 和 `auto_cmd_vel.angular.z` 单位不同：

```text
target_yaw_rate        deg/s
auto_cmd_vel.angular.z rad/s
```

控制侧只能选择其中一种接口，不能同时叠加。

### 二维码检测输出

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/aruco/camera_pose` | `geometry_msgs/msg/PoseStamped` | 原始检测位姿 |
| `/camera_link_state` | `nav_msgs/msg/Odometry` | 滤波后的实车规划输入 |
| `/aruco_det_image` | `sensor_msgs/msg/Image` | 带检测框的调试图像 |

实车规划只使用 `/camera_link_state`。

## 3. 实车启动命令

### 编译

```bash
cd /home/xmz/Dock_ws/smallbot_nvidia_2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select aruco trackmsg
source install/setup.bash

cd /home/xmz/Dock_ws
source /opt/ros/jazzy/setup.bash
source /home/xmz/Dock_ws/smallbot_nvidia_2/install/setup.bash
colcon build --symlink-install --packages-select Docking_pkg
source install/setup.bash
```

### 终端 1：底盘主节点

控制侧按现有方式启动 `balance_track_node`：

```bash
source /opt/ros/jazzy/setup.bash
source /home/xmz/Dock_ws/smallbot_nvidia_2/install/setup.bash
ros2 run balance_ros balance_track_node
```

应确认以下话题稳定：

```bash
ros2 topic hz /balance_date_b1
ros2 topic echo /balance_date_b1 --once
```

### 终端 2：相机、二维码和实车规划器

```bash
source /opt/ros/jazzy/setup.bash
source /home/xmz/Dock_ws/smallbot_nvidia_2/install/setup.bash
source /home/xmz/Dock_ws/install/setup.bash

ros2 launch Docking_pkg docking_hardware.launch.py \
  video_device:=/dev/video0 \
  pixel_format:=mjpeg2rgb \
  image_width:=1280 \
  image_height:=720 \
  marker_length:=0.08 \
  primary_id:=0 \
  camera_mount_x:=0.35 \
  camera_mount_y:=0.0 \
  target_world_yaw:=0.0 \
  max_speed:=0.15 \
  max_yaw_rate_deg:=20.0 \
  auto_enable:=false
```

### 终端 3：检查输入

```bash
ros2 topic hz /camera_link_state
ros2 topic hz /balance_date_b1
ros2 topic echo /docking/hardware/status
```

确认二维码被检测、底盘数据连续后，使能规划器：

```bash
ros2 topic pub --once /docking/enable \
  std_msgs/msg/Bool "{data: true}"
```

停止规划器：

```bash
ros2 topic pub --once /docking/enable \
  std_msgs/msg/Bool "{data: false}"
```

## 4. 控制侧需要订阅的命令话题

推荐控制侧使用：

```text
/docking/target_speed
/docking/target_yaw_rate
/docking/finished
/docking/hardware/status
```

`/docking/auto_cmd_vel` 可作为替代接口，但不要同时使用。

### 必须实现的超时保护

规划器按 `20 Hz` 发布。控制侧收到以下任一情况必须立即把自动目标速度设为零：

1. 超过 `0.30 s` 没有收到新的 `/docking/target_speed`；
2. 超过 `0.30 s` 没有收到新的 `/docking/target_yaw_rate`；
3. `/docking/finished` 为 `true`；
4. 二维码位姿或 `/balance_date_b1` 超时；
5. 遥控器失联或人工急停触发。

推荐控制逻辑：

```text
if command_age > 0.30 s:
    target_speed = 0
    target_yaw_rate = 0

if finished:
    target_speed = 0
    target_yaw_rate = 0
```

### 控制侧订阅示例

```cpp
auto_speed_sub_ =
  this->create_subscription<std_msgs::msg::Float64>(
    "/docking/target_speed", 10,
    [this](const std_msgs::msg::Float64::SharedPtr msg) {
      target_speed_cmd_ = msg->data;
      last_command_time_ = this->now().seconds();
    });

auto_yaw_sub_ =
  this->create_subscription<std_msgs::msg::Float64>(
    "/docking/target_yaw_rate", 10,
    [this](const std_msgs::msg::Float64::SharedPtr msg) {
      target_yaw_rate_cmd_ = msg->data;  // deg/s
      last_command_time_ = this->now().seconds();
    });
```

### 当前集成状态

当前 `balance_track_node` 保持原样，没有订阅规划命令。因此：

- `Docking_pkg` 可以独立验证真实二维码和真实轮速/IMU 输入；
- 可以输出完整的目标速度和目标横摆角速度；
- 但现有底盘主节点不会自动使用这些输出驱动电机。

控制侧接入时，需要在其控制入口中增加上述订阅和超时保护，或者把规划命令
转换为底盘已有的速度/横摆入口。接入前应先在悬空或支架状态下核对速度正负、
横摆正负和急停行为。

