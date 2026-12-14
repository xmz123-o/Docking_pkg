# 实车二维码对接调试

实车模式不使用 `demo_sim_node`、目标桥接器或 RViz。底盘主节点提供
`trackmsg/msg/BalanceDate`：

```text
/balance_date_b1
  current_speed  m/s
  gyro_z         deg/s
  angle          deg
```

新 ArUco 节点提供 `/camera_link_state`，其中：

```text
position.z = 相机前向距离
position.x = 相机右向距离
```

`hardware_docking_controller.py` 用轮速和 IMU 横摆角速度在本地积分自车位姿，
将后壁二维码补偿到目标中心，再运行与仿真相同的五次样条对接算法：

```text
/camera_link_state + /balance_date_b1
  -> hardware_docking_controller
  -> /docking/target_speed       m/s
  -> /docking/target_yaw_rate    deg/s
  -> /docking/auto_cmd_vel       Twist
```

规划器自身的控制反馈来自实车轮速和 IMU，不使用仿真 `/ego/pose`。`node.cpp`
保持原样，没有被本模式修改。

## 使能与停止

规划器默认不启用。发布 `true` 后才开始计算非零控制命令：

```bash
ros2 topic pub --once /docking/enable std_msgs/msg/Bool "{data: true}"
```

停止规划输出：

```bash
ros2 topic pub --once /docking/enable std_msgs/msg/Bool "{data: false}"
```

目前输出话题是规划侧与底盘控制之间的交接接口。现有 `node.cpp` 没有订阅这些
规划命令，因此本模式不会直接改变电机输出；底盘继续保持原有遥控器安全路径。

## 编译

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

## 启动

```bash
ros2 launch Docking_pkg docking_hardware.launch.py \
  video_device:=/dev/video0 \
  pixel_format:=mjpeg2rgb \
  image_width:=1280 \
  image_height:=720 \
  marker_length:=0.08 \
  primary_id:=0 \
  auto_enable:=false \
  rviz:=true
```

先确认输入：

```bash
ros2 topic hz /camera_link_state
ros2 topic hz /balance_date_b1
ros2 topic echo /docking/hardware/status
```

允许规划器计算命令：

```bash
ros2 topic pub --once /docking/enable std_msgs/msg/Bool "{data: true}"
```

检查规划输出：

```bash
ros2 topic echo /docking/target_speed
ros2 topic echo /docking/target_yaw_rate
ros2 topic echo /docking/auto_cmd_vel
```

## RViz 实车可视化

RViz 的 Fixed Frame 使用本地 `odom`。该 `odom` 不是仿真真值，而是由真实
`current_speed` 和 `gyro_z` 积分得到：

| 显示 | 话题 | 含义 |
| --- | --- | --- |
| `Local Path` | `/planning/path` | 实车规划器当前规划的完整曲线 |
| `Ego History` | `/hardware/ego_trajectory` | 根据实车轮速/IMU 得到的自车历史轨迹 |
| `Planning Markers` | `/planning/markers` | 自车、目标车、对接点、预瞄点 |
| `ArUco Camera` | `/aruco_det_image` | 实车相机检测画面 |

Marker 颜色：

- 绿色：真实轮速/IMU 积分得到的自车；
- 红色：由 `/camera_link_state` 计算得到的目标车；
- 黄色球：期望最终对接点；
- 橙色球：当前轨迹预瞄点。

如果没有相机或二维码，自车 Marker 和历史轨迹仍可用，但不会出现目标车和
规划路径。

## 实车标定项

- `WHEEL_RADIUS`：底盘主节点和实际轮胎半径必须一致。
- `gyro_z` 方向：向右转为正还是负。
- `target_world_yaw`：初始目标纵轴在本地坐标中的方向。
- `camera_x/y`：相机光心相对自车中心的位置。
- `marker_length`：黑色二维码边框的实际边长，不是纸张总尺寸。
- 低位测试时通过 launch 参数降低 `max_speed` 和
  `max_yaw_rate_deg`。

