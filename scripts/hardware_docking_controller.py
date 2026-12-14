#!/usr/bin/env python3
"""Real-vehicle docking controller using wheel speed and IMU yaw rate."""

from collections import deque
from dataclasses import fields
import math

from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String
from trackmsg.msg import BalanceDate
from visualization_msgs.msg import Marker, MarkerArray

from docking_algorithm import (
    DockingAlgorithm,
    DockingParams,
    Pose2D,
    PoseFilter,
    clamp,
)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate(x, y, angle):
    c = math.cos(angle)
    s = math.sin(angle)
    return c * x - s * y, s * x + c * y


class HardwareDockingController(Node):
    def __init__(self):
        super().__init__('hardware_docking_controller')

        defaults = DockingParams(
            path_mode='quintic',
            use_line_estimator=False,
            allow_backup=False,
            replan_static_spline=False,
            spline_min_speed=0.04,
            spline_max_curvature=20.0,
        )
        for field in fields(defaults):
            self.declare_parameter(field.name, getattr(defaults, field.name))

        self.pose_topic = str(self.declare_parameter(
            'pose_topic', '/camera_link_state').value)
        self.balance_topic = str(self.declare_parameter(
            'balance_topic', '/balance_date_b1').value)
        self.enable_topic = str(self.declare_parameter(
            'enable_topic', '/docking/enable').value)
        self.speed_topic = str(self.declare_parameter(
            'speed_topic', '/docking/target_speed').value)
        self.yaw_rate_topic = str(self.declare_parameter(
            'yaw_rate_topic', '/docking/target_yaw_rate').value)
        self.cmd_vel_topic = str(self.declare_parameter(
            'cmd_vel_topic', '/docking/auto_cmd_vel').value)

        self.control_period = float(self.declare_parameter(
            'control_period', 0.05).value)
        self.pose_timeout = float(self.declare_parameter(
            'pose_timeout', 0.50).value)
        self.balance_timeout = float(self.declare_parameter(
            'balance_timeout', 0.30).value)
        self.max_speed = float(self.declare_parameter(
            'max_speed', 0.35).value)
        self.max_yaw_rate_deg = float(self.declare_parameter(
            'max_yaw_rate_deg', 45.0).value)
        self.target_length = float(self.declare_parameter(
            'target_length', 0.52).value)
        self.target_width = float(self.declare_parameter(
            'target_width', 0.45).value)
        self.ego_length = float(self.declare_parameter(
            'ego_length', 0.52).value)
        self.ego_width = float(self.declare_parameter(
            'ego_width', 0.45).value)
        self.body_height = float(self.declare_parameter(
            'body_height', 0.20).value)
        self.target_world_yaw = float(self.declare_parameter(
            'target_world_yaw', 0.0).value)
        self.camera_x = float(self.declare_parameter(
            'camera_x', 0.35).value)
        self.camera_y = float(self.declare_parameter(
            'camera_y', 0.0).value)
        self.camera_yaw = float(self.declare_parameter(
            'camera_yaw', 0.0).value)
        self.auto_enable = bool(self.declare_parameter(
            'auto_enable', False).value)
        self.pose_filter = PoseFilter(
            int(self.declare_parameter('pose_filter_window', 5).value),
            int(self.declare_parameter('pose_filter_min_samples', 3).value),
        )
        self.visualization_period = float(self.declare_parameter(
            'visualization_period', 0.10).value)
        history_length = int(self.declare_parameter(
            'ego_history_length', 3000).value)
        self.ego_history = deque(maxlen=max(1, history_length))
        self.last_visualization_time = self.get_clock().now()

        values = {
            field.name: self.get_parameter(field.name).value
            for field in fields(DockingParams)
        }
        self.params = DockingParams(**values)
        self.algo = DockingAlgorithm(self.params)

        self.enabled = self.auto_enable
        self.target = None
        self.ego = Pose2D()
        self.current_speed = 0.0
        self.gyro_z_deg = 0.0
        self.last_pose_time = None
        self.last_balance_time = None
        self.last_control_time = self.get_clock().now()
        self.last_status_time = self.get_clock().now()

        self.speed_pub = self.create_publisher(
            Float64, self.speed_topic, 10)
        self.yaw_rate_pub = self.create_publisher(
            Float64, self.yaw_rate_topic, 10)
        self.cmd_vel_pub = self.create_publisher(
            Twist, self.cmd_vel_topic, 10)
        self.finished_pub = self.create_publisher(
            Bool, '/docking/finished', 10)
        self.status_pub = self.create_publisher(
            String, '/docking/hardware/status', 10)
        self.path_pub = self.create_publisher(
            Path, '/planning/path', 5)
        self.ego_history_pub = self.create_publisher(
            Path, '/hardware/ego_trajectory', 5)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/planning/markers', 5)

        self.create_subscription(
            Odometry, self.pose_topic, self.on_pose, 10)
        self.create_subscription(
            BalanceDate, self.balance_topic, self.on_balance, 20)
        self.create_subscription(
            Bool, self.enable_topic, self.on_enable, 10)

        self.timer = self.create_timer(
            max(0.01, self.control_period), self.on_timer)
        self.get_logger().info(
            'Hardware docking controller started: '
            f'pose={self.pose_topic}, balance={self.balance_topic}, '
            f'enable={self.enable_topic}, enabled={self.enabled}')
        self.publish_stop('DISABLED')

    def on_enable(self, msg):
        if msg.data == self.enabled:
            return
        self.enabled = bool(msg.data)
        self.algo.reset()
        if not self.enabled:
            self.publish_stop('DISABLED')
        self.get_logger().info(f'Docking controller enabled={self.enabled}')

    def on_balance(self, msg):
        if not all(math.isfinite(v) for v in (
                msg.current_speed, msg.gyro_z)):
            return
        self.current_speed = float(msg.current_speed)
        self.gyro_z_deg = float(msg.gyro_z)
        self.last_balance_time = self.get_clock().now()

    def on_pose(self, msg):
        p = msg.pose.pose.position
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            return

        # camera optical: X right, Y down, Z forward
        # ego: X forward, Y left, Z up
        tag_x = p.z
        tag_y = -p.x
        ego_yaw = self.ego.yaw
        target_relative_yaw = wrap_angle(self.target_world_yaw - ego_yaw)

        tag_ego_x, tag_ego_y = rotate(
            tag_x, tag_y, self.camera_yaw)
        tag_ego_x += self.camera_x
        tag_ego_y += self.camera_y

        # The tag is on the target rear face. Move half a target body length
        # forward to obtain the target center.
        center_dx, center_dy = rotate(
            0.5 * self.target_length, 0.0, target_relative_yaw)
        center_ego_x = tag_ego_x + center_dx
        center_ego_y = tag_ego_y + center_dy
        dx, dy = rotate(center_ego_x, center_ego_y, ego_yaw)
        measured = Pose2D(
            self.ego.x + dx,
            self.ego.y + dy,
            self.target_world_yaw,
        )
        self.target = self.pose_filter.update(measured)
        self.last_pose_time = self.get_clock().now()

    def sensor_fresh(self, now):
        pose_fresh = (
            self.last_pose_time is not None
            and (now - self.last_pose_time).nanoseconds * 1e-9
            <= self.pose_timeout
        )
        balance_fresh = (
            self.last_balance_time is not None
            and (now - self.last_balance_time).nanoseconds * 1e-9
            <= self.balance_timeout
        )
        return pose_fresh, balance_fresh

    def on_timer(self):
        now = self.get_clock().now()
        dt = (now - self.last_control_time).nanoseconds * 1e-9
        dt = clamp(dt, 1e-3, 0.20)
        self.last_control_time = now

        omega = math.radians(self.gyro_z_deg)
        mid_yaw = self.ego.yaw + 0.5 * omega * dt
        self.ego.x += self.current_speed * math.cos(mid_yaw) * dt
        self.ego.y += self.current_speed * math.sin(mid_yaw) * dt
        self.ego.yaw = wrap_angle(self.ego.yaw + omega * dt)
        self.record_ego_history()

        pose_fresh, balance_fresh = self.sensor_fresh(now)
        if not self.enabled:
            self.publish_stop('DISABLED')
            self.publish_visualization(now)
            return
        if not pose_fresh or not balance_fresh or self.target is None:
            self.publish_stop(
                f'SENSOR_STALE pose={pose_fresh} balance={balance_fresh}')
            self.publish_visualization(now)
            return

        result = self.algo.update(
            self.ego,
            self.target,
            (0.0, 0.0),
            omega,
            dt,
        )
        linear = clamp(result.linear, 0.0, self.max_speed)
        angular = clamp(
            result.angular,
            -math.radians(self.max_yaw_rate_deg),
            math.radians(self.max_yaw_rate_deg),
        )
        if result.phase == 'DOCKED':
            linear = 0.0
            angular = 0.0

        speed_msg = Float64(data=linear)
        yaw_msg = Float64(data=math.degrees(angular))
        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self.speed_pub.publish(speed_msg)
        self.yaw_rate_pub.publish(yaw_msg)
        self.cmd_vel_pub.publish(cmd)
        self.finished_pub.publish(Bool(data=result.phase == 'DOCKED'))
        self.publish_visualization(now)

        if (now - self.last_status_time).nanoseconds * 1e-9 >= 0.20:
            self.last_status_time = now
            text = (
                f'{result.phase} remain={result.along_error:.3f} '
                f'lat={result.lateral_error:.3f} '
                f'hdg={result.heading_error:.3f} '
                f'v={linear:.3f} yaw_rate={math.degrees(angular):.2f}deg/s'
            )
            self.status_pub.publish(String(data=text))
            self.get_logger().info(
                text, throttle_duration_sec=0.5)

    def publish_stop(self, reason):
        self.speed_pub.publish(Float64(data=0.0))
        self.yaw_rate_pub.publish(Float64(data=0.0))
        self.cmd_vel_pub.publish(Twist())
        self.finished_pub.publish(Bool(data=False))
        now = self.get_clock().now()
        if (now - self.last_status_time).nanoseconds * 1e-9 >= 0.20:
            self.last_status_time = now
            self.status_pub.publish(String(data=reason))

    def record_ego_history(self):
        if self.ego_history:
            previous = self.ego_history[-1]
            if math.hypot(
                    self.ego.x - previous.x,
                    self.ego.y - previous.y) < 0.005:
                return
        self.ego_history.append(Pose2D(
            self.ego.x, self.ego.y, self.ego.yaw))

    @staticmethod
    def yaw_to_quaternion(yaw):
        return 0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw)

    def make_pose_stamped(self, pose, stamp):
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'odom'
        msg.pose.position.x = pose.x
        msg.pose.position.y = pose.y
        qx, qy, qz, qw = self.yaw_to_quaternion(pose.yaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    def publish_visualization(self, now):
        elapsed = (now - self.last_visualization_time).nanoseconds * 1e-9
        if elapsed < max(0.02, self.visualization_period):
            return
        self.last_visualization_time = now
        stamp = now.to_msg()

        planned = Path()
        planned.header.stamp = stamp
        planned.header.frame_id = 'odom'
        if self.enabled and self.algo.path:
            planned.poses = [
                self.make_pose_stamped(sample, stamp)
                for sample in self.algo.path
            ]
        self.path_pub.publish(planned)

        history = Path()
        history.header.stamp = stamp
        history.header.frame_id = 'odom'
        history.poses = [
            self.make_pose_stamped(sample, stamp)
            for sample in self.ego_history
        ]
        self.ego_history_pub.publish(history)
        pose_fresh, _ = self.sensor_fresh(now)
        target_for_viz = self.target if pose_fresh else None
        self.marker_pub.publish(
            self.make_markers(stamp, target_for_viz))

    def make_markers(self, stamp, target_pose):
        markers = MarkerArray()

        ego = Marker()
        ego.header.stamp = stamp
        ego.header.frame_id = 'odom'
        ego.ns = 'ego'
        ego.id = 0
        ego.type = Marker.CUBE
        ego.action = Marker.ADD
        ego.pose.position.x = self.ego.x
        ego.pose.position.y = self.ego.y
        ego.pose.position.z = 0.5 * self.body_height
        _, _, ego.pose.orientation.z, ego.pose.orientation.w = (
            self.yaw_to_quaternion(self.ego.yaw))
        ego.scale.x = self.ego_length
        ego.scale.y = self.ego_width
        ego.scale.z = self.body_height
        ego.color.r = 0.10
        ego.color.g = 0.85
        ego.color.b = 0.25
        ego.color.a = 0.85
        ego.lifetime.sec = 1
        markers.markers.append(ego)

        ego_arrow = Marker()
        ego_arrow.header = ego.header
        ego_arrow.ns = 'ego'
        ego_arrow.id = 1
        ego_arrow.type = Marker.ARROW
        ego_arrow.action = Marker.ADD
        ego_arrow.pose = ego.pose
        ego_arrow.pose.position.z = self.body_height + 0.02
        ego_arrow.scale.x = 0.30
        ego_arrow.scale.y = 0.04
        ego_arrow.scale.z = 0.06
        ego_arrow.color.r = 1.0
        ego_arrow.color.g = 1.0
        ego_arrow.color.b = 0.1
        ego_arrow.color.a = 1.0
        ego_arrow.lifetime = ego.lifetime
        markers.markers.append(ego_arrow)

        if target_pose is not None:
            target = Marker()
            target.header = ego.header
            target.ns = 'target_body'
            target.id = 0
            target.type = Marker.CUBE
            target.action = Marker.ADD
            target.pose.position.x = target_pose.x
            target.pose.position.y = target_pose.y
            target.pose.position.z = 0.5 * self.body_height
            _, _, target.pose.orientation.z, target.pose.orientation.w = (
                self.yaw_to_quaternion(target_pose.yaw))
            target.scale.x = self.target_length
            target.scale.y = self.target_width
            target.scale.z = self.body_height
            target.color.r = 0.9
            target.color.g = 0.15
            target.color.b = 0.1
            target.color.a = 0.85
            target.lifetime.sec = 1
            markers.markers.append(target)

            dock = Marker()
            dock.header = ego.header
            dock.ns = 'docking_goal'
            dock.id = 0
            dock.type = Marker.SPHERE
            dock.action = Marker.ADD
            dock.pose.position.x = self.algo.dock.x
            dock.pose.position.y = self.algo.dock.y
            dock.pose.position.z = 0.03
            dock.pose.orientation.w = 1.0
            dock.scale.x = dock.scale.y = dock.scale.z = 0.10
            dock.color.r = 1.0
            dock.color.g = 0.85
            dock.color.b = 0.0
            dock.color.a = 1.0
            dock.lifetime.sec = 1
            markers.markers.append(dock)

            carrot = Marker()
            carrot.header = ego.header
            carrot.ns = 'carrot'
            carrot.id = 0
            carrot.type = Marker.SPHERE
            carrot.action = Marker.ADD
            carrot.pose.position.x = self.algo.carrot[0]
            carrot.pose.position.y = self.algo.carrot[1]
            carrot.pose.position.z = 0.03
            carrot.pose.orientation.w = 1.0
            carrot.scale.x = carrot.scale.y = carrot.scale.z = 0.07
            carrot.color.r = 1.0
            carrot.color.g = 0.45
            carrot.color.b = 0.0
            carrot.color.a = 1.0
            carrot.lifetime.sec = 1
            markers.markers.append(carrot)

        return markers


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HardwareDockingController()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
