"""Real-vehicle ArUco docking: camera, detector, planner, optional chassis."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    docking_share = get_package_share_directory('Docking_pkg')
    aruco_share = get_package_share_directory('aruco')

    default_camera_yaml = os.path.join(
        docking_share, 'config', 'smallbot_camera.yaml')
    default_camera_info = Path(os.path.join(
        docking_share, 'config', 'smallbot_camera_info.yaml')).as_uri()
    rviz_config = os.path.join(docking_share, 'config', 'docking.rviz')
    aruco_launch = os.path.join(
        aruco_share, 'launch', 'aruco_det.launch.py')

    video_device = LaunchConfiguration('video_device')
    pixel_format = LaunchConfiguration('pixel_format')
    image_width = LaunchConfiguration('image_width')
    image_height = LaunchConfiguration('image_height')
    framerate = LaunchConfiguration('framerate')
    camera_param_path = LaunchConfiguration('camera_param_path')
    camera_info_url = LaunchConfiguration('camera_info_url')
    camera_raw_topic = LaunchConfiguration('camera_raw_topic')
    camera_compressed_topic = LaunchConfiguration(
        'camera_compressed_topic')
    start_camera = LaunchConfiguration('start_camera')
    start_republisher = LaunchConfiguration('start_republisher')
    auto_enable = LaunchConfiguration('auto_enable')
    use_rviz = LaunchConfiguration('rviz')

    detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(aruco_launch),
        launch_arguments={
            'camera_topic': camera_compressed_topic,
            'output_topic': '/aruco_det_image',
            'dictionary_type': '10',
            'marker_length': LaunchConfiguration('marker_length'),
            'target_id': LaunchConfiguration('primary_id'),
            'camera_parameters': camera_param_path,
            'camera_frame': 'camera_optical_frame',
        }.items(),
    )

    camera = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        output='screen',
        condition=IfCondition(start_camera),
        parameters=[{
            'video_device': video_device,
            'pixel_format': pixel_format,
            'image_width': image_width,
            'image_height': image_height,
            'framerate': framerate,
            'io_method': 'mmap',
            'frame_id': 'camera_optical_frame',
            'camera_name': 'smallbot_camera',
            'camera_info_url': camera_info_url,
            'brightness': -1,
        }],
        remappings=[
            ('image_raw', camera_raw_topic),
            ('camera_info', '/usb_cam/camera_info'),
        ],
    )

    image_republisher = Node(
        package='image_transport',
        executable='republish',
        name='aruco_image_republisher',
        output='screen',
        condition=IfCondition(start_republisher),
        arguments=['raw', 'compressed'],
        parameters=[{
            'in_transport': 'raw',
            'out_transport': 'compressed',
        }],
        remappings=[
            ('in', camera_raw_topic),
            ('out/compressed', camera_compressed_topic),
        ],
    )

    planner = Node(
        package='Docking_pkg',
        executable='hardware_docking_controller.py',
        name='hardware_docking_controller',
        output='screen',
        parameters=[{
            'auto_enable': auto_enable,
            'pose_topic': '/camera_link_state',
            'balance_topic': '/balance_date_b1',
            'enable_topic': '/docking/enable',
            'speed_topic': '/docking/target_speed',
            'yaw_rate_topic': '/docking/target_yaw_rate',
            'cmd_vel_topic': '/docking/auto_cmd_vel',
            'control_period': 0.05,
            'pose_timeout': 0.50,
            'balance_timeout': 0.30,
            'max_speed': LaunchConfiguration('max_speed'),
            'max_yaw_rate_deg': LaunchConfiguration('max_yaw_rate_deg'),
            'desired_center_distance': 0.52,
            'target_length': 0.52,
            'target_width': 0.45,
            'ego_length': 0.52,
            'ego_width': 0.45,
            'body_height': 0.20,
            'target_world_yaw': LaunchConfiguration('target_world_yaw'),
            'camera_x': LaunchConfiguration('camera_mount_x'),
            'camera_y': LaunchConfiguration('camera_mount_y'),
            'camera_yaw': 0.0,
            'path_mode': 'quintic',
            'allow_backup': False,
            'replan_static_spline': False,
            'spline_min_speed': 0.04,
            'spline_max_curvature': 20.0,
            'use_line_estimator': False,
            'max_accel': LaunchConfiguration('max_accel'),
            'max_decel': LaunchConfiguration('max_decel'),
            'max_angular': LaunchConfiguration('max_angular'),
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('pixel_format', default_value='mjpeg2rgb'),
        DeclareLaunchArgument('image_width', default_value='1280'),
        DeclareLaunchArgument('image_height', default_value='720'),
        DeclareLaunchArgument('framerate', default_value='10.0'),
        DeclareLaunchArgument(
            'camera_param_path', default_value=default_camera_yaml),
        DeclareLaunchArgument(
            'camera_info_url', default_value=default_camera_info),
        DeclareLaunchArgument(
            'camera_raw_topic', default_value='/image_raw'),
        DeclareLaunchArgument(
            'camera_compressed_topic',
            default_value='/image_raw/compressed'),
        DeclareLaunchArgument('start_camera', default_value='true'),
        DeclareLaunchArgument('start_republisher', default_value='true'),
        DeclareLaunchArgument(
            'auto_enable',
            default_value='false',
            description='规划器启动后是否自动允许输出'),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='是否启动 RViz 查看实车轨迹和位姿'),
        DeclareLaunchArgument('marker_length', default_value='0.08'),
        DeclareLaunchArgument('primary_id', default_value='0'),
        DeclareLaunchArgument('target_world_yaw', default_value='0.0'),
        DeclareLaunchArgument('camera_mount_x', default_value='0.35'),
        DeclareLaunchArgument('camera_mount_y', default_value='0.0'),
        DeclareLaunchArgument('max_speed', default_value='0.35'),
        DeclareLaunchArgument('max_yaw_rate_deg', default_value='45.0'),
        DeclareLaunchArgument('max_accel', default_value='0.35'),
        DeclareLaunchArgument('max_decel', default_value='0.55'),
        DeclareLaunchArgument('max_angular', default_value='0.80'),
        detector,
        camera,
        image_republisher,
        planner,
        rviz,
    ])
