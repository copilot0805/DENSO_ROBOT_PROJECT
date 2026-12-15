"""Camera USB + nhận AprilTag (M4) + TF camera từ M5 + định vị vật (M6).

    ros2 launch rc5_vision vision.launch.py                     # camera + tag + TF M5 + object_locator
    ros2 launch rc5_vision vision.launch.py tags:=false         # chỉ camera (khi hiệu chuẩn nội)
    ros2 launch rc5_vision vision.launch.py extrinsics:=false objects:=false   # như M4 (khi thu mẫu M5)
    ros2 launch rc5_vision vision.launch.py device:=/dev/video2 tag_size:=0.048

Chạy song song được với real.launch.py / mirror.launch.py (camera dùng cổng riêng).
TF: base_link -> camera_fixed_optical_frame (static, đọc config/camera_extrinsics.yaml, kết quả M5)
    -> tag_<id> (tag_detector) ; base_link -> object_<id> (object_locator).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def extrinsics_args(path):
    """camera_extrinsics.yaml -> tham số dòng lệnh cho static_transform_publisher."""
    with open(path) as f:
        e = yaml.safe_load(f)
    t, r = e['translation'], e['rotation']
    return ['--x', str(t['x']), '--y', str(t['y']), '--z', str(t['z']),
            '--qx', str(r['x']), '--qy', str(r['y']), '--qz', str(r['z']), '--qw', str(r['w']),
            '--frame-id', e['parent_frame'], '--child-frame-id', e['child_frame']]


def generate_launch_description():
    share = get_package_share_directory('rc5_vision')
    cfg = PathJoinSubstitution([FindPackageShare('rc5_vision'), 'config', 'vision.yaml'])
    ext = os.path.join(share, 'config', 'camera_extrinsics.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='/dev/video0'),
        DeclareLaunchArgument('tag_size', default_value='0.05', description='m, cạnh ô vuông đen'),
        DeclareLaunchArgument('tags', default_value='true', description='false: chỉ chạy camera'),
        DeclareLaunchArgument('extrinsics', default_value='true',
                              description='phát static TF base_link -> camera từ camera_extrinsics.yaml (M5)'),
        DeclareLaunchArgument('objects', default_value='true', description='chạy object_locator (M6)'),
        Node(package='rc5_vision', executable='camera_node', name='camera', namespace='camera', output='screen',
             parameters=[cfg, {'device': LaunchConfiguration('device')}]),
        Node(package='rc5_vision', executable='tag_detector', name='tag_detector', output='screen',
             parameters=[cfg, {'tag_size': LaunchConfiguration('tag_size')}],
             condition=IfCondition(LaunchConfiguration('tags'))),
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_extrinsics_tf',
             arguments=extrinsics_args(ext), condition=IfCondition(LaunchConfiguration('extrinsics'))),
        Node(package='rc5_vision', executable='object_locator', name='object_locator', output='screen',
             parameters=[cfg], condition=IfCondition(LaunchConfiguration('objects'))),
    ])
