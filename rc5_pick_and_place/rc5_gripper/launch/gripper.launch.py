"""Chỉ chạy driver kẹp (để thử riêng, không cần MoveIt):

    ros2 launch rc5_gripper gripper.launch.py port:=/dev/ttyACM0
    ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: close}"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('rc5_gripper'), 'config', 'st3215.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5ABA005110-if00', description='cổng USB của Bus Servo Driver HAT'),
        Node(
            package='rc5_gripper', executable='st3215_gripper_node', name='st3215_gripper',
            output='screen', parameters=[config, {'port': LaunchConfiguration('port')}],
        ),
    ])
