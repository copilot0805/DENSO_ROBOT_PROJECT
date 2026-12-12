"""Xem robot trong RViz, kéo thanh trượt để đổi góc khớp (chưa cần MoveIt, chưa cần robot thật).

    ros2 launch rc5_description view_robot.launch.py
    ros2 launch rc5_description view_robot.launch.py camera_xyz:="0.05 0 0.03"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution([FindPackageShare('rc5_description'), 'urdf', 'rc5.xacro'])
    rviz_config = PathJoinSubstitution([FindPackageShare('rc5_description'), 'rviz', 'rc5.rviz'])

    camera_xyz = LaunchConfiguration('camera_xyz')
    camera_rpy = LaunchConfiguration('camera_rpy')
    tcp_z = LaunchConfiguration('tcp_z')

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ', xacro_file,
            ' camera_xyz:="', camera_xyz, '"',
            ' camera_rpy:="', camera_rpy, '"',
            ' tcp_z:=', tcp_z,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument('camera_xyz', default_value='0.05 0 0.03',
                              description='Vị trí camera_link so với link_6 (m)'),
        DeclareLaunchArgument('camera_rpy', default_value='0 -1.5707963267949 0',
                              description='Hướng camera_link so với link_6 (rad)'),
        DeclareLaunchArgument('tcp_z', default_value='0.142',
                              description='Khoảng cách từ mặt bích link_6 tới điểm kẹp (m)'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
        ),
    ])
