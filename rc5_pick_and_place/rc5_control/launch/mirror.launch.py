"""Robot ảo đi theo robot thật: đọc /rc5/curjnt_deg (do rc5_driver phát) rồi hiển thị trong RViz.

Terminal 1:  ros2 run rc5_driver jog_all          (hoặc rs232_bridge_node)
Terminal 2:  ros2 launch rc5_control mirror.launch.py
"""
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution([FindPackageShare('rc5_description'), 'urdf', 'rc5.xacro'])
    rviz_config = PathJoinSubstitution([FindPackageShare('rc5_description'), 'rviz', 'rc5.rviz'])

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file]),
        value_type=str,
    )

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rc5_control',
            executable='curjnt_to_joint_states',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
        ),
    ])
