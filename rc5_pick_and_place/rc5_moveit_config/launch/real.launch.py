"""MoveIt + RViz + bộ chạy quỹ đạo RC5 (thay cho ros2_control của demo.launch.py).

Robot ảo trong node (không cần RC5, để thử chuỗi MoveIt -> bộ chạy quỹ đạo):
    ros2 launch rc5_moveit_config real.launch.py

Robot thật (RC5 qua RS-232; cần usbipd attach và đã chạy PAC trên RC5):
    ros2 launch rc5_moveit_config real.launch.py hw:=true port:=/dev/ttyUSB0
  Bộ chạy quỹ đạo mặc định TẮT ở chế độ này. Khi sẵn sàng (tay gần E-STOP), bật bằng:
    ros2 service call /rc5_trajectory_executor/enable std_srvs/srv/SetBool "{data: true}"

Kẹp thật ST3215 (Bus Servo Driver HAT A nối USB, đã usbipd attach):
    ros2 launch rc5_moveit_config real.launch.py gripper:=st3215 gripper_port:=/dev/ttyACM0
  (mặc định gripper:=virtual là kẹp ảo trong node)

Chỉ chạy một trong các launch: view_robot / mirror / demo / real.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(name):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('rc5_moveit_config'), 'launch', name])))


def generate_launch_description():
    hw = LaunchConfiguration('hw')
    port = LaunchConfiguration('port')
    gripper = LaunchConfiguration('gripper')
    gripper_port = LaunchConfiguration('gripper_port')
    use_st3215 = IfCondition(PythonExpression(["'", gripper, "' == 'st3215'"]))
    gripper_backend = PythonExpression(["'external' if '", gripper, "' == 'st3215' else 'virtual'"])
    gripper_config = PathJoinSubstitution([FindPackageShare('rc5_gripper'), 'config', 'st3215.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('hw', default_value='false',
                              description='true: nối RC5 thật (mặc định false: robot ảo trong node)'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0', description='cổng RS-232 tới RC5'),
        DeclareLaunchArgument('gripper', default_value='virtual',
                              description="virtual: kẹp ảo trong node; st3215: kẹp thật ST3215"),
        DeclareLaunchArgument('gripper_port', default_value='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5ABA005110-if00',
                              description='cổng USB của Bus Servo Driver HAT (khi gripper:=st3215)'),

        _include('static_virtual_joint_tfs.launch.py'),
        _include('rsp.launch.py'),
        _include('move_group_real.launch.py'),
        _include('moveit_rviz.launch.py'),

        # --- robot ảo ---
        Node(
            package='rc5_control', executable='rc5_trajectory_executor', name='rc5_trajectory_executor',
            output='screen', parameters=[{'mode': 'sim', 'gripper_backend': gripper_backend}], condition=UnlessCondition(hw),
        ),

        # --- robot thật ---
        Node(
            package='rc5_driver', executable='rs232_bridge_node', name='rs232_bridge_node',
            output='screen', parameters=[{'port': port}], condition=IfCondition(hw),
        ),
        Node(
            package='rc5_control', executable='rc5_trajectory_executor', name='rc5_trajectory_executor',
            output='screen', parameters=[{'mode': 'hw', 'gripper_backend': gripper_backend}], condition=IfCondition(hw),
        ),

        # --- kẹp thật ---
        Node(
            package='rc5_gripper', executable='st3215_gripper_node', name='st3215_gripper',
            output='screen', parameters=[gripper_config, {'port': gripper_port}], condition=use_st3215,
        ),
    ])
