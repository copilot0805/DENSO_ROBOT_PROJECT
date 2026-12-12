"""Camera USB + nhận AprilTag (M4).

    ros2 launch rc5_vision vision.launch.py                     # camera + tag
    ros2 launch rc5_vision vision.launch.py tags:=false         # chỉ camera (khi hiệu chuẩn)
    ros2 launch rc5_vision vision.launch.py device:=/dev/video2 tag_size:=0.048

Chạy song song được với real.launch.py / mirror.launch.py (camera dùng cổng riêng). TF camera -> tag
gắn vào khung camera_optical_frame của URDF, nên trong RViz thấy tag theo base_link (vị trí camera trong URDF
là giá trị tạm cho tới khi hiệu chuẩn tay–mắt, M5).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = PathJoinSubstitution([FindPackageShare('rc5_vision'), 'config', 'vision.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='/dev/video0'),
        DeclareLaunchArgument('tag_size', default_value='0.05', description='m, cạnh ô vuông đen'),
        DeclareLaunchArgument('tags', default_value='true', description='false: chỉ chạy camera'),
        Node(package='rc5_vision', executable='camera_node', name='camera', namespace='camera', output='screen',
             parameters=[cfg, {'device': LaunchConfiguration('device')}]),
        Node(package='rc5_vision', executable='tag_detector', name='tag_detector', output='screen',
             parameters=[cfg, {'tag_size': LaunchConfiguration('tag_size')}],
             condition=IfCondition(LaunchConfiguration('tags'))),
    ])
