"""Robot ảo + MoveIt + RViz (không cần robot thật):

    ros2 launch rc5_moveit_config demo.launch.py
"""
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("rc5", package_name="rc5_moveit_config")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    return generate_demo_launch(moveit_config)
