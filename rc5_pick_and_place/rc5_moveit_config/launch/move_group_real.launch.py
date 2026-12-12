"""move_group dùng cho robot thật: giống move_group.launch.py nhưng tắt giám sát thời gian thực thi
(xem config/moveit_controllers_real.yaml)."""
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("rc5", package_name="rc5_moveit_config")
        .planning_pipelines(pipelines=["ompl"])
        .trajectory_execution(file_path="config/moveit_controllers_real.yaml")
        .to_moveit_configs()
    )
    return generate_move_group_launch(moveit_config)
