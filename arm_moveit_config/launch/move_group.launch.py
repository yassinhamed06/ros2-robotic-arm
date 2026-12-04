from launch import LaunchDescription
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():

    moveit_config = MoveItConfigsBuilder(
        "robotic_arm",
        package_name="arm_moveit_config"
    ).to_moveit_configs()

    ld = generate_move_group_launch(moveit_config)

    return LaunchDescription([
        SetParameter(name="use_sim_time", value=True),
        *ld.entities
    ])
