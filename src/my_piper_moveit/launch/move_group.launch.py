from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter

from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("piper", package_name="my_piper_moveit").to_moveit_configs()

    use_sim_time_arg  = DeclareLaunchArgument("use_sim_time", default_value="false")
    use_sim_time = SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time"))

    generated_launch = generate_move_group_launch(moveit_config)

    generated_launch.entities.insert(0, use_sim_time_arg)
    generated_launch.entities.insert(1, use_sim_time)
    return generated_launch
