from moveit_configs_utils import MoveItConfigsBuilder
from launch_ros.actions import SetParameter
from launch import LaunchDescription

from moveit_configs_utils.launches import generate_move_group_launch


#def generate_launch_description():
#    moveit_config = MoveItConfigsBuilder("name", package_name="my_moveit_config").to_moveit_configs()
#    return generate_move_group_launch(moveit_config)

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("name", package_name="my_moveit_config").to_moveit_configs()
    return LaunchDescription([
        SetParameter(name="use_sim_time", value=True),  # applies to every node launched after it
        *generate_move_group_launch(moveit_config).entities,
    ])