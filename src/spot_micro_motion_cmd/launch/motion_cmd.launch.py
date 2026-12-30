import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_simulation = LaunchConfiguration("use_simulation")
    config_dir = os.path.join(get_package_share_directory("spot_micro_motion_cmd"), "config")

    return LaunchDescription([
        DeclareLaunchArgument("use_simulation", default_value="True"),
        Node(
            condition=IfCondition(use_simulation),
            package="spot_micro_motion_cmd",
            executable="spot_micro_motion_cmd_node",
            name="spot_micro_motion_cmd",
            parameters=[os.path.join(config_dir, "sim_sparke_params.yaml")],
        ),
        Node(
            condition=UnlessCondition(use_simulation),
            package="spot_micro_motion_cmd",
            executable="spot_micro_motion_cmd_node",
            name="spot_micro_motion_cmd",
            parameters=[os.path.join(config_dir, "sparke_params.yaml")],
        ),
    ])
