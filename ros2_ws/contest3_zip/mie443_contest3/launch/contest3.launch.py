import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("mie443_contest3")
    default_params = os.path.join(pkg_share, "config", "follower_params.yaml")
    params_file = LaunchConfiguration("params_file", default=default_params)

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="YAML file with follower and contest parameters",
            ),
            Node(
                package="mie443_contest3",
                executable="person_follower_node",
                name="person_follower_node",
                output="screen",
                parameters=[params_file],
            ),
            Node(
                package="mie443_contest3",
                executable="contest3_node",
                name="contest3_node",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )
