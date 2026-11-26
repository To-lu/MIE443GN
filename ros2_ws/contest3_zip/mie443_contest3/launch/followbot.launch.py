from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory("mie443_contest3")
    default_params = os.path.join(pkg_share, "config", "follower_params.yaml")

    detection_topic = LaunchConfiguration(
        "detection_topic", default="/color/mobilenet_spatial_detections"
    )
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic", default="/person_follower/cmd_vel")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "detection_topic",
                default_value=detection_topic,
                description="DepthAI spatial detection topic",
            ),
            DeclareLaunchArgument(
                "cmd_vel_topic",
                default_value=cmd_vel_topic,
                description="cmd_vel output topic from followbot",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="YAML file with contest3 parameters",
            ),
            Node(
                package="mie443_contest3",
                executable="followbot.py",
                name="followbot",
                output="screen",
                parameters=[
                    {"detection_topic": detection_topic, "cmd_vel_topic": cmd_vel_topic},
                ],
            ),
            Node(
                package="mie443_contest3",
                executable="contest3_node",
                name="contest3_node",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
            ),
        ]
    )
