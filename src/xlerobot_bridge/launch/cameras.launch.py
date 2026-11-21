from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = str(Path(get_package_share_directory("xlerobot_bridge")) / "config/cameras.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=config),
        Node(package="xlerobot_bridge", executable="cameras", output="screen",
             parameters=[LaunchConfiguration("config")]),
    ])
