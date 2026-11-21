"""Explicit real navigation startup; measurements and a saved map are required."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
from xlerobot_bridge.node import load_config
from xlerobot_bridge.task_config import load_tasks
from xlerobot_bridge.nav_config import prepare


def setup(context):
    own = Path(get_package_share_directory('xlerobot_bridge'))
    upstream = Path(get_package_share_directory('nav2_bringup'))
    map_path = Path(LaunchConfiguration('map').perform(context)).resolve(strict=True)
    _, limits = load_config(LaunchConfiguration('robot_config').perform(context), 'readonly', False)
    tasks = load_tasks(LaunchConfiguration('tasks_config').perform(context), limits)
    params = prepare(yaml.safe_load((upstream/'params/nav2_params.yaml').read_text()),
                     tasks, limits, own/'config/navigate_without_recovery.xml')
    output = Path(LaunchConfiguration('generated_params').perform(context))
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(yaml.safe_dump(params))
    return [GroupAction(actions=[SetRemap(src='/cmd_vel', dst='/xlerobot/nav_cmd_vel'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(upstream/'launch/bringup_launch.py')),
            launch_arguments={'map': str(map_path), 'params_file': str(output),
                              'use_sim_time': 'false', 'slam': 'false',
                              'use_composition': 'False', 'autostart': 'true'}.items())])]


def generate_launch_description():
    own = Path(get_package_share_directory('xlerobot_bridge'))
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('robot_config', default_value=str(own/'config/robot_control.yaml')),
        DeclareLaunchArgument('tasks_config', default_value=str(own/'config/autonomy.yaml')),
        DeclareLaunchArgument('generated_params', default_value=str(Path.home()/'.ros/xlerobot/nav2-measured.yaml')),
        OpaqueFunction(function=setup)])
