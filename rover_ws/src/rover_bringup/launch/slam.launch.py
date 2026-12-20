"""Run mapping against an existing /scan and odometry TF source.

Full rover/simulation bringup already starts SLAM; do not run both together.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup = Path(get_package_share_directory('rover_bringup'))
    toolbox = Path(get_package_share_directory('slam_toolbox'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Set true only when a simulation or bag publishes /clock.'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=str(bringup / 'config' / 'rover_config.yaml'),
            description='ROS parameter YAML containing the slam_toolbox section.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(toolbox / 'launch' / 'online_async_launch.py')),
            launch_arguments={
                'slam_params_file': LaunchConfiguration('slam_params_file'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'autostart': 'true',
                'use_lifecycle_manager': 'false',
            }.items()),
    ])
