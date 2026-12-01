"""Run the DURIUS inspection with a delayed departure and a wide view."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    mission = Path(get_package_share_directory('vessel_system')) / 'launch'
    defaults = {
        'headless': 'false',
        'start_gz_gui': 'true',
        'start_rviz': 'true',
        'rviz_config': 'vessel_viz.rviz',
        'mission_delay': '15.0',
        'real_time_factor': '2.0',
        'wide_view': 'true',
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(mission / 'durius_inspection.launch.py')),
            launch_arguments={name: LaunchConfiguration(name) for name in defaults}.items(),
        ),
    ])
