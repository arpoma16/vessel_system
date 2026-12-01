"""Launch the full inspection fleet in viana_port."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    launch_file = Path(get_package_share_directory('vessel_system')) / 'launch'
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file / 'fleet_inspection.launch.py')),
            launch_arguments={'world': 'viana_port'}.items(),
        ),
    ])
