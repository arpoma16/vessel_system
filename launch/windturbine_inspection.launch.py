"""Approach the offshore turbine, launch X500 and inspect the platform."""

from pathlib import Path

from vessel_system.gps_waypoints import waypoint_config

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


START_CLEARANCE = 30.0


def generate_launch_description():
    simulator = Path(get_package_share_directory('asv_simulator'))
    vessel_parameters = {'model': 'tug_boat', 'use_sim_time': True}

    def vessel_node(executable, **parameters):
        return Node(
            package='vessel_system', executable=executable, namespace='tug_boat',
            parameters=[{**vessel_parameters, **parameters}], output='screen',
        )

    return LaunchDescription([
        DeclareLaunchArgument('waypoint_file', default_value=waypoint_config('ocean_world')),
        DeclareLaunchArgument('headless', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulator / 'launch' / 'ocean_world.launch.py')),
            launch_arguments={
                'headless': LaunchConfiguration('headless'),
                'vessel_clearance': str(START_CLEARANCE),
                'start_rviz': 'true',
                'rviz_with_headless': 'true',
                'include_uuv': 'false',
            }.items(),
        ),
        vessel_node(
            'usv_path_manager', waypoint_file=LaunchConfiguration('waypoint_file'), entry_speed=0.95, entry_length=24.0,
            path_mode='continuous_path',
        ),
        vessel_node('usv_motor_mixer', preserve_surge=True),
        Node(
            package='vessel_system', executable='uav_controller', output='screen',
            parameters=[{
                'use_sim_time': True, 'use_odometry': True,
                'takeoff_altitude': 24.0, 'takeoff_delay': 0.6,
                'takeoff_vessel_radius': 28.0,
                'waypoint_file': LaunchConfiguration('waypoint_file'),
                'return_to_takeoff': True, 'position_tolerance': 0.8,
                'max_horizontal_velocity': 2.0,
            }],
        ),
    ])
