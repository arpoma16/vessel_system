"""Run a four-model inspection scenario at Viana do Castelo."""

import math

from vessel_system.gps_waypoints import waypoint_config

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    RegisterEventHandler, TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import AndSubstitution, LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


UAV_ALTITUDE = 14.0


def generate_launch_description():
    simulator = get_package_share_directory('asv_simulator')

    def include(filename, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(f'{simulator}/launch/{filename}.launch.py'),
            launch_arguments=arguments.items(),
        )

    def nautilus_node(executable, **parameters):
        return Node(
            package='vessel_system', executable=executable, namespace='nautilus',
            parameters=[{'use_sim_time': True, 'model': 'nautilus_vessel', **parameters}],
            output='screen',
        )

    mission = [
        Node(
            package='vessel_system', executable='uuv_controller', output='screen',
            parameters=[{
                'use_sim_time': True, 'start_mode': 'waypoint',
                'waypoint_file': LaunchConfiguration('waypoint_file'),
                'max_forward_speed': ParameterValue(
                    LaunchConfiguration('uuv_speed'), value_type=float),
                'max_yaw_rate': 0.40,
                'surge_gain': 0.65, 'yaw_rate_gain': 0.30,
            }],
        ),
        nautilus_node(
            'controller_node', approach_gain=1.0,
            max_speed=ParameterValue(LaunchConfiguration('nautilus_speed'), value_type=float),
        ),
        nautilus_node('motor_mixer'),
        nautilus_node(
            'waypoint_manager_node', waypoint_file=LaunchConfiguration('waypoint_file'),
            acceptance_radius=1.2,
            max_arrival_speed=ParameterValue(
                LaunchConfiguration('nautilus_arrival_speed'), value_type=float),
        ),
        Node(
            package='vessel_system', executable='x500wp_manager', output='screen',
            parameters=[{
                'use_sim_time': True, 'use_odometry': True,
                'waypoint_file': LaunchConfiguration('waypoint_file'),
                'takeoff_altitude': UAV_ALTITUDE, 'position_tolerance': 1.0,
                'takeoff_delay': 0.6,
                'max_horizontal_velocity': ParameterValue(
                    LaunchConfiguration('x500_speed'), value_type=float),
            }],
        ),
    ]

    wait_for_clock = ExecuteProcess(
        cmd=['ros2', 'topic', 'echo', '--once', '/clock', 'rosgraph_msgs/msg/Clock'],
        name='wait_for_durius_gazebo',
    )

    def schedule_mission(event, context):
        if event.returncode != 0 or context.is_shutdown:
            return []
        factor = float(LaunchConfiguration('real_time_factor').perform(context))
        if not math.isfinite(factor) or factor <= 0.0:
            raise ValueError('real_time_factor must be finite and greater than zero')
        actions = [TimerAction(period=LaunchConfiguration('mission_delay'), actions=mission)]
        if factor != 1.0:
            actions.insert(0, ExecuteProcess(
                cmd=['gz', 'service', '-s', '/world/viana_port/set_physics/blocking',
                     '--reqtype', 'gz.msgs.Physics', '--reptype', 'gz.msgs.Boolean',
                     '--timeout', '5000', '--req', f'real_time_factor: {factor}'],
                name='set_durius_simulation_rate',
                output='screen',
            ))
        return actions

    # View from south, with the initial Nautilus position in the left foreground.
    half_pitch = math.atan2(30, 62) / 2
    half_yaw = math.pi / 4
    qx = -math.sin(half_pitch) * math.sin(half_yaw)
    qy = math.sin(half_pitch) * math.cos(half_yaw)
    qz = math.cos(half_pitch) * math.sin(half_yaw)
    qw = math.cos(half_pitch) * math.cos(half_yaw)
    pose = (
        f'pose: {{position: {{x: -16, y: -70, z: 32}}, '
        f'orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}}}'
    )
    overview = ExecuteProcess(
        cmd=['bash', '-c', """
            for ((attempt = 0; attempt < 24; attempt++)); do
                response=$(gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera \
                    --reptype gz.msgs.Boolean --timeout 500 -r "$1" 2>/dev/null)
                if [[ "$response" == *"data: true"* ]]; then
                    exit 0
                fi
                sleep 0.5
            done
            echo 'Gazebo camera service unavailable' >&2
            exit 1
        """, 'durius-overview', pose],
        condition=IfCondition(AndSubstitution(
            LaunchConfiguration('wide_view'), AndSubstitution(
                NotSubstitution(LaunchConfiguration('headless')),
                LaunchConfiguration('start_gz_gui'),
            ),
        )),
        name='set_durius_overview',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('waypoint_file', default_value=waypoint_config('viana_port')),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('start_gz_gui', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value='vessel_viz.rviz'),
        DeclareLaunchArgument('mission_delay', default_value='0.0'),
        DeclareLaunchArgument(
            'real_time_factor', default_value='1.0',
            description='Target simulated seconds per wall second for Gazebo.',
        ),
        DeclareLaunchArgument('nautilus_speed', default_value='1.25'),
        DeclareLaunchArgument('nautilus_arrival_speed', default_value='1.4'),
        DeclareLaunchArgument('uuv_speed', default_value='0.70'),
        DeclareLaunchArgument('x500_speed', default_value='2.2'),
        DeclareLaunchArgument('wide_view', default_value='false'),
        RegisterEventHandler(OnProcessExit(
            target_action=wait_for_clock, on_exit=schedule_mission,
        )),
        include(
            'viana_durius_world', headless=LaunchConfiguration('headless'),
            start_gz_gui=LaunchConfiguration('start_gz_gui'),
            start_rviz=LaunchConfiguration('start_rviz'), rviz_with_headless='true',
            rviz_config=LaunchConfiguration('rviz_config'),
        ),
        wait_for_clock,
        overview,
    ])
