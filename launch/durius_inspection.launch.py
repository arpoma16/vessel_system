"""Run a four-model inspection scenario at Viana do Castelo."""

import math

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


DURIUS_XY = (0.0, 0.0)
UAV_ALTITUDE = 14.0
UUV_DEPTH = 2.5


def inspection_path(radius):
    """Five distinct vertices, with the first repeated to close the lap."""
    x, y = DURIUS_XY
    points = []
    for index in range(5):
        angle = -math.pi / 2 + index * math.tau / 5
        points.append((x + radius * math.cos(angle), y + radius * math.sin(angle)))
    return [coordinate for point in (*points, points[0]) for coordinate in point]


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

    # The DURIUS floater radius is 8.8 m. Even the middle of each
    # Nautilus chord is 14.5*cos(pi/5) = 11.7 m from its center.
    surface_path = inspection_path(14.5)
    outer_path = inspection_path(18.0)
    # Start the X500 lap at the southwest vertex closest to Nautilus.
    southwest = outer_path[8:10]
    air_path = southwest + outer_path[:8] + southwest
    # Along the inspection loop the port mesh is at least 4.85 m deep.
    underwater_path = [
        value for x, y in zip(outer_path[::2], outer_path[1::2])
        for value in (x, y, UUV_DEPTH)
    ]
    mission = [
        Node(
            package='vessel_system', executable='uuv_controller', output='screen',
            parameters=[{
                'use_sim_time': True, 'start_mode': 'waypoint',
                'waypoints_enu_depth': underwater_path,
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
            'waypoint_manager_node', waypoints_xy=surface_path,
            acceptance_radius=1.2,
            max_arrival_speed=ParameterValue(
                LaunchConfiguration('nautilus_arrival_speed'), value_type=float),
        ),
        Node(
            package='vessel_system', executable='x500wp_manager', output='screen',
            parameters=[{
                'use_sim_time': True, 'use_odometry': True, 'waypoints_xy': air_path,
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
