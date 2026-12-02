"""Run independent waypoint controllers for the two surface vessels."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    actions = [DeclareLaunchArgument('waypoint_file', default_value='')]
    for model in ('tug_boat', 'nautilus_vessel'):
        argument = f'control_{model}'
        actions.append(DeclareLaunchArgument(argument, default_value='true'))
        actions.append(GroupAction(
            condition=IfCondition(LaunchConfiguration(argument)),
            actions=[
                Node(package='vessel_system', executable=executable,
                     namespace='nautilus' if model == 'nautilus_vessel' else model, parameters=[{'model': model, 'waypoint_file': ParameterValue(LaunchConfiguration('waypoint_file'), value_type=str)}],
                     output='screen')
                for executable in ('usv_controller', 'usv_motor_mixer')
            ],
        ))
    return LaunchDescription(actions)
