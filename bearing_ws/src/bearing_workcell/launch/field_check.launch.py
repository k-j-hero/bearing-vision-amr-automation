"""Explicit fallback host selection. This launch file cannot start a second master."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('host', choices=['laptop', 'jetson']),
        ExecuteProcess(cmd=['python3', '-m', 'bearing_workcell.field_check',
                            '--host', LaunchConfiguration('host')], output='screen'),
    ])
