#!/usr/bin/env python3
"""TB3 Waffle Pi Nav2 + LiDAR Standoff Filter Launch (F-B15c, F-B16).

Starts laser_filters (/scan -> /scan_filtered) and nav2_bringup with nav2_waffle_pi.yaml,
remapping Nav2 /cmd_vel -> /cmd_vel_nav so tb3_twist_mux enforces E-Stop > dock > nav.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def generate_launch_description() -> LaunchDescription:
    pkg_logistics = get_package_share_directory("bearing_logistics")
    pkg_desc = get_package_share_directory("bearing_description")
    pkg_nav2 = get_package_share_directory("nav2_bringup")

    default_nav2_params = os.path.join(pkg_logistics, "config", "nav2_waffle_pi.yaml")
    default_laser_cfg = os.path.join(pkg_desc, "config", "laser_filters_waffle_pi.yaml")

    map_yaml = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    enable_laser_filter = LaunchConfiguration("enable_laser_filter")

    return LaunchDescription(
        [
            DeclareLaunchArgument("map", description="Absolute path to SLAM map .yaml file"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("params_file", default_value=default_nav2_params),
            DeclareLaunchArgument("autostart", default_value="true"),
            DeclareLaunchArgument("enable_laser_filter", default_value="true"),
            Node(
                package="laser_filters",
                executable="scan_to_scan_filter_chain",
                name="tb3_standoff_scan_filter",
                condition=IfCondition(enable_laser_filter),
                parameters=[default_laser_cfg, {"use_sim_time": use_sim_time}],
                remappings=[("scan", "/scan"), ("scan_filtered", "/scan_filtered")],
                output="screen",
            ),
            GroupAction(
                actions=[
                    SetRemap(src="/cmd_vel", dst="/cmd_vel_nav"),
                    SetRemap(src="cmd_vel", dst="/cmd_vel_nav"),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(pkg_nav2, "launch", "bringup_launch.py")
                        ),
                        launch_arguments={
                            "map": map_yaml,
                            "use_sim_time": use_sim_time,
                            "params_file": params_file,
                            "autostart": autostart,
                        }.items(),
                    ),
                ]
            ),
        ]
    )
