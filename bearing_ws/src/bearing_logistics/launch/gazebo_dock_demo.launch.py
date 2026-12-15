#!/usr/bin/env python3
"""Gazebo Classic 11 Precision Docking Demo Launch (Waffle Pi + ArUco Marker + Dock Nodes)."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_desc = get_package_share_directory("bearing_description")
    pkg_gazebo_ros = get_package_share_directory("gazebo_ros")
    pkg_tb3_gz = get_package_share_directory("turtlebot3_gazebo")

    gui = LaunchConfiguration("gui", default="true")
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    x_pose = LaunchConfiguration("x_pose", default="0.00")
    y_pose = LaunchConfiguration("y_pose", default="0.03")
    yaw_pose = LaunchConfiguration("yaw_pose", default="0.08")

    desc_models = os.path.join(pkg_desc, "models")
    tb3_models = os.path.join(pkg_tb3_gz, "models")
    existing_model_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    model_path = ":".join(p for p in [desc_models, tb3_models, existing_model_path] if p)

    world_path = os.path.join(pkg_desc, "worlds", "docking_test.world")
    waffle_sdf = os.path.join(pkg_tb3_gz, "models", "turtlebot3_waffle_pi", "model.sdf")

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("x_pose", default_value="0.00"),
            DeclareLaunchArgument("y_pose", default_value="0.03"),
            DeclareLaunchArgument("yaw_pose", default_value="0.08"),
            SetEnvironmentVariable("TURTLEBOT3_MODEL", "waffle_pi"),
            SetEnvironmentVariable("GAZEBO_MODEL_PATH", model_path),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, "launch", "gzserver.launch.py")),
                launch_arguments={"world": world_path}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, "launch", "gzclient.launch.py")),
                condition=IfCondition(gui),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_tb3_gz, "launch", "robot_state_publisher.launch.py")
                ),
                launch_arguments={"use_sim_time": use_sim_time}.items(),
            ),
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                arguments=[
                    "-entity",
                    "waffle_pi",
                    "-file",
                    waffle_sdf,
                    "-x",
                    x_pose,
                    "-y",
                    y_pose,
                    "-z",
                    "0.01",
                    "-Y",
                    yaw_pose,
                ],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="twist_mux_node.py",
                name="tb3_twist_mux",
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="aruco_dock_detector_node.py",
                name="tb3_aruco_dock_detector",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "image_topic": "/camera/image_raw",
                        "camera_info_topic": "/camera/camera_info",
                        "marker_id": 10,
                        "marker_size_m": 0.08,
                        "target_dx_m": 0.30,
                    }
                ],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="precision_dock_node.py",
                name="tb3_precision_dock",
                parameters=[{"use_sim_time": use_sim_time, "mode": "sim"}],
                output="screen",
            ),
        ]
    )
