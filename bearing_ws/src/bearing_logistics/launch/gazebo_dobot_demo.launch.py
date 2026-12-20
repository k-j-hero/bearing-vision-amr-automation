#!/usr/bin/env python3
"""Gazebo Classic 11 Dobot Magician Handover Simulation Launch (F-B10~F-B13)."""

from __future__ import annotations

import os
import re
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_logistics = get_package_share_directory("bearing_logistics")
    pkg_gazebo_ros = get_package_share_directory("gazebo_ros")

    gui = LaunchConfiguration("gui")
    launch_handover_node = LaunchConfiguration("launch_handover_node")

    xacro_file = os.path.join(pkg_logistics, "urdf", "dobot_magician_gazebo.urdf.xacro")
    controllers_yaml = os.path.join(pkg_logistics, "config", "dobot_controllers.yaml")
    robot_xml_raw = subprocess.check_output(
        ["xacro", xacro_file, f"controllers_yaml:={controllers_yaml}"],
        text=True,
    )
    # Humble gazebo_ros2_control forwards robot_description through rcl CLI param parser,
    # which fails on XML comments / newlines. Minify cleanly to a single XML string.
    robot_xml = re.sub(r"<\?xml[^>]*\?>", "", robot_xml_raw)
    robot_xml = re.sub(r"<!--.*?-->", "", robot_xml, flags=re.S)
    robot_xml = re.sub(r"\s+", " ", robot_xml).strip()

    spawner_node = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "joint_trajectory_controller",
            "-c",
            "/dobot/controller_manager",
            "--controller-manager-timeout",
            "20",
        ],
        output="screen",
    )

    handover_node = Node(
        package="bearing_logistics",
        executable="dobot_handover_node.py",
        name="dobot_handover",
        condition=IfCondition(launch_handover_node),
        parameters=[{"mode": "sim", "sim_backend": "gazebo", "use_sim_time": True}],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("launch_handover_node", default_value="true"),
            SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
            SetEnvironmentVariable(
                "GAZEBO_MODEL_PATH",
                ":".join(
                    p for p in [os.path.dirname(pkg_logistics), os.environ.get("GAZEBO_MODEL_PATH", "")] if p
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, "launch", "gzserver.launch.py"))
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, "launch", "gzclient.launch.py")),
                condition=IfCondition(gui),
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                namespace="dobot",
                parameters=[{"use_sim_time": True, "robot_description": robot_xml}],
                output="screen",
            ),
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                arguments=["-entity", "dobot_magician", "-topic", "/dobot/robot_description", "-timeout", "20.0"],
                output="screen",
            ),
            spawner_node,
            RegisterEventHandler(
                OnProcessExit(target_action=spawner_node, on_exit=[handover_node])
            ),
        ]
    )
