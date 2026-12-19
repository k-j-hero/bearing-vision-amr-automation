#!/usr/bin/env python3
"""Part B Unified Gazebo Classic 11 Logistics Cell Launch (Dobot Suction + L-Cutout Bench + Waffle Pi + 4-Stage Docking)."""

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
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_logistics = get_package_share_directory("bearing_logistics")
    pkg_desc = get_package_share_directory("bearing_description")
    pkg_gazebo_ros = get_package_share_directory("gazebo_ros")
    pkg_tb3_gz = get_package_share_directory("turtlebot3_gazebo")

    gui = LaunchConfiguration("gui")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")
    yaw_pose = LaunchConfiguration("yaw_pose")
    enable_orchestrator = LaunchConfiguration("enable_orchestrator")
    auto_start = LaunchConfiguration("auto_start")
    mes_api_url = LaunchConfiguration("mes_api_url")
    enable_mes_bridge = LaunchConfiguration("enable_mes_bridge")

    model_path = ":".join(
        p
        for p in [
            os.path.dirname(pkg_logistics),
            os.path.join(pkg_desc, "models"),
            os.path.join(pkg_tb3_gz, "models"),
            os.environ.get("GAZEBO_MODEL_PATH", ""),
        ]
        if p
    )

    xacro_file = os.path.join(pkg_logistics, "urdf", "dobot_magician_gazebo.urdf.xacro")
    controllers_yaml = os.path.join(pkg_logistics, "config", "dobot_controllers.yaml")
    robot_xml_raw = subprocess.check_output(
        ["xacro", xacro_file, f"controllers_yaml:={controllers_yaml}", "include_tb3_pad:=false"],
        text=True,
    )
    robot_xml = re.sub(r"<\?xml[^>]*\?>", "", robot_xml_raw)
    robot_xml = re.sub(r"<!--.*?-->", "", robot_xml, flags=re.S)
    robot_xml = re.sub(r"\s+", " ", robot_xml).strip()

    marker_sdf = os.path.join(pkg_desc, "models", "aruco_dock_marker", "model.sdf")
    waffle_sdf = os.path.join(pkg_tb3_gz, "models", "turtlebot3_waffle_pi", "model.sdf")

    spawn_tb3 = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity",
            "waffle_pi",
            "-file",
            waffle_sdf,
            "-robot_namespace",
            "/",
            "-x",
            x_pose,
            "-y",
            y_pose,
            "-z",
            "0.01",
            "-Y",
            yaw_pose,
            "-timeout",
            "20.0",
        ],
        output="screen",
    )

    spawn_dobot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-entity", "dobot_magician", "-topic", "/dobot/robot_description", "-timeout", "20.0"],
        output="screen",
    )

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
        parameters=[{"mode": "sim", "sim_backend": "gazebo", "use_sim_time": True}],
        output="screen",
    )

    orchestrator_node = Node(
        package="bearing_logistics",
        executable="orchestrator_node.py",
        name="bearing_orchestrator",
        condition=IfCondition(enable_orchestrator),
        parameters=[
            {
                "mode": "sim",
                "auto_start": auto_start,
                "mock_step_delay_ms": 150,
                "sim_workcell_mock": True,
                "sim_nav_bypass": True,
                "use_sim_time": True,
            }
        ],
        output="screen",
    )

    mes_cond = IfCondition(
        PythonExpression(["'", enable_orchestrator, "' == 'true' and '", enable_mes_bridge, "' == 'true'"])
    )
    mes_bridge_node = Node(
        package="bearing_logistics",
        executable="mes_bridge_node.py",
        name="mes_bridge",
        condition=mes_cond,
        parameters=[{"mes_api_url": mes_api_url}],
        output="screen",
    )

    log_shipper_node = Node(
        package="bearing_logistics",
        executable="log_shipper_node.py",
        name="log_shipper",
        condition=mes_cond,
        arguments=["--mes-url", mes_api_url, "--poll-interval-s", "0.8"],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("x_pose", default_value="-0.70"),
            DeclareLaunchArgument("y_pose", default_value="0.41"),
            DeclareLaunchArgument("yaw_pose", default_value="0.02"),
            DeclareLaunchArgument("enable_orchestrator", default_value="false"),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("mes_api_url", default_value="http://127.0.0.1:8000"),
            DeclareLaunchArgument("enable_mes_bridge", default_value="true"),
            SetEnvironmentVariable("TURTLEBOT3_MODEL", "waffle_pi"),
            SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
            SetEnvironmentVariable("GAZEBO_MODEL_PATH", model_path),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, "launch", "gzserver.launch.py"))
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, "launch", "gzclient.launch.py")),
                condition=IfCondition(gui),
            ),
            # 1. Waffle Pi spawned first in root '/' namespace before dobot gazebo_ros2_control
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_tb3_gz, "launch", "robot_state_publisher.launch.py")
                ),
                launch_arguments={"use_sim_time": "true"}.items(),
            ),
            spawn_tb3,
            # 2. Dobot Magician (suction cup) + L-cutout worktable spawned after Waffle Pi
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                namespace="dobot",
                parameters=[{"use_sim_time": True, "robot_description": robot_xml}],
                output="screen",
            ),
            RegisterEventHandler(OnProcessExit(target_action=spawn_tb3, on_exit=[spawn_dobot])),
            RegisterEventHandler(OnProcessExit(target_action=spawn_dobot, on_exit=[spawner_node])),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawner_node,
                    on_exit=[handover_node, orchestrator_node, mes_bridge_node, log_shipper_node],
                )
            ),
            # 3. Vertical ArUco ID=10 docking marker on table edge facing -X
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                arguments=[
                    "-entity",
                    "aruco_dock_marker",
                    "-file",
                    marker_sdf,
                    "-x",
                    "-0.045",
                    "-y",
                    "0.410",
                    "-z",
                    "0.0",
                    "-timeout",
                    "20.0",
                ],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="twist_mux_node.py",
                name="tb3_twist_mux",
                parameters=[{"use_sim_time": True}],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="aruco_dock_detector_node.py",
                name="tb3_aruco_dock_detector",
                parameters=[
                    {
                        "use_sim_time": True,
                        "image_topic": "/camera/image_raw",
                        "camera_info_topic": "/camera/camera_info",
                        "marker_id": 10,
                        "marker_size_m": 0.08,
                        "target_dx_m": 0.16,
                    }
                ],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="precision_dock_node.py",
                name="tb3_precision_dock",
                parameters=[{"use_sim_time": True, "mode": "sim", "target_dx_m": 0.16}],
                output="screen",
            ),
        ]
    )
