#!/usr/bin/env python3
"""Unified Part B ROS 2 Bringup Launch (F-C10: mode=mock|sim|real)."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_desc = get_package_share_directory("bearing_description")
    laser_cfg = os.path.join(pkg_desc, "config", "laser_filters_waffle_pi.yaml")

    mode = LaunchConfiguration("mode")
    config_path = LaunchConfiguration("config_path")
    use_sim_time = LaunchConfiguration("use_sim_time")
    auto_start = LaunchConfiguration("auto_start")
    mock_step_delay_ms = LaunchConfiguration("mock_step_delay_ms")
    bind_host = LaunchConfiguration("bind_host")
    bind_port = LaunchConfiguration("bind_port")
    mes_api_url = LaunchConfiguration("mes_api_url")
    enable_bridge = LaunchConfiguration("enable_bridge")
    enable_shipper = LaunchConfiguration("enable_shipper")
    enable_laser_filter = LaunchConfiguration("enable_laser_filter")
    enable_dock_detector = LaunchConfiguration("enable_dock_detector")
    camera_image_topic = LaunchConfiguration("camera_image_topic")
    camera_info_topic = LaunchConfiguration("camera_info_topic")
    camera_calibration_yaml = LaunchConfiguration("camera_calibration_yaml")
    dock_marker_id = LaunchConfiguration("dock_marker_id")
    dock_marker_size_m = LaunchConfiguration("dock_marker_size_m")
    dock_target_dx_m = LaunchConfiguration("dock_target_dx_m")
    dobot_teach_config_path = LaunchConfiguration("dobot_teach_config_path")

    non_mock_cond = IfCondition(
        PythonExpression(["'", enable_dock_detector, "' == 'true' and '", mode, "' != 'mock'"])
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="mock", choices=["mock", "sim", "real"]),
            DeclareLaunchArgument("config_path", default_value=""),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("mock_step_delay_ms", default_value="200"),
            DeclareLaunchArgument("bind_host", default_value="0.0.0.0"),
            DeclareLaunchArgument("bind_port", default_value="8081"),
            DeclareLaunchArgument("mes_api_url", default_value="http://127.0.0.1:8000"),
            DeclareLaunchArgument("enable_bridge", default_value="true"),
            DeclareLaunchArgument("enable_shipper", default_value="true"),
            DeclareLaunchArgument("enable_dock_detector", default_value="true"),
            DeclareLaunchArgument("enable_laser_filter", default_value="false"),
            DeclareLaunchArgument("camera_image_topic", default_value="/tb3/front_camera/image_raw/compressed"),
            DeclareLaunchArgument("camera_info_topic", default_value="/tb3/front_camera/camera_info"),
            DeclareLaunchArgument("camera_calibration_yaml", default_value=""),
            DeclareLaunchArgument("dock_marker_id", default_value="10"),
            DeclareLaunchArgument("dock_marker_size_m", default_value="0.06"),
            DeclareLaunchArgument("dock_target_dx_m", default_value="0.30"),
            DeclareLaunchArgument("dobot_teach_config_path", default_value=""),
            Node(
                package="bearing_logistics",
                executable="twist_mux_node.py",
                name="tb3_twist_mux",
                parameters=[{"config_path": config_path, "use_sim_time": use_sim_time}],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="dobot_handover_node.py",
                name="dobot_handover",
                parameters=[
                    {
                        "config_path": config_path,
                        "teach_config_path": dobot_teach_config_path,
                        "mode": mode,
                        "use_sim_time": use_sim_time,
                    }
                ],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="precision_dock_node.py",
                name="tb3_precision_dock",
                parameters=[
                    {
                        "config_path": config_path,
                        "mode": mode,
                        "target_dx_m": dock_target_dx_m,
                        "use_sim_time": use_sim_time,
                    }
                ],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="aruco_dock_detector_node.py",
                name="tb3_aruco_dock_detector",
                condition=non_mock_cond,
                parameters=[
                    {
                        "image_topic": camera_image_topic,
                        "camera_info_topic": camera_info_topic,
                        "calibration_yaml": camera_calibration_yaml,
                        "marker_id": dock_marker_id,
                        "marker_size_m": dock_marker_size_m,
                        "target_dx_m": dock_target_dx_m,
                        "use_sim_time": use_sim_time,
                    }
                ],
                output="screen",
            ),
            Node(
                package="laser_filters",
                executable="scan_to_scan_filter_chain",
                name="tb3_standoff_scan_filter",
                condition=IfCondition(enable_laser_filter),
                parameters=[laser_cfg, {"use_sim_time": use_sim_time}],
                remappings=[("scan", "/scan"), ("scan_filtered", "/scan_filtered")],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="orchestrator_node.py",
                name="bearing_orchestrator",
                parameters=[
                    {
                        "config_path": config_path,
                        "mode": mode,
                        "auto_start": auto_start,
                        "mock_step_delay_ms": mock_step_delay_ms,
                        "use_sim_time": use_sim_time,
                    }
                ],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="mes_bridge_node.py",
                name="mes_bridge",
                condition=IfCondition(enable_bridge),
                parameters=[
                    {
                        "config_path": config_path,
                        "bind_host": bind_host,
                        "bind_port": bind_port,
                        "mes_api_url": mes_api_url,
                    }
                ],
                output="screen",
            ),
            Node(
                package="bearing_logistics",
                executable="log_shipper_node.py",
                name="log_shipper",
                condition=IfCondition(enable_shipper),
                arguments=["--config", config_path, "--mes-url", mes_api_url, "--poll-interval-s", "0.8"],
                output="screen",
            ),
        ]
    )
