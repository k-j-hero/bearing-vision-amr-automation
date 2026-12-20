#!/usr/bin/env python3
"""Part B Unified FULL-PROCESS Gazebo Classic 11 + MES E2E Demo Launch.

Combines ALL modeled hardware inside ONE Gazebo Classic 11 world:
  - Dobot Magician (`.dae` vacuum suction, `/dobot`)
  - SO-101 6-DOF Arm (Part A STL URDF + `gazebo_ros2_control`, `/so101`, READ-ONLY reuse)
  - Conveyor Belt (`tread` + motor + chute + gate, Part A READ-ONLY reuse)
  - Overhead RealSense D435i Camera (`/d435i/color/image_raw`, Part A READ-ONLY reuse)
  - Team `suction_tray_v2` meshes (`SLOT_A`, `SLOT_B`) + dynamic 608ZZ/607ZZ/606ZZ bearings
  - TurtleBot3 Waffle Pi (`/` root namespace, front camera `/camera/image_raw`) +
    `waffle_pi_tray_deck_m3_v3` on M3 standoffs
  - Vertical ArUco ID=10 Docking Marker + L-Cutout Bench + Drop-off Pad
  - Full ROS 2 + Modbus TCP (:5020) + Orchestrator (`sim_workcell_mock:=False`) +
    MES Bridge (:8081) + Log Shipper -> FastAPI/PostgreSQL (:8000)
"""

from __future__ import annotations

import os
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from bearing_workcell import fixture as part_a_fixture
from bearing_workcell import geometry as part_a_geom
from bearing_workcell import overhead as part_a_overhead
from bearing_workcell import settings as part_a_settings


def _build_full_world(out_dir: Path, pkg_logistics: str) -> Path:
    table = float(part_a_settings.OFFSETS["table_height_abs"])
    cx, cy, cz = (float(v) for v in part_a_settings.OFFSETS["camera_d435i"])
    yaw = float(part_a_settings.BENCH["camera_yaw_rad"])
    hfov = float(part_a_settings.BENCH["camera_hfov_rad"])
    tray_stl = Path(pkg_logistics) / "meshes" / "tray" / "suction_tray_v2_m.stl"
    deck_stl = Path(pkg_logistics) / "meshes" / "tray" / "waffle_pi_tray_deck_m3_v3_m.stl"
    if not tray_stl.is_file() or not deck_stl.is_file():
        raise FileNotFoundError(f"Missing tray/deck STLs in {tray_stl.parent}")

    root = ET.fromstring(
        f"""<sdf version="1.6"><world name="bearing_full_process">
          <physics name="ode" type="ode">
            <max_step_size>0.002</max_step_size>
            <real_time_update_rate>500</real_time_update_rate>
            <ode><solver><type>quick</type><iters>60</iters></solver></ode>
          </physics>
          <scene>
            <ambient>0.58 0.58 0.60 1</ambient>
            <background>0.11 0.14 0.19 1</background>
            <shadows>false</shadows>
          </scene>
          <light type="directional" name="key">
            <direction>0.35 0.20 -1.0</direction>
            <diffuse>0.78 0.78 0.76 1</diffuse>
            <specular>0.25 0.25 0.25 1</specular>
          </light>
          <gui>
            <camera name="overview">
              <pose>-1.15 1.38 1.02 0 0.56 -0.78</pose>
            </camera>
          </gui>
          <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
            <ros><namespace>/gazebo</namespace></ros>
            <update_rate>30</update_rate>
          </plugin>
          <include><uri>model://ground_plane</uri></include>
          <model name="workcell_table"><static>true</static><link name="worktable">
            <sensor name="d435i_color" type="camera">
              <pose>{cx} {cy} {table + cz} 0 1.57079632679 {yaw}</pose>
              <always_on>true</always_on>
              <update_rate>10</update_rate>
              <camera>
                <horizontal_fov>{hfov}</horizontal_fov>
                <image><width>640</width><height>360</height><format>R8G8B8</format></image>
                <clip><near>0.02</near><far>2.5</far></clip>
              </camera>
              <plugin name="d435i_rgb" filename="libgazebo_ros_camera.so">
                <ros>
                  <namespace>/d435i</namespace>
                  <remapping>d435i_color/image_raw:=color/image_raw</remapping>
                  <remapping>d435i_color/camera_info:=color/camera_info</remapping>
                </ros>
                <camera_name>color</camera_name>
                <frame_name>camera_d435i_optical_frame</frame_name>
              </plugin>
            </sensor>
          </link></model>
        </world></sdf>"""
    )

    world_el = root.find("world")
    link = root.find("world/model[@name='workcell_table']/link")

    # L-cutout worktable keeping x < -0.020, y > +0.240 completely open down to floor Z=0
    # Right main slab: x in [-0.020..+0.380], y in [-0.340..+0.420], z in [0..0.180]
    part_a_geom.shape(link, "table_main", (0.180, 0.040, table * 0.5), (0.400, 0.760, table), "0.24 0.28 0.33")
    # Dobot corner shelf: x in [-0.240..-0.020], y in [-0.080..+0.240], z in [0..0.180]
    part_a_geom.shape(link, "table_dobot_shelf", (-0.130, 0.080, table * 0.5), (0.220, 0.320, table), "0.22 0.26 0.31")
    # Slot base pads on table top (visual markers beneath dynamic suction_tray_v2 meshes)
    sa_x, sa_y, _ = part_a_settings.OFFSETS["slot_a_origin"]
    sb_x, sb_y, _ = part_a_settings.OFFSETS["slot_b_origin"]
    part_a_geom.shape(link, "slot_a_pad", (sa_x, sa_y, table + 0.0005), (0.129, 0.094, 0.001), "0.08 0.52 0.30", False)
    part_a_geom.shape(link, "slot_b_pad", (sb_x, sb_y, table + 0.0005), (0.129, 0.094, 0.001), "0.10 0.42 0.72", False)
    # NG zone red plate
    nx, ny, nz = part_a_settings.OFFSETS["ng_zone"]
    part_a_geom.shape(
        link,
        "ng_plate",
        (nx, ny, table + nz + part_a_geom.NG_PLATE_HEIGHT_M * 0.5),
        (*part_a_settings.BENCH["ng_plate_m"], part_a_geom.NG_PLATE_HEIGHT_M),
        "0.82 0.18 0.14",
    )
    # Floor docking bay & drop-off zone markings (dock deck center at x=-0.260, y=0.410)
    part_a_geom.shape(link, "dock_bay_mark", (-0.26, 0.41, 0.001), (0.34, 0.36, 0.002), "0.14 0.48 0.32", False)
    part_a_geom.shape(link, "dropoff_pad", (-0.98, 0.41, 0.002), (0.42, 0.42, 0.004), "0.86 0.60 0.14", False)

    # Reuse Part A's real conveyor & overhead D435i mast/housing + fixed ArUco ref marker
    part_a_geom.conveyor(root, link, gate_open=True)
    part_a_overhead.add_overhead(link)

    # Dynamic kinematic tray models (real team suction_tray_v2_m.stl)
    for model_name, (tx, ty), color in (
        ("tray_slot_a", (sa_x, sa_y), "0.12 0.72 0.44"),
        ("tray_slot_b", (sb_x, sb_y), "0.18 0.62 0.90"),
    ):
        m = ET.SubElement(world_el, "model", name=model_name)
        part_a_geom.tag(m, "static", "false")
        part_a_geom.tag(m, "allow_auto_disable", "false")
        part_a_geom.tag(m, "pose", part_a_geom.vec((tx, ty, table, 0, 0, 0)))
        ln = ET.SubElement(m, "link", name="tray")
        part_a_geom.tag(ln, "kinematic", "true")
        part_a_geom.tag(ln, "gravity", "false")
        part_a_geom.shape(ln, "body", (0, 0, 0), tray_stl.as_uri(), color, False)
        part_a_geom.shape(ln, "suction_ring", (0, 0, 0.0185), (0.012, 0.0012), "0.95 0.95 0.95", False)

    # Dynamic Waffle Pi tray deck v3 (mounted on 4x M3 standoffs at (±76, ±64) mm above base)
    deck_m = ET.SubElement(world_el, "model", name="waffle_tray_deck")
    part_a_geom.tag(deck_m, "static", "false")
    part_a_geom.tag(deck_m, "allow_auto_disable", "false")
    part_a_geom.tag(deck_m, "pose", part_a_geom.vec((-0.58, 0.41, 0.184, 0, 0, 0.02)))
    deck_ln = ET.SubElement(deck_m, "link", name="deck")
    part_a_geom.tag(deck_ln, "kinematic", "true")
    part_a_geom.tag(deck_ln, "gravity", "false")
    part_a_geom.shape(deck_ln, "plate", (0, 0, 0), deck_stl.as_uri(), "0.88 0.62 0.16", False)
    for sx in (-0.076, 0.076):
        for sy in (-0.064, 0.064):
            part_a_geom.shape(
                deck_ln,
                f"standoff_{sx}_{sy}",
                (sx, sy, -0.041),
                (0.0035, 0.082),
                "0.78 0.66 0.28",
                False,
            )

    # Pre-spawn 16 chamfered bearing models (parked underground until fed onto conveyor)
    for i in range(16):
        part = "607ZZ" if i in (2,) else ("606ZZ" if i in (10,) else "608ZZ")
        ring_el = ET.SubElement(world_el, "model", name=f"bearing_{i:02d}")
        part_a_geom.tag(ring_el, "static", "false")
        part_a_geom.tag(ring_el, "allow_auto_disable", "false")
        part_a_geom.tag(ring_el, "pose", part_a_geom.vec((0.0, 0.0, -1.0, 0, 0, 0)))
        rlink = ET.SubElement(ring_el, "link", name="body")
        part_a_geom.tag(rlink, "kinematic", "true")
        part_a_geom.tag(rlink, "gravity", "false")
        di, od, width, _ = part_a_settings.BENCH["bearings"][part]
        ri, ro = di * 0.5, od * 0.5
        rim = (ro - ri) * 0.24
        for pname, low, high, hh, color in (
            ("inner", ri, ri + rim, width, "0.78 0.81 0.84"),
            ("shield", ri + rim, ro - rim, width - 0.0007, "0.86 0.30 0.24" if part != "608ZZ" else "0.32 0.52 0.68"),
            ("outer", ro - rim, ro, width, "0.82 0.85 0.88"),
        ):
            mesh = part_a_geom.ring_mesh(out_dir / f"ring_{part}_{pname}.stl", low, high, hh, 0.00015)
            part_a_geom.shape(rlink, pname, (0, 0, 0), mesh, color, False)

    world_path = out_dir / "full_process_cell.world"
    world_path.write_text(ET.tostring(root, encoding="unicode"))
    return world_path


def _setup(context):
    pkg_logistics = get_package_share_directory("bearing_logistics")
    pkg_desc = get_package_share_directory("bearing_description")
    pkg_tb3_gz = get_package_share_directory("turtlebot3_gazebo")

    gui = LaunchConfiguration("gui").perform(context) == "true"
    auto_start = LaunchConfiguration("auto_start").perform(context) == "true"
    use_jetson = LaunchConfiguration("use_jetson_inspect").perform(context) == "true"
    mes_api_url = LaunchConfiguration("mes_api_url").perform(context)
    config_path = LaunchConfiguration("config_path").perform(context) or os.path.join(
        pkg_logistics, "config", "dev_full_demo.yaml"
    )

    tmp = tempfile.TemporaryDirectory(prefix="bearing-full-demo-")
    out_dir = Path(tmp.name)
    world_path = _build_full_world(out_dir, pkg_logistics)

    # Dobot Magician URDF (suction cup, include_bench=false since world owns L-cutout bench)
    xacro_file = os.path.join(pkg_logistics, "urdf", "dobot_magician_gazebo.urdf.xacro")
    dobot_ctrl_yaml = os.path.join(pkg_logistics, "config", "dobot_controllers.yaml")
    dobot_xml_raw = subprocess.check_output(
        [
            "xacro",
            xacro_file,
            f"controllers_yaml:={dobot_ctrl_yaml}",
            "include_tb3_pad:=false",
            "include_bench:=false",
        ],
        text=True,
    )
    dobot_xml = re.sub(r"\s+", " ", re.sub(r"<!--.*?-->", "", re.sub(r"<\?xml[^>]*\?>", "", dobot_xml_raw), flags=re.S)).strip()

    # SO-101 URDF/SDF (READ-ONLY reuse of Part A's real calibrated STL arm)
    so101_urdf_path = out_dir / "so101.urdf"
    so101_urdf_path.write_text(part_a_fixture.robot(gazebo=True))
    so101_sdf_path = out_dir / "so101.sdf"
    so101_sdf_path.write_text(part_a_fixture.gazebo_arm(so101_urdf_path))
    so101_tf_urdf = part_a_fixture.robot(publish_table_tf=True, belt_camera=False)

    waffle_sdf = os.path.join(pkg_tb3_gz, "models", "turtlebot3_waffle_pi", "model.sdf")
    # 50x50mm ArUco ID=10 plaque centered at Waffle Pi camera optical height (Z=0.093m)
    # Prevents top-edge FOV clipping at close docking distance (target_dx_m=0.10m)
    marker_sdf_path = out_dir / "aruco_dock_marker_50mm.sdf"
    marker_sdf_path.write_text(
        """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="aruco_dock_marker">
    <static>true</static>
    <link name="link">
      <collision name="wall_collision">
        <pose>0.01 0 0.090 0 0 0</pose>
        <geometry><box><size>0.02 0.20 0.18</size></box></geometry>
      </collision>
      <visual name="wall_visual">
        <pose>0.01 0 0.090 0 0 0</pose>
        <geometry><box><size>0.02 0.20 0.18</size></box></geometry>
        <material><ambient>0.96 0.96 0.96 1</ambient><diffuse>0.96 0.96 0.96 1</diffuse></material>
      </visual>
      <visual name="marker_visual">
        <pose>-0.001 0 0.093 0 0 0</pose>
        <geometry><box><size>0.002 0.05 0.05</size></box></geometry>
        <material>
          <script>
            <uri>model://aruco_dock_marker/materials/scripts</uri>
            <uri>model://aruco_dock_marker/materials/textures</uri>
            <name>ArucoMarker10</name>
          </script>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    )
    marker_sdf = str(marker_sdf_path)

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

    # Sequential spawns prevent gazebo_ros2_control plugin races:
    # 1) Waffle Pi -> 2) ArUco marker -> 3) Dobot Magician -> 4) SO-101 -> controllers -> logic nodes
    spawn_tb3 = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "waffle_pi",
            "-file", waffle_sdf,
            "-robot_namespace", "/",
            "-x", "-0.58",
            "-y", "0.41",
            "-z", "0.01",
            "-Y", "0.02",
            "-timeout", "25.0",
        ],
        output="screen",
    )
    spawn_marker = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "aruco_dock_marker",
            "-file", marker_sdf,
            "-x", "-0.020",
            "-y", "0.410",
            "-z", "0.0",
            "-timeout", "20.0",
        ],
        output="screen",
    )
    spawn_dobot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-entity", "dobot_magician", "-topic", "/dobot/robot_description", "-timeout", "25.0"],
        output="screen",
    )
    spawn_so101 = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-entity", "so101", "-file", str(so101_sdf_path), "-timeout", "25.0"],
        output="screen",
    )
    dobot_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "joint_trajectory_controller",
            "-c", "/dobot/controller_manager",
            "--controller-manager-timeout", "25",
        ],
        output="screen",
    )
    so101_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "joint_trajectory_controller",
            "-c", "/so101/controller_manager",
            "--controller-manager-timeout", "25",
        ],
        output="screen",
    )

    sim_cell = Node(
        package="bearing_logistics",
        executable="sim_full_cell_node.py",
        name="sim_full_cell",
        parameters=[
            {
                "use_sim_time": True,
                "modbus_host": "127.0.0.1",
                "modbus_port": 5020,
                "use_jetson_inspect": use_jetson,
            }
        ],
        output="screen",
    )
    teach_path = os.path.join(pkg_logistics, "config", "dev_dobot_teach_full.yaml")
    handover_node = Node(
        package="bearing_logistics",
        executable="dobot_handover_node.py",
        name="dobot_handover",
        parameters=[
            {
                "config_path": config_path,
                "teach_config_path": teach_path,
                "mode": "sim",
                "sim_backend": "gazebo",
                "end_effector": "suction",
                "use_sim_time": True,
            }
        ],
        output="screen",
    )
    twist_mux = Node(
        package="bearing_logistics",
        executable="twist_mux_node.py",
        name="tb3_twist_mux",
        parameters=[{"config_path": config_path, "use_sim_time": True}],
        output="screen",
    )
    aruco_det = Node(
        package="bearing_logistics",
        executable="aruco_dock_detector_node.py",
        name="tb3_aruco_dock_detector",
        parameters=[
            {
                "use_sim_time": True,
                "image_topic": "/camera/image_raw",
                "camera_info_topic": "/camera/camera_info",
                "marker_id": 10,
                "marker_size_m": 0.05,
                "target_dx_m": 0.10,
            }
        ],
        output="screen",
    )
    dock_node = Node(
        package="bearing_logistics",
        executable="precision_dock_node.py",
        name="tb3_precision_dock",
        parameters=[
            {
                "config_path": config_path,
                "use_sim_time": True,
                "mode": "sim",
                "target_dx_m": 0.10,
            }
        ],
        output="screen",
    )
    orchestrator = Node(
        package="bearing_logistics",
        executable="orchestrator_node.py",
        name="bearing_orchestrator",
        parameters=[
            {
                "config_path": config_path,
                "mode": "sim",
                "auto_start": auto_start,
                "sim_workcell_mock": False,
                "sim_nav_bypass": True,
                "use_sim_time": True,
            }
        ],
        output="screen",
    )
    mes_bridge = Node(
        package="bearing_logistics",
        executable="mes_bridge_node.py",
        name="mes_bridge",
        parameters=[
            {
                "config_path": config_path,
                "bind_host": "127.0.0.1",
                "bind_port": 8081,
                "mes_api_url": mes_api_url,
            }
        ],
        output="screen",
    )
    log_shipper = Node(
        package="bearing_logistics",
        executable="log_shipper_node.py",
        name="log_shipper",
        arguments=["--config", config_path, "--mes-url", mes_api_url, "--poll-interval-s", "0.8"],
        output="screen",
    )

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _c: tmp.cleanup())])),
        SetEnvironmentVariable("TURTLEBOT3_MODEL", "waffle_pi"),
        SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", model_path),
        ExecuteProcess(
            cmd=["gzserver", "-s", "libgazebo_ros_init.so", "-s", "libgazebo_ros_factory.so", str(world_path)],
            output="screen",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_tb3_gz, "launch", "robot_state_publisher.launch.py")),
            launch_arguments={"use_sim_time": "true"}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace="dobot",
            parameters=[{"use_sim_time": True, "robot_description": dobot_xml}],
            output="screen",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace="so101",
            parameters=[{"use_sim_time": True, "robot_description": ParameterValue(so101_tf_urdf, value_type=str)}],
            output="screen",
        ),
        spawn_tb3,
        spawn_marker,
        RegisterEventHandler(OnProcessExit(target_action=spawn_tb3, on_exit=[spawn_dobot])),
        RegisterEventHandler(OnProcessExit(target_action=spawn_dobot, on_exit=[dobot_spawner])),
        RegisterEventHandler(OnProcessExit(target_action=dobot_spawner, on_exit=[spawn_so101])),
        RegisterEventHandler(OnProcessExit(target_action=spawn_so101, on_exit=[so101_spawner])),
        RegisterEventHandler(
            OnProcessExit(
                target_action=so101_spawner,
                on_exit=[
                    sim_cell,
                    handover_node,
                    twist_mux,
                    aruco_det,
                    dock_node,
                    TimerAction(period=2.0, actions=[orchestrator]),
                    mes_bridge,
                    log_shipper,
                ],
            )
        ),
    ]
    if gui:
        actions.append(ExecuteProcess(cmd=["gzclient"], output="screen"))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("auto_start", default_value="true"),
            DeclareLaunchArgument("use_jetson_inspect", default_value="false"),
            DeclareLaunchArgument("mes_api_url", default_value="http://127.0.0.1:8000"),
            DeclareLaunchArgument("config_path", default_value=""),
            OpaqueFunction(function=_setup),
        ]
    )
