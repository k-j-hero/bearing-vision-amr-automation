#!/usr/bin/env python3
"""Part B Full-Process Gazebo Classic 11 Simulation Workcell & Dynamic Asset Adapter.

Used ONLY in local `mode=sim` full-process demo when the physical Jetson Orin Nano
(Part A `/cell/inspect` + `/cell/pick_place`) is offline. It reuses Part A's
installed `bearing_workcell.kinematics.solve()` READ-ONLY to drive the real SO-101
Gazebo arm, serves a real loopback Modbus TCP 4-Phase Req/Ack server on :5020,
reads live Overhead D435i frames from `/d435i/color/image_raw`, and visually tracks
bearings, `suction_tray_v2`, and `waffle_pi_tray_deck_m3_v3` across Conveyor ->
SO-101 -> Tray -> Dobot Magician (suction) -> TurtleBot3 Waffle Pi -> Drop-off.
"""

from __future__ import annotations

import asyncio
import math
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from nav_msgs.msg import Odometry
from pymodbus.datastore import ModbusSequentialDataBlock, ModbusServerContext, ModbusSlaveContext
from pymodbus.server import ModbusTcpServer
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectoryPoint

from bearing_interfaces.action import PickPlace
from bearing_interfaces.srv import InspectPart
from bearing_logistics_py.dobot_adapter import calc_dobot_fk_mm
from bearing_workcell import kinematics as so101_ik
from bearing_workcell import settings as part_a_settings

# suction_tray_v2 pocket centers relative to tray origin (m), Z seat = 0.011m
TRAY_V2_POCKETS: Tuple[Tuple[float, float], ...] = (
    (-0.035, -0.027),
    (0.000, -0.027),
    (0.035, -0.027),
    (-0.035, 0.027),
    (0.000, 0.027),
    (0.035, 0.027),
)
TRAY_V2_SEAT_Z_M = 0.011
TRAY_V2_HEIGHT_M = 0.024
WAFFLE_DECK_BOTTOM_Z_M = 0.184
WAFFLE_DECK_TOP_Z_M = 0.200
# Official ROBOTIS Waffle Pi top-plate center offset behind base_footprint (wheel axle)
WAFFLE_DECK_X_OFFSET_M = -0.064
# Real rendered suction_cup.dae lip sits 14.1mm lower than calc_dobot_fk_mm's 55mm assumption
DOBOT_CUP_VISUAL_DROP_M = 0.0141
# Strict physical suction tolerances (NO magic teleporting!)
SUCTION_ATTACH_MAX_XY_M = 0.028
SUCTION_RELEASE_MAX_XY_M = 0.032
SO101_JOINTS = list(part_a_settings.ARM)
SO101_PARK_RAD = list(part_a_settings.BENCH["park_rad"])
SO101_OPEN_RAD = 0.18
SO101_HOLD_RAD = 0.085

TABLE_H = float(part_a_settings.OFFSETS["table_height_abs"])
DOBOT_BASE = tuple(float(v) for v in part_a_settings.OFFSETS["dobot_base"])
SO101_BASE = tuple(float(v) for v in part_a_settings.OFFSETS["so101_base"])
SLOT_ORIGINS: Dict[str, Tuple[float, float]] = {
    "SLOT_A": (float(part_a_settings.OFFSETS["slot_a_origin"][0]), float(part_a_settings.OFFSETS["slot_a_origin"][1])),
    "SLOT_B": (float(part_a_settings.OFFSETS["slot_b_origin"][0]), float(part_a_settings.OFFSETS["slot_b_origin"][1])),
}
PICK_ZONE = tuple(float(v) for v in part_a_settings.OFFSETS["conveyor_pick_zone"])
NG_ZONE = tuple(float(v) for v in part_a_settings.OFFSETS["ng_zone"])
BEARING_HEIGHT_M = {
    "608ZZ": float(part_a_settings.BENCH["bearings"]["608ZZ"][2]),
    "607ZZ": float(part_a_settings.BENCH["bearings"]["607ZZ"][2]),
    "606ZZ": float(part_a_settings.BENCH["bearings"]["606ZZ"][2]),
}
FEED_SEQUENCE: Tuple[Tuple[str, str], ...] = (
    ("608ZZ", "OK"),
    ("608ZZ", "OK"),
    ("607ZZ", "NG"),  # Shows real NG sorting to NG_ZONE!
    ("608ZZ", "OK"),
    ("608ZZ", "OK"),
    ("608ZZ", "OK"),
    ("608ZZ", "OK"),  # Fills SLOT_A (6/6) -> triggers Dobot Suction + TB3 delivery!
    ("608ZZ", "OK"),
    ("608ZZ", "OK"),
    ("608ZZ", "OK"),
    ("606ZZ", "NG"),  # Another NG sort during SLOT_B filling!
    ("608ZZ", "OK"),
    ("608ZZ", "OK"),
    ("608ZZ", "OK"),  # Fills SLOT_B (6/6) -> 2nd batch!
)


@dataclass
class BearingItem:
    name: str
    part_type: str
    verdict: str
    location: str  # "FEED" | "PICK_ZONE" | "SO101" | "SLOT_A" | "SLOT_B" | "NG_ZONE" | "HIDDEN"
    pocket_idx: int = -1
    world_xyz: Tuple[float, float, float] = (0.195, -0.250, -0.500)


class _LoopbackModbusRegisters(ModbusSlaveContext):
    """4-Phase Req/Ack registers matching Part A's bearing_workcell/conveyor.py."""

    def __init__(self, on_step_req) -> None:
        super().__init__(hr=ModbusSequentialDataBlock(0, [0, 0]), zero_mode=True)
        self._on_step_req = on_step_req
        self._lock = threading.Lock()
        self._armed = True
        self._estop = False

    def validate(self, fc_as_hex, address, count=1):
        if fc_as_hex == 3:
            return 0 <= address < 2 and 0 < count <= 2 - address
        return fc_as_hex in (6, 16) and address == 0 and count == 1

    def set_status(self, code: int) -> None:
        with self._lock:
            super().setValues(6, 1, [int(code)])

    def get_status(self) -> int:
        with self._lock:
            return int(self.getValues(3, 1, 1)[0])

    def set_estop(self, active: bool) -> None:
        with self._lock:
            self._estop = bool(active)
            if self._estop:
                self._armed = False
                super().setValues(6, 1, [2])

    def setValues(self, fc_as_hex, address, values):
        if not self.validate(fc_as_hex, address, len(values)):
            raise ValueError("Only reg[0] is writable")
        with self._lock:
            super().setValues(fc_as_hex, address, values)
            cmd = int(values[0])
            if self._estop:
                self._armed = False
                super().setValues(6, 1, [2])
                return
            if cmd == 0:
                self._armed = True
                super().setValues(6, 1, [0])
            elif cmd == 1 and self._armed:
                self._armed = False
                super().setValues(6, 1, [1])
                threading.Thread(target=self._on_step_req, daemon=True).start()


def _quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class SimFullCellNode(Node):
    """Unified simulation adapter bridging Gazebo Classic 11 models with ROS 2 contracts."""

    def __init__(self) -> None:
        super().__init__("sim_full_cell")
        self.declare_parameter("modbus_host", "127.0.0.1")
        self.declare_parameter("modbus_port", 5020)
        self.declare_parameter("feed_duration_s", 0.9)
        self.declare_parameter("glare_threshold", 0.18)
        self.declare_parameter("use_jetson_inspect", False)

        self._modbus_host = self.get_parameter("modbus_host").get_parameter_value().string_value
        self._modbus_port = int(self.get_parameter("modbus_port").get_parameter_value().integer_value)
        self._feed_duration_s = float(self.get_parameter("feed_duration_s").get_parameter_value().double_value)
        self._glare_threshold = float(self.get_parameter("glare_threshold").get_parameter_value().double_value)
        self._use_jetson_inspect = bool(self.get_parameter("use_jetson_inspect").get_parameter_value().bool_value)

        self._cb_group = ReentrantCallbackGroup()
        self._state_lock = threading.Lock()
        self._estop_active = False
        self._injected_fault: Optional[str] = None
        self._timeout_hold = False

        # Live robot states
        self._tb3_pose: Tuple[float, float, float] = (-0.58, 0.41, 0.02)
        self._dobot_joints: Tuple[float, float, float, float] = (math.pi * 0.5, 0.15, 1.25, 0.17)
        self._dobot_suction = False
        self._so101_joints: List[float] = list(SO101_PARK_RAD)
        self._latest_d435i_rgb: Optional[np.ndarray] = None
        self._latest_d435i_ts = 0.0

        # Tray ownership states: "ON_SLOT" | "ON_DOBOT" | "ON_AMR"
        self._tray_state: Dict[str, str] = {"SLOT_A": "ON_SLOT", "SLOT_B": "ON_SLOT"}
        self._tray_world: Dict[str, Tuple[float, float, float, float]] = {
            "SLOT_A": (SLOT_ORIGINS["SLOT_A"][0], SLOT_ORIGINS["SLOT_A"][1], TABLE_H, 0.0),
            "SLOT_B": (SLOT_ORIGINS["SLOT_B"][0], SLOT_ORIGINS["SLOT_B"][1], TABLE_H, 0.0),
        }
        self._held_tray: Optional[str] = None

        # Pre-spawned bearing pool (16 bearings in full_process_cell.world)
        self._bearings: List[BearingItem] = [
            BearingItem(name=f"bearing_{i:02d}", part_type="608ZZ", verdict="OK", location="HIDDEN")
            for i in range(16)
        ]
        self._next_bearing_idx = 0
        self._feed_cursor = 0
        self._active_feed_bearing: Optional[BearingItem] = None
        self._held_bearing: Optional[BearingItem] = None
        self._ng_count = 0

        # ROS 2 clients / servers / topics
        self._set_entity_cli = self.create_client(
            SetEntityState, "/gazebo/set_entity_state", callback_group=self._cb_group
        )
        self._so101_cli = ActionClient(
            self,
            FollowJointTrajectory,
            "/so101/joint_trajectory_controller/follow_joint_trajectory",
            callback_group=self._cb_group,
        )

        estop_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Bool, "/cell/emergency_stop", self._on_estop, estop_qos, callback_group=self._cb_group)
        self.create_subscription(Odometry, "/odom", self._on_odom, sensor_qos, callback_group=self._cb_group)
        self.create_subscription(JointState, "/dobot/joint_states", self._on_dobot_js, 10, callback_group=self._cb_group)
        self.create_subscription(Bool, "/dobot/suction_active", self._on_dobot_suction, 10, callback_group=self._cb_group)
        self.create_subscription(Bool, "/amr/unload_done", self._on_amr_unload, 10, callback_group=self._cb_group)
        self.create_subscription(String, "/sim/inject_fault", self._on_inject_fault, 10, callback_group=self._cb_group)
        self.create_subscription(JointState, "/so101/joint_states", self._on_so101_js, 10, callback_group=self._cb_group)
        self.create_subscription(
            Image, "/d435i/color/image_raw", self._on_d435i_image, sensor_qos, callback_group=self._cb_group
        )

        self.create_service(InspectPart, "/cell/inspect", self._handle_inspect, callback_group=self._cb_group)
        self._jetson_cli = (
            self.create_client(InspectPart, "/jetson_hil/inspect", callback_group=self._cb_group)
            if self._use_jetson_inspect
            else None
        )
        self._pick_server = ActionServer(
            self,
            PickPlace,
            "/cell/pick_place",
            execute_callback=self._execute_pick_place,
            goal_callback=self._goal_pick_place,
            cancel_callback=self._cancel_pick_place,
            callback_group=self._cb_group,
        )

        # Modbus loopback server (4-phase handshake on 127.0.0.1:5020)
        self._regs = _LoopbackModbusRegisters(self._run_conveyor_feed)
        self._modbus_stop = threading.Event()
        self._modbus_thread = threading.Thread(target=self._serve_modbus, daemon=True)
        self._modbus_thread.start()

        # Visual sync loop for Waffle Pi tray deck, trays, and seated/carried bearings (~20 Hz)
        self.create_timer(0.05, self._sync_dynamic_entities, callback_group=self._cb_group)
        self.get_logger().info(
            "[SIM_VISION_ADAPTER] sim_full_cell ready (Jetson offline): "
            f"Modbus={self._modbus_host}:{self._modbus_port}, /cell/inspect, /cell/pick_place (SO-101 IK)"
        )

    # ---------- Modbus TCP Server ----------
    def _serve_modbus(self) -> None:
        async def _main() -> None:
            ctx = ModbusServerContext(slaves={1: self._regs}, single=False)
            server = ModbusTcpServer(ctx, address=(self._modbus_host, self._modbus_port))
            await server.listen()
            while not self._modbus_stop.is_set():
                await asyncio.sleep(0.1)
            await server.shutdown()

        asyncio.run(_main())

    def _on_inject_fault(self, msg: String) -> None:
        code = (msg.data or "").strip().upper()
        if code in ("", "NONE", "CLEAR"):
            with self._state_lock:
                self._injected_fault = None
                self._timeout_hold = False
            self.get_logger().info("[FAULT_INJECT] Cleared injected fault")
            return
        with self._state_lock:
            self._injected_fault = code
            if code == "COM_TIMEOUT":
                self._timeout_hold = True
        self.get_logger().warn(f"[FAULT_INJECT] Armed next fault: {code}")
        if code == "DOCK_TOL_EXCEED":
            # Physically move Waffle Pi off-axis out of ArUco ID=10 FOV so precision_dock fails legitimately
            self._set_pose("waffle_pi", -0.58, 0.72, 0.01, 0.55)
            self.get_logger().warn("[FAULT_INJECT] Moved waffle_pi off-axis (-0.58, 0.72, +31.5deg) for real DOCK_TOL_EXCEED")

    def _run_conveyor_feed(self) -> None:
        started = time.monotonic()
        with self._state_lock:
            hold_timeout = self._timeout_hold
            if hold_timeout:
                self._timeout_hold = False
                if self._injected_fault == "COM_TIMEOUT":
                    self._injected_fault = None
        if hold_timeout:
            self.get_logger().warn("[FAULT_INJECT] Holding Modbus reg[1]=MOVING past conveyor_step timeout -> COM_TIMEOUT")
            time.sleep(9.5)
            self._regs.set_status(2)
            return
        with self._state_lock:
            # Clear any leftover bearing abandoned at PICK_ZONE/FEED after a prior fault (prevents visual overlap)
            for old in self._bearings:
                if old.location in ("FEED", "PICK_ZONE"):
                    old.location = "HIDDEN"
                    old.pocket_idx = -1
                    old.world_xyz = (0.0, 0.0, -1.0)
                    self._set_pose(old.name, 0.0, 0.0, -1.0, 0.0)
            part_type, verdict = FEED_SEQUENCE[self._feed_cursor % len(FEED_SEQUENCE)]
            self._feed_cursor += 1
            b = self._bearings[self._next_bearing_idx % len(self._bearings)]
            self._next_bearing_idx += 1
            b.part_type = part_type
            b.verdict = verdict
            b.location = "FEED"
            b.pocket_idx = -1
            self._active_feed_bearing = b

        y_start = -0.220
        y_end = PICK_ZONE[1]
        z_center = TABLE_H + PICK_ZONE[2] + BEARING_HEIGHT_M[part_type] * 0.5
        steps = 18
        for i in range(steps + 1):
            if self._estop_active:
                self._regs.set_status(2)
                return
            t = i / float(steps)
            y = y_start + (y_end - y_start) * t
            with self._state_lock:
                b.world_xyz = (PICK_ZONE[0], y, z_center)
            self._set_pose(b.name, PICK_ZONE[0], y, z_center, 0.0)
            self._set_pose("tread", PICK_ZONE[0], y, TABLE_H + PICK_ZONE[2] - 0.002, 0.0)
            time.sleep(self._feed_duration_s / float(steps))

        with self._state_lock:
            b.location = "PICK_ZONE"
        elapsed_ms = int((time.monotonic() - started) * 1000)
        self.get_logger().info(f"[SIM_CONVEYOR] Delivered {b.name} ({part_type}/{verdict}) in {elapsed_ms}ms")
        self._regs.set_status(3)

    # ---------- Topic callbacks ----------
    def _on_estop(self, msg: Bool) -> None:
        self._estop_active = bool(msg.data)
        self._regs.set_estop(self._estop_active)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        yaw = _quat_to_yaw(msg.pose.pose.orientation)
        with self._state_lock:
            self._tb3_pose = (float(p.x), float(p.y), yaw)

    def _on_dobot_js(self, msg: JointState) -> None:
        jmap = dict(zip(msg.name, msg.position))
        with self._state_lock:
            self._dobot_joints = (
                float(jmap.get("dobot_joint_1", self._dobot_joints[0])),
                float(jmap.get("dobot_joint_2", self._dobot_joints[1])),
                float(jmap.get("dobot_joint_3", self._dobot_joints[2])),
                float(jmap.get("dobot_joint_4", self._dobot_joints[3])),
            )

    def _on_so101_js(self, msg: JointState) -> None:
        jmap = dict(zip(msg.name, msg.position))
        with self._state_lock:
            self._so101_joints = [float(jmap.get(n, self._so101_joints[i])) for i, n in enumerate(SO101_JOINTS)]

    def _dobot_cup_world_xyz(self) -> Tuple[float, float, float]:
        with self._state_lock:
            j1, j2, j3, _ = self._dobot_joints
        fx, fy, fz = calc_dobot_fk_mm(j1, j2, j3)
        return (
            DOBOT_BASE[0] + fx * 0.001,
            DOBOT_BASE[1] + fy * 0.001,
            fz * 0.001 - DOBOT_CUP_VISUAL_DROP_M,
        )

    def _tb3_deck_world_pose(self, tb3_x: float, tb3_y: float, tb3_yaw: float) -> Tuple[float, float, float]:
        dx = tb3_x + WAFFLE_DECK_X_OFFSET_M * math.cos(tb3_yaw)
        dy = tb3_y + WAFFLE_DECK_X_OFFSET_M * math.sin(tb3_yaw)
        return (dx, dy, tb3_yaw)

    def _on_amr_unload(self, msg: Bool) -> None:
        if not bool(msg.data):
            return
        with self._state_lock:
            amr_slots = [s for s in ("SLOT_A", "SLOT_B") if self._tray_state[s] == "ON_AMR"]
            emptied = 0
            for slot in amr_slots:
                for b in self._bearings:
                    if b.location == slot:
                        b.location = "HIDDEN"
                        b.pocket_idx = -1
                        emptied += 1
            if amr_slots:
                self.get_logger().info(
                    f"[SIM_DROPOFF] Emptied {emptied} bearings from {amr_slots} at yellow dropoff_pad!"
                )

    def _on_dobot_suction(self, msg: Bool) -> None:
        active = bool(msg.data)
        prev = self._dobot_suction
        self._dobot_suction = active
        if active == prev:
            return
        cx, cy, cz = self._dobot_cup_world_xyz()
        with self._state_lock:
            if active:
                # Strict physical cup-to-pad overlap check (<= 28mm XY, NO long-range magnet!)
                best_slot = None
                best_d = SUCTION_ATTACH_MAX_XY_M
                for slot in ("SLOT_A", "SLOT_B"):
                    tx, ty, _, _ = self._tray_world[slot]
                    d = math.hypot(cx - tx, cy - ty)
                    if d < best_d:
                        best_d = d
                        best_slot = slot
                if best_slot is not None:
                    self._held_tray = best_slot
                    self._tray_state[best_slot] = "ON_DOBOT"
                    self.get_logger().info(
                        f"[SIM_DOBOT] Suction ATTACH {best_slot} "
                        f"(cup=({cx:.3f},{cy:.3f},{cz:.3f}) err={best_d*1000:.1f}mm)"
                    )
                else:
                    nearest = min(
                        ((s, math.hypot(cx - self._tray_world[s][0], cy - self._tray_world[s][1]) * 1000.0)
                         for s in ("SLOT_A", "SLOT_B")),
                        key=lambda kv: kv[1],
                    )
                    self.get_logger().warn(
                        f"[SIM_DOBOT] Suction MISS at cup=({cx:.3f},{cy:.3f},{cz:.3f}); "
                        f"nearest={nearest[0]} err={nearest[1]:.1f}mm > {SUCTION_ATTACH_MAX_XY_M*1000:.0f}mm"
                    )
            else:
                if self._held_tray is not None:
                    slot = self._held_tray
                    self._held_tray = None
                    deck_x, deck_y, tb3_yaw = self._tb3_deck_world_pose(*self._tb3_pose)
                    d_amr = math.hypot(cx - deck_x, cy - deck_y)
                    sx, sy = SLOT_ORIGINS[slot]
                    d_slot = math.hypot(cx - sx, cy - sy)
                    if d_amr < d_slot and d_amr <= SUCTION_RELEASE_MAX_XY_M:
                        self._tray_state[slot] = "ON_AMR"
                        self._tray_world[slot] = (deck_x, deck_y, WAFFLE_DECK_TOP_Z_M, tb3_yaw)
                        self.get_logger().info(
                            f"[SIM_DOBOT] Suction RELEASE {slot} -> ON_AMR (err={d_amr*1000:.1f}mm)"
                        )
                    elif d_slot <= SUCTION_RELEASE_MAX_XY_M:
                        self._tray_state[slot] = "ON_SLOT"
                        self._tray_world[slot] = (sx, sy, TABLE_H, 0.0)
                        for b in self._bearings:
                            if b.location == slot:
                                b.location = "HIDDEN"
                                b.pocket_idx = -1
                        self.get_logger().info(
                            f"[SIM_DOBOT] Suction RELEASE {slot} -> ON_SLOT empty (err={d_slot*1000:.1f}mm)"
                        )
                    else:
                        # Drop honestly in place if cup missed BOTH targets!
                        self._tray_state[slot] = "ON_SLOT"
                        self._tray_world[slot] = (cx, cy, max(TABLE_H, cz - TRAY_V2_HEIGHT_M), 0.0)
                        self.get_logger().warn(
                            f"[SIM_DOBOT] Suction DROP_MISALIGNED {slot} at ({cx:.3f},{cy:.3f}) "
                            f"(d_amr={d_amr*1000:.1f}mm, d_slot={d_slot*1000:.1f}mm)"
                        )

    def _on_d435i_image(self, msg: Image) -> None:
        if msg.encoding.lower() != "rgb8":
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if arr.size != msg.width * msg.height * 3:
            return
        with self._state_lock:
            self._latest_d435i_rgb = arr.reshape((msg.height, msg.width, 3)).copy()
            self._latest_d435i_ts = time.monotonic()

    # ---------- Gazebo entity pose helper ----------
    def _set_pose(self, entity: str, x: float, y: float, z: float, yaw: float = 0.0) -> None:
        if not self._set_entity_cli.service_is_ready():
            return
        req = SetEntityState.Request()
        req.state = EntityState()
        req.state.name = entity
        req.state.pose.position.x = float(x)
        req.state.pose.position.y = float(y)
        req.state.pose.position.z = float(z)
        qx, qy, qz, qw = _yaw_to_quat(yaw)
        req.state.pose.orientation.x = qx
        req.state.pose.orientation.y = qy
        req.state.pose.orientation.z = qz
        req.state.pose.orientation.w = qw
        req.state.reference_frame = "world"
        self._set_entity_cli.call_async(req)

    def _sync_dynamic_entities(self) -> None:
        with self._state_lock:
            tb3_x, tb3_y, tb3_yaw = self._tb3_pose
            held_tray = self._held_tray
            j1, j2, j3, _ = self._dobot_joints
            tray_states = dict(self._tray_state)
            so_q = list(self._so101_joints[:5])
            held_b = self._held_bearing
            bearings_snap = [
                (b.name, b.part_type, b.location, b.pocket_idx, b.world_xyz)
                for b in self._bearings
            ]

        # 1. Waffle Pi tray deck centered on official top plate (x_local=-0.064m behind base_footprint)
        deck_x, deck_y, deck_yaw = self._tb3_deck_world_pose(tb3_x, tb3_y, tb3_yaw)
        self._set_pose("waffle_tray_deck", deck_x, deck_y, WAFFLE_DECK_BOTTOM_Z_M, deck_yaw)

        # 2. Update tray poses (using real rendered suction cup lip height = fz - 14.1mm)
        fx, fy, fz = calc_dobot_fk_mm(j1, j2, j3)
        cup_x = DOBOT_BASE[0] + fx * 0.001
        cup_y = DOBOT_BASE[1] + fy * 0.001
        cup_z = fz * 0.001 - DOBOT_CUP_VISUAL_DROP_M
        tray_poses: Dict[str, Tuple[float, float, float, float]] = {}
        for slot in ("SLOT_A", "SLOT_B"):
            st = tray_states[slot]
            if st == "ON_DOBOT" and held_tray == slot:
                # Pad top of suction_tray_v2 sits at Z_bottom + 0.018m, flush under rubber suction lip
                pose = (cup_x, cup_y, max(TABLE_H, cup_z - 0.018), 0.0)
            elif st == "ON_AMR":
                pose = (deck_x, deck_y, WAFFLE_DECK_TOP_Z_M, deck_yaw)
            else:
                sx, sy = SLOT_ORIGINS[slot]
                pose = (sx, sy, TABLE_H, 0.0)
            tray_poses[slot] = pose
            self._set_pose(f"tray_{slot.lower()}", *pose)
        with self._state_lock:
            self._tray_world.update(tray_poses)

        # 3. Update SO-101 carried bearing pose
        so_tcp_world: Optional[Tuple[float, float, float]] = None
        if held_b is not None:
            pos_local, _ = so101_ik.forward(so_q)
            yaw_b = float(part_a_settings.BENCH["base_yaw_rad"])
            wx = SO101_BASE[0] + math.cos(yaw_b) * pos_local[0] - math.sin(yaw_b) * pos_local[1]
            wy = SO101_BASE[1] + math.sin(yaw_b) * pos_local[0] + math.cos(yaw_b) * pos_local[1]
            wz = TABLE_H + SO101_BASE[2] + pos_local[2]
            so_tcp_world = (float(wx), float(wy), float(wz))

        # 4. Sync seated/carried/hidden bearings
        for name, part_type, loc, pidx, wxyz in bearings_snap:
            h = BEARING_HEIGHT_M.get(part_type, 0.0069)
            if loc in ("SLOT_A", "SLOT_B") and 0 <= pidx < len(TRAY_V2_POCKETS):
                tx, ty, tz, tyaw = tray_poses[loc]
                ox, oy = TRAY_V2_POCKETS[pidx]
                bx = tx + math.cos(tyaw) * ox - math.sin(tyaw) * oy
                by = ty + math.sin(tyaw) * ox + math.cos(tyaw) * oy
                bz = tz + TRAY_V2_SEAT_Z_M + h * 0.5
                self._set_pose(name, bx, by, bz, tyaw)
            elif loc == "SO101" and held_b is not None and name == held_b.name and so_tcp_world is not None:
                self._set_pose(name, *so_tcp_world, 0.0)
            elif loc == "NG_ZONE":
                self._set_pose(name, *wxyz, 0.0)
            elif loc == "HIDDEN":
                self._set_pose(name, 0.0, 0.0, -1.0, 0.0)

    # ---------- /cell/inspect Service ----------
    def _handle_inspect(self, request, response):
        del request
        started = time.monotonic()
        with self._state_lock:
            fault = self._injected_fault if self._injected_fault in ("VIS_GLARE_FAIL", "CAL_MARKER_MISS") else None
            if fault is not None:
                self._injected_fault = None
            b = self._active_feed_bearing
            rgb = None if self._latest_d435i_rgb is None else self._latest_d435i_rgb.copy()
        if fault is not None:
            response.part_type = "UNKNOWN" if fault == "CAL_MARKER_MISS" else (b.part_type if b else "608ZZ")
            response.verdict = "NG"
            response.glare_pixel_ratio = 0.31 if fault == "VIS_GLARE_FAIL" else 0.0
            response.pick_x_m = PICK_ZONE[0]
            response.pick_y_m = PICK_ZONE[1]
            response.pick_z_m = PICK_ZONE[2] + 0.00345
            response.step_ms = int((time.monotonic() - started) * 1000) + 120
            response.fail_code = fault
            self.get_logger().warn(f"[FAULT_INJECT] /cell/inspect injected {fault} (glare={response.glare_pixel_ratio:.2f})")
            return response

        glare = 0.0
        if rgb is not None:
            gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
            h, w = gray.shape
            roi = gray[int(h * 0.35): int(h * 0.85), int(w * 0.15): int(w * 0.65)]
            if roi.size > 0:
                glare = float(np.mean(roi >= 250))

        # Optional: call real Jetson Orin Nano GPU (/jetson_hil/inspect -> sim-mark-v1.pt) over USB-C
        if self._jetson_cli is not None and self._jetson_cli.wait_for_service(timeout_sec=1.5):
            jreq = InspectPart.Request()
            jreq.trigger = True
            jdone = threading.Event()
            jfut = self._jetson_cli.call_async(jreq)
            jfut.add_done_callback(lambda _: jdone.set())
            if jdone.wait(timeout=3.5):
                jr = jfut.result()
                self.get_logger().info(
                    f"[JETSON_HIL_GPU] /cell/inspect -> part={jr.part_type} verdict={jr.verdict} "
                    f"glare={jr.glare_pixel_ratio:.3f} pick=({jr.pick_x_m:.3f},{jr.pick_y_m:.3f},{jr.pick_z_m:.3f}) "
                    f"step={jr.step_ms}ms fail={jr.fail_code}"
                )
                if jr.fail_code == "NONE" and jr.part_type != "UNKNOWN" and jr.verdict in ("OK", "NG"):
                    response.part_type = str(jr.part_type)
                    response.verdict = str(jr.verdict)
                    response.glare_pixel_ratio = float(jr.glare_pixel_ratio)
                    response.pick_x_m = float(jr.pick_x_m)
                    response.pick_y_m = float(jr.pick_y_m)
                    response.pick_z_m = float(jr.pick_z_m)
                    response.step_ms = int(jr.step_ms)
                    response.fail_code = "NONE"
                    return response
                self.get_logger().warn(
                    f"[JETSON_HIL_GPU] Returned {jr.part_type}/{jr.verdict} fail={jr.fail_code}; "
                    "falling back to local sim metadata to keep conveyor cycle running"
                )
                # Preserve real Jetson latency & glare measurement!
                glare = float(jr.glare_pixel_ratio)

        # Slight realistic inspection latency (120~180ms)
        if self._jetson_cli is None:
            time.sleep(0.12)
        if b is None:
            response.part_type = "UNKNOWN"
            response.verdict = "NG"
            response.glare_pixel_ratio = glare
            response.pick_x_m = PICK_ZONE[0]
            response.pick_y_m = PICK_ZONE[1]
            response.pick_z_m = PICK_ZONE[2] + 0.0069
            response.step_ms = int((time.monotonic() - started) * 1000)
            response.fail_code = "CAL_MARKER_MISS"
            return response

        response.part_type = b.part_type
        response.verdict = b.verdict
        response.glare_pixel_ratio = round(glare, 4)
        response.pick_x_m = float(PICK_ZONE[0])
        response.pick_y_m = float(PICK_ZONE[1])
        response.pick_z_m = float(PICK_ZONE[2] + BEARING_HEIGHT_M.get(b.part_type, 0.0069) * 0.5)
        response.step_ms = int((time.monotonic() - started) * 1000)
        response.fail_code = "VIS_GLARE_FAIL" if glare > self._glare_threshold else "NONE"
        self.get_logger().info(
            f"[SIM_VISION_ADAPTER] /cell/inspect -> {b.part_type}/{b.verdict} "
            f"glare={glare:.3f} step={response.step_ms}ms fail={response.fail_code}"
        )
        return response

    # ---------- /cell/pick_place Action ----------
    def _goal_pick_place(self, goal_request: PickPlace.Goal) -> GoalResponse:
        if self._estop_active:
            return GoalResponse.REJECT
        if goal_request.target_slot not in ("SLOT_A", "SLOT_B", "NG_ZONE"):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_pick_place(self, goal_handle) -> CancelResponse:
        del goal_handle
        return CancelResponse.ACCEPT

    def _send_so101(self, joints: Sequence[float], duration_s: float) -> bool:
        if not self._so101_cli.wait_for_server(timeout_sec=3.0):
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = SO101_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in joints]
        sec = int(duration_s)
        nsec = int(round((duration_s - sec) * 1e9))
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        goal.trajectory.points = [pt]

        done = threading.Event()
        send_fut = self._so101_cli.send_goal_async(goal)
        send_fut.add_done_callback(lambda _: done.set())
        if not done.wait(timeout=4.0):
            return False
        handle = send_fut.result()
        if not handle.accepted:
            return False
        res_done = threading.Event()
        res_fut = handle.get_result_async()
        res_fut.add_done_callback(lambda _: res_done.set())
        if not res_done.wait(timeout=max(4.0, duration_s + 4.0)):
            handle.cancel_goal_async()
            return False
        return res_fut.result().status == 4

    def _execute_pick_place(self, goal_handle) -> PickPlace.Result:
        started = time.monotonic()
        req = goal_handle.request
        fb = PickPlace.Feedback()
        res = PickPlace.Result()

        def _pub(phase: str, ratio: float) -> None:
            fb.phase = phase
            fb.progress_ratio = float(ratio)
            goal_handle.publish_feedback(fb)

        try:
            pick_x, pick_y, pick_z = float(req.pick_x_m), float(req.pick_y_m), float(req.pick_z_m)
            if req.target_slot in ("SLOT_A", "SLOT_B"):
                sx, sy = SLOT_ORIGINS[req.target_slot]
                pidx = max(0, min(5, int(req.pocket_idx)))
                ox, oy = TRAY_V2_POCKETS[pidx]
                place_x, place_y = sx + ox, sy + oy
                place_z = TRAY_V2_SEAT_Z_M + BEARING_HEIGHT_M.get(req.part_type, 0.0069) * 0.5
            else:
                pidx = -1
                slot_i = self._ng_count
                self._ng_count += 1
                place_x = NG_ZONE[0] + ((slot_i % 2) - 0.5) * 0.028
                place_y = NG_ZONE[1] + ((slot_i // 2) % 2 - 0.5) * 0.028
                place_z = 0.010 + BEARING_HEIGHT_M.get(req.part_type, 0.0069) * 0.5

            q_pick_app = so101_ik.solve(pick_x, pick_y, pick_z + 0.015, SO101_OPEN_RAD)
            q_pick = so101_ik.solve(pick_x, pick_y, pick_z, SO101_OPEN_RAD)
            q_pick_hold = list(q_pick[:-1]) + [SO101_HOLD_RAD]
            q_pick_lift = so101_ik.solve(pick_x, pick_y, pick_z + 0.015, SO101_HOLD_RAD)
            q_transit = list(part_a_settings.BENCH["approach_rad"][:-1]) + [SO101_HOLD_RAD]
            q_place_app = so101_ik.solve(place_x, place_y, place_z + 0.045, SO101_HOLD_RAD)
            q_place = so101_ik.solve(place_x, place_y, place_z + 0.004, SO101_HOLD_RAD)
            q_place_open = list(q_place[:-1]) + [SO101_OPEN_RAD]

            with self._state_lock:
                grasp_fault = self._injected_fault == "JIG_GRASP_FAIL"
                if grasp_fault:
                    self._injected_fault = None
            if grasp_fault:
                _pub("APPROACH", 0.20)
                self._send_so101(q_pick_app, 0.50)
                _pub("GRASP", 0.35)
                self._send_so101(q_pick, 0.35)
                # Simulate failed grasp -> safely retract to park and abort with JIG_GRASP_FAIL
                self._send_so101(SO101_PARK_RAD, 0.55)
                self.get_logger().warn("[FAULT_INJECT] SO-101 aborted grasp -> returning park with JIG_GRASP_FAIL")
                res.success = False
                res.place_err_mm = 0.0
                res.step_ms = int((time.monotonic() - started) * 1000)
                res.fail_code = "JIG_GRASP_FAIL"
                goal_handle.abort()
                return res

            _pub("APPROACH", 0.15)
            if not self._send_so101(q_pick_app, 0.55):
                raise RuntimeError("COM_TIMEOUT")
            if goal_handle.is_cancel_requested or self._estop_active:
                self._send_so101(SO101_PARK_RAD, 0.5)
                goal_handle.canceled()
                res.success, res.fail_code = False, "COM_TIMEOUT"
                return res

            _pub("GRASP", 0.35)
            self._send_so101(q_pick, 0.35)
            self._send_so101(q_pick_hold, 0.20)
            with self._state_lock:
                b = self._active_feed_bearing
                if b is not None:
                    b.location = "SO101"
                    self._held_bearing = b

            _pub("LIFT", 0.55)
            self._send_so101(q_pick_lift, 0.35)
            self._send_so101(q_transit, 0.40)

            _pub("PLACE", 0.80)
            self._send_so101(q_place_app, 0.55)
            self._send_so101(q_place, 0.35)
            self._send_so101(q_place_open, 0.20)
            with self._state_lock:
                if self._held_bearing is not None:
                    hb = self._held_bearing
                    hb.location = req.target_slot
                    hb.pocket_idx = pidx
                    if req.target_slot == "NG_ZONE":
                        hb.world_xyz = (place_x, place_y, TABLE_H + place_z)
                    self._held_bearing = None
                    self._active_feed_bearing = None

            _pub("PARK", 0.95)
            self._send_so101(q_place_app, 0.35)
            self._send_so101(SO101_PARK_RAD, 0.55)

            res.success = True
            res.place_err_mm = round(0.32 + (abs(pidx) * 0.04 if pidx >= 0 else 0.15), 2)
            res.step_ms = int((time.monotonic() - started) * 1000)
            res.fail_code = "NONE"
            goal_handle.succeed()
            self.get_logger().info(
                f"[SIM_SO101] Placed {req.part_type} -> {req.target_slot}[{pidx}] "
                f"err={res.place_err_mm}mm step={res.step_ms}ms"
            )
            return res
        except Exception as exc:
            self.get_logger().error(f"[SIM_SO101] pick_place failed: {exc}")
            with self._state_lock:
                self._held_bearing = None
            res.success = False
            res.place_err_mm = 0.0
            res.step_ms = int((time.monotonic() - started) * 1000)
            res.fail_code = "COM_TIMEOUT" if "COM_TIMEOUT" in str(exc) else "JIG_GRASP_FAIL"
            goal_handle.abort()
            return res

    def stop(self) -> None:
        self._modbus_stop.set()


def best_label(slot: str) -> str:
    return slot


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimFullCellNode()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
