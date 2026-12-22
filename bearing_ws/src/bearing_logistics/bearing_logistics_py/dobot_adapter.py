"""Dobot Magician pure-Python ARM64 handover adapter (F-B10, F-B11, F-B12, F-B13).

Supports mode="mock" | "sim" | "real" without x86 DobotDll.so dependency:
- Non-blocking wait=False queue polling (20-50ms) for <200ms cancel / E-Stop stop.
- Startup & recovery ClearAllAlarmsState() + SetHOMECmd() with vel/acc clamped to config.yaml.
- LOAD_TO_AMR (180mm -> 200mm) and RETURN_TO_SLOT (200mm -> 180mm) waypoint trajectories.
"""

from __future__ import annotations

import math
import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Protocol, Sequence, Tuple

import yaml


DOBOT_L2_MM = 135.0
DOBOT_L3_MM = 147.0
DOBOT_TOOL_REACH_MM = 60.0
DOBOT_TOOL_DROP_MM = 55.0
DOBOT_SHOULDER_ABS_Z_MM = 311.0  # worktable 180mm + base_link_to_shoulder 131mm
DOBOT_GRIP_OPEN_M = 0.012
DOBOT_GRIP_CLOSED_M = 0.0
DOBOT_HOME_JOINTS_RAD: Tuple[float, float, float, float] = (
    math.pi * 0.5,
    0.15,
    1.25,
    math.pi * 0.5 - 1.40,
)


def calc_dobot_ik_rad(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    r_deg: float = 0.0,
    *,
    rear_arm_mm: float = DOBOT_L2_MM,
    forearm_mm: float = DOBOT_L3_MM,
    tool_reach_mm: float = DOBOT_TOOL_REACH_MM,
    tool_drop_mm: float = DOBOT_TOOL_DROP_MM,
    shoulder_abs_z_mm: float = DOBOT_SHOULDER_ABS_Z_MM,
) -> Tuple[float, float, float, float]:
    """Analytical 4-DOF Dobot IK returning (j1_yaw, j2_shoulder, j3_elbow, j4_level) in radians."""
    del r_deg
    j1 = math.atan2(y_mm, x_mm)
    r_xy = math.hypot(x_mm, y_mm)
    r_w = r_xy - tool_reach_mm
    if r_w < 5.0:
        raise ValueError(f"Target ({x_mm}, {y_mm}) too close to Dobot base axis (r_w={r_w:.1f}mm)")

    z_w = (z_mm + tool_drop_mm) - shoulder_abs_z_mm
    d = math.hypot(r_w, z_w)
    min_d = abs(rear_arm_mm - forearm_mm)
    max_d = rear_arm_mm + forearm_mm
    if d < min_d - 1e-4 or d > max_d + 1e-4:
        raise ValueError(
            f"Target ({x_mm}, {y_mm}, {z_mm}) unreachable: wrist dist {d:.1f}mm outside [{min_d:.1f}, {max_d:.1f}]"
        )

    cos_phi = max(-1.0, min(1.0, (rear_arm_mm**2 + d**2 - forearm_mm**2) / (2.0 * rear_arm_mm * d)))
    alpha = math.atan2(r_w, z_w)
    j2 = alpha - math.acos(cos_phi)

    cos_gamma = max(-1.0, min(1.0, (rear_arm_mm**2 + forearm_mm**2 - d**2) / (2.0 * rear_arm_mm * forearm_mm)))
    j3 = math.pi - math.acos(cos_gamma)
    j4 = (math.pi * 0.5) - (j2 + j3)
    return j1, j2, j3, j4


def calc_dobot_fk_mm(
    j1: float,
    j2: float,
    j3: float,
    *,
    rear_arm_mm: float = DOBOT_L2_MM,
    forearm_mm: float = DOBOT_L3_MM,
    tool_reach_mm: float = DOBOT_TOOL_REACH_MM,
    tool_drop_mm: float = DOBOT_TOOL_DROP_MM,
    shoulder_abs_z_mm: float = DOBOT_SHOULDER_ABS_Z_MM,
) -> Tuple[float, float, float]:
    """Forward kinematics matching calc_dobot_ik_rad for verification/tests (floor Z_abs in mm)."""
    r_w = rear_arm_mm * math.sin(j2) + forearm_mm * math.sin(j2 + j3)
    z_w = rear_arm_mm * math.cos(j2) + forearm_mm * math.cos(j2 + j3)
    r_xy = r_w + tool_reach_mm
    return (
        r_xy * math.cos(j1),
        r_xy * math.sin(j1),
        shoulder_abs_z_mm + z_w - tool_drop_mm,
    )


@dataclass(frozen=True)
class DobotPose:
    x_mm: float
    y_mm: float
    z_mm: float
    r_deg: float = 0.0
    grip_closed: Optional[bool] = None
    stage: str = "MOVE"


class DobotTransport(Protocol):
    """Low-level Dobot serial/mock transport interface (wait=False async queue)."""

    def connect(self, port: str, vel_scale: float, acc_scale: float) -> None: ...
    def disconnect(self) -> None: ...
    def clear_alarms(self) -> None: ...
    def home(self) -> int: ...
    def enqueue_ptp(self, pose: DobotPose) -> int: ...
    def enqueue_grip(self, closed: bool) -> int: ...
    def get_current_queued_index(self) -> int: ...
    def force_stop_and_clear(self) -> None: ...


class MockDobotTransport:
    """Deterministic in-memory transport for Gate 2 mock & unit tests."""

    def __init__(self, step_ticks: int = 2) -> None:
        self.connected = False
        self.port = ""
        self.vel_scale = 0.3
        self.acc_scale = 0.3
        self.alarms_cleared = 0
        self.homed_count = 0
        self.force_stopped = 0
        self.commands: List[Tuple[str, object]] = []
        self._queued_idx = 0
        self._executed_idx = 0
        self._ticks_per_cmd = max(1, step_ticks)
        self._poll_calls = 0

    def connect(self, port: str, vel_scale: float, acc_scale: float) -> None:
        self.port = port
        self.vel_scale = vel_scale
        self.acc_scale = acc_scale
        self.connected = True

    def disconnect(self) -> None:
        self.connected = False

    def clear_alarms(self) -> None:
        self.alarms_cleared += 1

    def home(self) -> int:
        self.homed_count += 1
        self._queued_idx += 1
        self.commands.append(("HOME", None))
        return self._queued_idx

    def enqueue_ptp(self, pose: DobotPose) -> int:
        self._queued_idx += 1
        self.commands.append(("PTP", pose))
        return self._queued_idx

    def enqueue_grip(self, closed: bool) -> int:
        self._queued_idx += 1
        self.commands.append(("GRIP", closed))
        return self._queued_idx

    def get_current_queued_index(self) -> int:
        self._poll_calls += 1
        if self._poll_calls % self._ticks_per_cmd == 0 and self._executed_idx < self._queued_idx:
            self._executed_idx += 1
        return self._executed_idx

    def force_stop_and_clear(self) -> None:
        self.force_stopped += 1
        self._executed_idx = self._queued_idx


class GazeboTrajectoryDobotTransport:
    """Async Gazebo Classic 11 ros2_control trajectory transport (wait=False queue semantics)."""

    def __init__(
        self,
        send_traj_fn: Callable[[Sequence[float], float, Callable[[bool], None]], None],
        cancel_traj_fn: Callable[[], None],
        on_grip_fn: Optional[Callable[[bool], None]] = None,
    ) -> None:
        self._send_traj = send_traj_fn
        self._cancel_traj = cancel_traj_fn
        self._on_grip = on_grip_fn
        self._lock = threading.Lock()
        self.connected = False
        self.vel_scale = 0.3
        self.acc_scale = 0.3
        self.alarms_cleared = 0
        self.force_stopped = 0
        self._queued_idx = 0
        self._executed_idx = 0
        self._current_joints: Tuple[float, float, float, float] = DOBOT_HOME_JOINTS_RAD
        self._grip_closed = False

    def connect(self, port: str, vel_scale: float, acc_scale: float) -> None:
        del port
        self.vel_scale = max(0.05, min(1.0, float(vel_scale)))
        self.acc_scale = max(0.05, min(1.0, float(acc_scale)))
        self.connected = True

    def disconnect(self) -> None:
        self.connected = False

    def clear_alarms(self) -> None:
        self.alarms_cleared += 1

    def _dispatch(self, joints: Tuple[float, float, float, float], grip_closed: bool, duration_s: float) -> int:
        with self._lock:
            self._queued_idx += 1
            target_idx = self._queued_idx
            self._current_joints = joints
            self._grip_closed = grip_closed
            full_cmd = [joints[0], joints[1], joints[2], joints[3]]

        def _on_done(ok: bool) -> None:
            if ok:
                with self._lock:
                    if target_idx > self._executed_idx:
                        self._executed_idx = target_idx

        self._send_traj(full_cmd, duration_s, _on_done)
        return target_idx

    def home(self) -> int:
        dur = max(0.35, 0.45 / self.vel_scale)
        return self._dispatch(DOBOT_HOME_JOINTS_RAD, False, dur)

    def enqueue_ptp(self, pose: DobotPose) -> int:
        joints = calc_dobot_ik_rad(pose.x_mm, pose.y_mm, pose.z_mm, pose.r_deg)
        # Scale motion duration gently by joint delta and config vel_scale
        max_delta = max(abs(a - b) for a, b in zip(joints, self._current_joints))
        dur = max(0.35, min(2.5, (0.25 + max_delta * 0.45) / max(0.2, self.vel_scale * 2.0)))
        return self._dispatch(joints, self._grip_closed, dur)

    def enqueue_grip(self, closed: bool) -> int:
        if self._on_grip is not None:
            self._on_grip(closed)
        return self._dispatch(self._current_joints, closed, 0.25)

    def get_current_queued_index(self) -> int:
        with self._lock:
            return self._executed_idx

    def force_stop_and_clear(self) -> None:
        self.force_stopped += 1
        self._cancel_traj()


class PyDobotPlusTransport:
    """Real ARM64 USB serial transport using pydobotplus/pyserial (wait=False)."""

    def __init__(
        self,
        end_effector: str = "suction",
        table_height_abs_mm: float = 180.0,
        min_local_z_mm: float = -70.0,
        max_local_z_mm: float = 155.0,
    ) -> None:
        if end_effector not in ("suction", "gripper"):
            raise ValueError(f"Unsupported end_effector '{end_effector}' (expected 'suction' or 'gripper')")
        self.end_effector = end_effector
        self.table_height_abs_mm = float(table_height_abs_mm)
        self.min_local_z_mm = float(min_local_z_mm)
        self.max_local_z_mm = float(max_local_z_mm)
        self._device = None

    def to_local_z_mm(self, world_abs_z_mm: float) -> float:
        """Convert floor-referenced world_abs Z (mm) into Dobot Magician base-local Z (mm)."""
        local_z = float(world_abs_z_mm) - self.table_height_abs_mm
        if local_z < self.min_local_z_mm or local_z > self.max_local_z_mm:
            raise ValueError(
                f"Dobot local Z {local_z:.1f}mm (from world_abs={world_abs_z_mm:.1f}mm) "
                f"outside safe range [{self.min_local_z_mm:.1f}, {self.max_local_z_mm:.1f}]mm"
            )
        return local_z

    def connect(self, port: str, vel_scale: float, acc_scale: float) -> None:
        try:
            from pydobotplus import Dobot  # type: ignore
        except ImportError as exc:
            raise RuntimeError("pydobotplus is required for mode='real' Dobot control") from exc
        self._device = Dobot(port=port)
        # Enforce safety_limits from config.yaml (0.0 ~ 1.0 -> percentage 0 ~ 100)
        vel_pct = max(5.0, min(100.0, vel_scale * 100.0))
        acc_pct = max(5.0, min(100.0, acc_scale * 100.0))
        self._device.speed(velocity=vel_pct, acceleration=acc_pct)

    def disconnect(self) -> None:
        if self._device is not None:
            self._device.close()
            self._device = None

    def clear_alarms(self) -> None:
        if self._device is not None:
            if hasattr(self._device, "clear_alarms"):
                self._device.clear_alarms()
            if hasattr(self._device, "_set_queued_cmd_start_exec"):
                self._device._set_queued_cmd_start_exec()

    def home(self) -> int:
        if self._device is None:
            raise RuntimeError("Dobot not connected")
        if hasattr(self._device, "_set_queued_cmd_start_exec"):
            self._device._set_queued_cmd_start_exec()
        return int(self._device.home())

    def enqueue_ptp(self, pose: DobotPose) -> int:
        if self._device is None:
            raise RuntimeError("Dobot not connected")
        local_z = self.to_local_z_mm(pose.z_mm)
        return int(self._device.move_to(pose.x_mm, pose.y_mm, local_z, pose.r_deg, wait=False))

    def enqueue_grip(self, closed: bool) -> int:
        if self._device is None:
            raise RuntimeError("Dobot not connected")
        if self.end_effector == "suction":
            if hasattr(self._device, "suck"):
                return int(self._device.suck(bool(closed)))
            return int(self._device._set_end_effector_suction_cup(bool(closed)))
        return int(self._device.grip(bool(closed)))

    def get_current_queued_index(self) -> int:
        if self._device is None:
            raise RuntimeError("Dobot not connected")
        return int(self._device._get_queued_cmd_current_index())

    def force_stop_and_clear(self) -> None:
        if self._device is not None:
            if hasattr(self._device, "_set_queued_cmd_stop_exec"):
                self._device._set_queued_cmd_stop_exec()
            elif hasattr(self._device, "_set_queued_cmd_force_stop_exec"):
                self._device._set_queued_cmd_force_stop_exec()
            if hasattr(self._device, "_set_queued_cmd_clear"):
                self._device._set_queued_cmd_clear()


@dataclass
class HandoverExecResult:
    success: bool
    step_ms: int
    fail_code: str = "NONE"
    cancelled: bool = False


class DobotHandoverController:
    """Executes LOAD_TO_AMR and RETURN_TO_SLOT with async queue polling and <200ms E-Stop/Cancel."""

    def __init__(
        self,
        mode: str = "mock",
        port: str = "/dev/dobot",
        vel_scale: float = 0.3,
        acc_scale: float = 0.3,
        poll_interval_s: float = 0.03,
        handover_timeout_s: float = 20.0,
        home_timeout_s: float = 60.0,
        end_effector: str = "suction",
        table_height_abs_mm: float = 180.0,
        slot_coords_mm: Optional[Dict[str, Tuple[float, float, float]]] = None,
        tb3_dock_coords_mm: Tuple[float, float, float] = (-30.0, 245.0, 230.0),
        transport: Optional[DobotTransport] = None,
        monotonic_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
    ) -> None:
        if mode not in ("mock", "sim", "real"):
            raise ValueError(f"Invalid mode '{mode}'")
        if end_effector not in ("suction", "gripper"):
            raise ValueError(f"Invalid end_effector '{end_effector}'")
        self.mode = mode
        self.end_effector = end_effector
        self.port = port
        self.table_height_abs_mm = float(table_height_abs_mm)
        self.vel_scale = max(0.05, min(1.0, float(vel_scale)))
        self.acc_scale = max(0.05, min(1.0, float(acc_scale)))
        self.poll_interval_s = max(0.01, min(0.05, float(poll_interval_s)))
        self.handover_timeout_s = float(handover_timeout_s)
        self.home_timeout_s = max(float(handover_timeout_s), float(home_timeout_s))
        self._monotonic = monotonic_fn or time.monotonic
        self._sleep = sleep_fn or time.sleep

        # Default DEC-012 world_abs coordinates (mm) for sim-to-real & future learning parity
        self.slot_coords_mm = slot_coords_mm or {
            "SLOT_A": (195.0, -70.0, 210.0),
            "SLOT_B": (195.0, 70.0, 210.0),
        }
        self.tb3_dock_coords_mm = tb3_dock_coords_mm

        if transport is not None:
            self._transport = transport
        elif mode == "real":
            self._transport = PyDobotPlusTransport(
                end_effector=end_effector,
                table_height_abs_mm=self.table_height_abs_mm,
            )
        else:
            self._transport = MockDobotTransport()

        self._cancel_event = threading.Event()
        self._estop_active = False

    def initialize(self) -> None:
        """Connect, clear alarms, and run startup homing."""
        self._transport.connect(self.port, self.vel_scale, self.acc_scale)
        self._transport.clear_alarms()
        idx = self._transport.home()
        self._wait_for_queue_index(idx, timeout_s=self.home_timeout_s)

    def shutdown(self) -> None:
        self._transport.disconnect()

    def request_cancel(self) -> None:
        self._cancel_event.set()
        self._transport.force_stop_and_clear()

    def set_estop(self, active: bool) -> None:
        self._estop_active = active
        if active:
            self.request_cancel()

    def build_trajectory(self, command: str, target_slot: str) -> List[DobotPose]:
        """Build safe aerial-clearance trajectory for LOAD_TO_AMR or RETURN_TO_SLOT."""
        if target_slot not in self.slot_coords_mm:
            raise ValueError(f"Unknown target_slot '{target_slot}'")
        sx, sy, sz = self.slot_coords_mm[target_slot]
        dx, dy, dz = self.tb3_dock_coords_mm
        cruise_z = max(sz, dz) + 45.0  # clear raised TB3 deck with 24mm tray attached

        if command == "LOAD_TO_AMR":
            return [
                DobotPose(sx, sy, cruise_z, stage="APPROACH_PICK"),
                DobotPose(sx, sy, sz, grip_closed=True, stage="GRASP_TRAY"),
                DobotPose(sx, sy, cruise_z, stage="LIFT_TRAY"),
                DobotPose(dx, dy, cruise_z, stage="MOVE_TO_PLACE"),
                DobotPose(dx, dy, dz, grip_closed=False, stage="RELEASE_TRAY"),
                DobotPose(dx, dy, cruise_z, stage="RETRACT"),
            ]
        if command == "RETURN_TO_SLOT":
            return [
                DobotPose(dx, dy, cruise_z, stage="APPROACH_PICK"),
                DobotPose(dx, dy, dz, grip_closed=True, stage="GRASP_TRAY"),
                DobotPose(dx, dy, cruise_z, stage="LIFT_TRAY"),
                DobotPose(sx, sy, cruise_z, stage="MOVE_TO_PLACE"),
                DobotPose(sx, sy, sz, grip_closed=False, stage="RELEASE_TRAY"),
                DobotPose(sx, sy, cruise_z, stage="RETRACT"),
            ]
        raise ValueError(f"Unsupported handover command '{command}'")

    def _wait_for_queue_index(self, target_idx: int, timeout_s: float) -> Tuple[bool, str]:
        deadline = self._monotonic() + timeout_s
        while True:
            if self._estop_active or self._cancel_event.is_set():
                self._transport.force_stop_and_clear()
                return False, "CANCELLED"
            if self._transport.get_current_queued_index() >= target_idx:
                return True, "NONE"
            if self._monotonic() >= deadline:
                self._transport.force_stop_and_clear()
                return False, "COM_TIMEOUT"
            self._sleep(self.poll_interval_s)

    def execute_handover(
        self,
        command: str,
        target_slot: str,
        feedback_cb: Optional[Callable[[str, float], None]] = None,
    ) -> HandoverExecResult:
        """Execute LOAD_TO_AMR or RETURN_TO_SLOT with non-blocking queue polling."""
        self._cancel_event.clear()
        started = self._monotonic()
        if self._estop_active:
            return HandoverExecResult(success=False, step_ms=0, fail_code="COM_TIMEOUT", cancelled=True)

        poses = self.build_trajectory(command, target_slot)
        total = len(poses)

        for i, pose in enumerate(poses):
            if feedback_cb is not None:
                feedback_cb(pose.stage, float(i) / float(total))

            idx = self._transport.enqueue_ptp(pose)
            ok, err = self._wait_for_queue_index(idx, timeout_s=self.handover_timeout_s)
            if not ok:
                elapsed = max(0, int(round((self._monotonic() - started) * 1000.0)))
                if err == "CANCELLED":
                    return HandoverExecResult(success=False, step_ms=elapsed, fail_code="NONE", cancelled=True)
                return HandoverExecResult(success=False, step_ms=elapsed, fail_code="COM_TIMEOUT")

            if pose.grip_closed is not None:
                g_idx = self._transport.enqueue_grip(pose.grip_closed)
                ok_g, err_g = self._wait_for_queue_index(g_idx, timeout_s=self.handover_timeout_s)
                if not ok_g:
                    elapsed = max(0, int(round((self._monotonic() - started) * 1000.0)))
                    if err_g == "CANCELLED":
                        return HandoverExecResult(success=False, step_ms=elapsed, fail_code="NONE", cancelled=True)
                    return HandoverExecResult(success=False, step_ms=elapsed, fail_code="COM_TIMEOUT")

        # Return to retracted FOV-clear home pose after handover so D435i / SO-101 view is unobstructed
        h_idx = self._transport.home()
        ok_h, err_h = self._wait_for_queue_index(h_idx, timeout_s=self.handover_timeout_s)
        if not ok_h:
            elapsed = max(0, int(round((self._monotonic() - started) * 1000.0)))
            if err_h == "CANCELLED":
                return HandoverExecResult(success=False, step_ms=elapsed, fail_code="NONE", cancelled=True)
            return HandoverExecResult(success=False, step_ms=elapsed, fail_code="COM_TIMEOUT")

        if feedback_cb is not None:
            feedback_cb("DONE", 1.0)
        elapsed = max(0, int(round((self._monotonic() - started) * 1000.0)))
        return HandoverExecResult(success=True, step_ms=elapsed, fail_code="NONE")


def resolve_dobot_teach_path(explicit_path: Optional[str] = None) -> Optional[Path]:
    """Locate Part B dobot_teach.yaml in install share or source config directory."""
    if explicit_path:
        p = Path(explicit_path).expanduser().resolve()
        return p if p.is_file() else None
    env_p = os.environ.get("BEARING_DOBOT_TEACH_PATH")
    if env_p:
        p = Path(env_p).expanduser().resolve()
        if p.is_file():
            return p
    try:
        from ament_index_python.packages import get_package_share_directory

        share_cfg = Path(get_package_share_directory("bearing_logistics")) / "config" / "dobot_teach.yaml"
        if share_cfg.is_file():
            return share_cfg
    except Exception:
        pass
    here = Path(__file__).resolve()
    for parent in here.parents:
        candidate = parent / "config" / "dobot_teach.yaml"
        if candidate.is_file():
            return candidate
        candidate_ws = parent / "bearing_ws" / "src" / "bearing_logistics" / "config" / "dobot_teach.yaml"
        if candidate_ws.is_file():
            return candidate_ws
    return None


def load_dobot_teach_config(explicit_path: Optional[str] = None) -> Dict[str, Any]:
    """Load taught coordinates in world_abs_mm (returns defaults when file absent)."""
    defaults: Dict[str, Any] = {
        "coord_frame": "world_abs_mm",
        "table_height_abs_mm": 180.0,
        "slots_mm": {
            "SLOT_A": (195.0, -70.0, 210.0),
            "SLOT_B": (195.0, 70.0, 210.0),
        },
        "tb3_dock_mm": (-30.0, 245.0, 230.0),
    }
    cfg_path = resolve_dobot_teach_path(explicit_path)
    if cfg_path is None:
        return defaults
    with cfg_path.open("r", encoding="utf-8") as fp:
        raw = yaml.safe_load(fp) or {}
    if not isinstance(raw, dict):
        return defaults

    table_h = float(raw.get("table_height_abs_mm", 180.0))
    frame = str(raw.get("coord_frame", "world_abs_mm")).strip()
    z_add = table_h if frame == "dobot_local_mm" else 0.0

    slots: Dict[str, Tuple[float, float, float]] = dict(defaults["slots_mm"])
    raw_slots = raw.get("slots_mm", {})
    if isinstance(raw_slots, dict):
        for k in ("SLOT_A", "SLOT_B"):
            v = raw_slots.get(k)
            if isinstance(v, (list, tuple)) and len(v) == 3:
                slots[k] = (float(v[0]), float(v[1]), float(v[2]) + z_add)

    raw_dock = raw.get("tb3_dock_mm")
    dock = defaults["tb3_dock_mm"]
    if isinstance(raw_dock, (list, tuple)) and len(raw_dock) == 3:
        dock = (float(raw_dock[0]), float(raw_dock[1]), float(raw_dock[2]) + z_add)

    return {
        "coord_frame": "world_abs_mm",
        "table_height_abs_mm": table_h,
        "slots_mm": slots,
        "tb3_dock_mm": dock,
    }
