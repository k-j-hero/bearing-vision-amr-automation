#!/usr/bin/env python3
"""Dobot Magician Real-Hardware Suction Teaching & Check CLI (F-B14).

Supports interactive or scripted commands against real pydobotplus hardware or --dry-run mock.
Saves coordinates in world_abs_mm (local_z + table_height_abs_mm) into Part B's
config/dobot_teach.yaml so Gazebo simulation, IK, and future training share one frame.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

import yaml

# Allow direct CLI execution without ros2 run if workspace not sourced
_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from bearing_logistics_py.dobot_adapter import (  # noqa: E402
    DobotPose,
    PyDobotPlusTransport,
    load_dobot_teach_config,
    resolve_dobot_teach_path,
)


class _DryRunDobotDevice:
    """In-memory fake pydobotplus.Dobot for dry-run CLI validation."""

    def __init__(self, initial_local_pose: Tuple[float, float, float, float] = (195.0, -70.0, 30.0, 0.0)) -> None:
        self._x, self._y, self._z, self._r = initial_local_pose
        self._idx = 0
        self.suction_on = False
        self.grip_closed = False

    def speed(self, velocity: float = 30.0, acceleration: float = 30.0) -> None:
        del velocity, acceleration

    def clear_alarms(self) -> None:
        pass

    def _set_queued_cmd_start_exec(self) -> None:
        pass

    def _set_queued_cmd_stop_exec(self) -> None:
        pass

    def _set_queued_cmd_clear(self) -> None:
        pass

    def _get_queued_cmd_current_index(self) -> int:
        return self._idx

    def home(self) -> int:
        self._idx += 1
        self._x, self._y, self._z, self._r = (200.0, 0.0, 120.0, 0.0)
        return self._idx

    def move_to(self, x: float, y: float, z: float, r: float = 0.0, wait: bool = False) -> int:
        del wait
        self._idx += 1
        self._x, self._y, self._z, self._r = float(x), float(y), float(z), float(r)
        return self._idx

    def suck(self, enable: bool) -> int:
        self._idx += 1
        self.suction_on = bool(enable)
        return self._idx

    def grip(self, enable: bool) -> int:
        self._idx += 1
        self.grip_closed = bool(enable)
        return self._idx

    def get_pose(self):
        class _Pos:
            def __init__(self, x, y, z, r):
                self.x, self.y, self.z, self.r = x, y, z, r

        class _PoseWrap:
            def __init__(self, pos):
                self.position = pos

        return _PoseWrap(_Pos(self._x, self._y, self._z, self._r))

    def close(self) -> None:
        pass


def save_dobot_teach_yaml(path: Path, teach_data: Dict[str, Any]) -> None:
    """Atomically write LF-normalized dobot_teach.yaml."""
    payload = {
        "coord_frame": "world_abs_mm",
        "table_height_abs_mm": round(float(teach_data["table_height_abs_mm"]), 2),
        "slots_mm": {
            slot: [round(float(v), 2) for v in teach_data["slots_mm"][slot]]
            for slot in ("SLOT_A", "SLOT_B")
        },
        "tb3_dock_mm": [round(float(v), 2) for v in teach_data["tb3_dock_mm"]],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".yaml.tmp")
    text = yaml.safe_dump(payload, sort_keys=False, default_flow_style=False)
    tmp.write_text(text.replace("\r\n", "\n"), encoding="utf-8", newline="\n")
    os.replace(tmp, path)


class DobotTeachSession:
    """Command processor for Dobot suction check and waypoint teaching."""

    def __init__(
        self,
        transport: PyDobotPlusTransport,
        teach_data: Dict[str, Any],
        teach_path: Path,
    ) -> None:
        self.transport = transport
        self.teach_data = teach_data
        self.teach_path = teach_path

    def current_local_pose(self) -> Tuple[float, float, float, float]:
        dev = self.transport._device
        if dev is None:
            raise RuntimeError("Dobot not connected")
        p = dev.get_pose().position
        return float(p.x), float(p.y), float(p.z), float(p.r)

    def handle_line(self, line: str) -> Tuple[bool, str]:
        tokens = line.strip().split()
        if not tokens:
            return True, ""
        cmd = tokens[0].lower()

        if cmd in ("quit", "exit", "q"):
            return False, "Exiting Dobot teach CLI."
        if cmd == "help":
            return True, (
                "Commands: pose | clear | home | suck on|off | grip on|off | "
                "jog x|y|z <mm> | move <x> <y> <z_local> | "
                "record SLOT_A|SLOT_B|TB3_DOCK | show | save | quit"
            )
        if cmd == "pose":
            x, y, z_loc, r = self.current_local_pose()
            z_abs = z_loc + self.transport.table_height_abs_mm
            return True, (
                f"local_mm=({x:.2f}, {y:.2f}, {z_loc:.2f}, r={r:.1f}) | "
                f"world_abs_mm=({x:.2f}, {y:.2f}, {z_abs:.2f})"
            )
        if cmd == "clear":
            self.transport.clear_alarms()
            return True, "Alarms cleared and queue started."
        if cmd == "home":
            idx = self.transport.home()
            return True, f"Homing queued (idx={idx})."
        if cmd in ("suck", "grip") and len(tokens) == 2:
            arg = tokens[1].lower()
            if arg not in ("on", "off"):
                return True, f"Usage: {cmd} on|off"
            closed = arg == "on"
            prev_ee = self.transport.end_effector
            self.transport.end_effector = "suction" if cmd == "suck" else "gripper"
            try:
                idx = self.transport.enqueue_grip(closed)
            finally:
                self.transport.end_effector = prev_ee
            return True, f"{cmd} {'ON' if closed else 'OFF'} queued (idx={idx})."
        if cmd == "jog" and len(tokens) == 3:
            axis = tokens[1].lower()
            delta = float(tokens[2])
            x, y, z_loc, r = self.current_local_pose()
            if axis == "x":
                x += delta
            elif axis == "y":
                y += delta
            elif axis == "z":
                z_loc += delta
            else:
                return True, "Axis must be x, y, or z."
            z_abs = z_loc + self.transport.table_height_abs_mm
            idx = self.transport.enqueue_ptp(DobotPose(x, y, z_abs, r_deg=r, stage="TEACH_JOG"))
            return True, f"Jog -> local=({x:.2f}, {y:.2f}, {z_loc:.2f}) idx={idx}"
        if cmd == "move" and len(tokens) == 4:
            x, y, z_loc = float(tokens[1]), float(tokens[2]), float(tokens[3])
            z_abs = z_loc + self.transport.table_height_abs_mm
            idx = self.transport.enqueue_ptp(DobotPose(x, y, z_abs, stage="TEACH_MOVE"))
            return True, f"Move -> local=({x:.2f}, {y:.2f}, {z_loc:.2f}) world_abs_z={z_abs:.2f} idx={idx}"
        if cmd == "record" and len(tokens) == 2:
            target = tokens[1].upper()
            x, y, z_loc, _ = self.current_local_pose()
            z_abs = z_loc + self.transport.table_height_abs_mm
            coords = (round(x, 2), round(y, 2), round(z_abs, 2))
            if target in ("SLOT_A", "SLOT_B"):
                self.teach_data["slots_mm"][target] = coords
            elif target == "TB3_DOCK":
                self.teach_data["tb3_dock_mm"] = coords
            else:
                return True, "Record target must be SLOT_A, SLOT_B, or TB3_DOCK."
            return True, f"Recorded {target} world_abs_mm={coords} (local_z={z_loc:.2f}mm)"
        if cmd == "show":
            return True, (
                f"table_height_abs_mm={self.teach_data['table_height_abs_mm']} "
                f"slots={self.teach_data['slots_mm']} tb3_dock={self.teach_data['tb3_dock_mm']}"
            )
        if cmd == "save":
            save_dobot_teach_yaml(self.teach_path, self.teach_data)
            return True, f"Saved teach YAML to {self.teach_path}"
        return True, f"Unknown or malformed command '{line}'. Type 'help'."


def run_cli(argv: Optional[List[str]] = None, commands: Optional[Iterable[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Dobot Magician Suction Teaching & Check CLI (F-B14)")
    parser.add_argument("--port", default="/dev/dobot")
    parser.add_argument("--teach-file", default="")
    parser.add_argument("--table-height-mm", type=float, default=180.0)
    parser.add_argument("--vel-scale", type=float, default=0.25)
    parser.add_argument("--acc-scale", type=float, default=0.25)
    parser.add_argument("--dry-run", action="store_true", help="Use in-memory mock device without USB Dobot")
    parser.add_argument("--suction-test", action="store_true", help="Pulse suction ON for 1.5s then OFF and exit")
    parser.add_argument("--cmd", action="append", default=[], help="Non-interactive command(s) to run sequentially")
    args = parser.parse_args(argv)

    teach_path = (
        Path(args.teach_file).expanduser().resolve()
        if args.teach_file
        else (resolve_dobot_teach_path() or (_PKG_ROOT / "config" / "dobot_teach.yaml"))
    )
    teach_data = load_dobot_teach_config(str(teach_path) if teach_path.is_file() else None)
    teach_data["table_height_abs_mm"] = float(args.table_height_mm)

    transport = PyDobotPlusTransport(
        end_effector="suction",
        table_height_abs_mm=float(args.table_height_mm),
    )
    if args.dry_run:
        transport._device = _DryRunDobotDevice()
    else:
        transport.connect(args.port, args.vel_scale, args.acc_scale)
        transport.clear_alarms()

    session = DobotTeachSession(transport=transport, teach_data=teach_data, teach_path=teach_path)
    try:
        if args.suction_test:
            print(session.handle_line("suck on")[1])
            time.sleep(0.05 if args.dry_run else 1.5)
            print(session.handle_line("suck off")[1])
            return 0

        batch = list(commands) if commands is not None else list(args.cmd)
        if batch:
            for line in batch:
                keep, out = session.handle_line(line)
                if out:
                    print(out)
                if not keep:
                    break
            return 0

        print("Dobot Teach CLI ready. Type 'help' for commands.")
        while True:
            try:
                line = input("dobot> ")
            except EOFError:
                break
            keep, out = session.handle_line(line)
            if out:
                print(out)
            if not keep:
                break
    finally:
        transport.disconnect()
    return 0


def main() -> None:
    raise SystemExit(run_cli())


if __name__ == "__main__":
    main()
