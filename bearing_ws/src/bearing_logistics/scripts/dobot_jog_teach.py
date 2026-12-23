#!/usr/bin/env python3
"""Interactive single-key Dobot Magician jog & coordinate teaching tool (Part B).

Allows real-time directional jogging with user-selectable step size (0.1 ~ 20 mm),
live local/world coordinate readout, suction toggle, and 1-key recording of
SLOT_A, SLOT_B, and TB3_DOCK into config/dobot_teach.yaml.

Controls:
  W / S   : +X / -X (forward / back)
  A / D   : +Y / -Y (left / right)
  R / F   : +Z / -Z (up / down)
  1..6    : step presets (0.5, 1, 2, 5, 10, 20 mm)  |  0 : 0.1 mm
  + / -   : double / halve current step size
  V       : toggle suction ON / OFF
  H       : home()
  L       : clear alarms
  P       : refresh pose
  Z / X / C : record SLOT_A / SLOT_B / TB3_DOCK (auto-saves YAML)
  J       : input custom step size (mm)
  K       : enter exact local X Y Z target to move to
  Q       : suction OFF & quit
"""

from __future__ import annotations

import argparse
import math
import os
import select
import sys
import termios
import time
import tty
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import yaml

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

STEP_PRESETS = {
    "0": 0.1,
    "1": 0.5,
    "2": 1.0,
    "3": 2.0,
    "4": 5.0,
    "5": 10.0,
    "6": 20.0,
}

# Safe physical workspace limits in Dobot base-local frame (mm)
# Note: With suction cup attached, tabletop surface is typically local_Z ~= -45 ~ -70 mm.
MIN_LOCAL_Z_MM = -85.0
MAX_LOCAL_Z_MM = 155.0
MIN_REACH_MM = 85.0
MAX_REACH_MM = 315.0


class _MockDevice:
    def __init__(self) -> None:
        self._x, self._y, self._z, self._r = 150.0, 0.0, 100.0, 0.0
        self._j = (0.0, 3.0, 13.7, 0.0)
        self._idx = 0
        self.suck_on = False

    def speed(self, velocity: float = 25.0, acceleration: float = 25.0) -> None:
        del velocity, acceleration

    def clear_alarms(self) -> None:
        pass

    def _set_queued_cmd_start_exec(self) -> None:
        pass

    def _get_queued_cmd_current_index(self) -> int:
        return self._idx

    def _set_queued_cmd_stop_exec(self) -> None:
        pass

    def _set_queued_cmd_clear(self) -> None:
        pass

    def home(self) -> int:
        self._idx += 1
        self._x, self._y, self._z, self._r = 150.0, 0.0, 100.0, 0.0
        return self._idx

    def move_to(self, x: float, y: float, z: float, r: float = 0.0, wait: bool = False) -> int:
        del wait
        self._idx += 1
        self._x, self._y, self._z, self._r = float(x), float(y), float(z), float(r)
        return self._idx

    def suck(self, enable: bool) -> int:
        self._idx += 1
        self.suck_on = bool(enable)
        return self._idx

    def get_pose(self):
        class _Pos:
            def __init__(self, x, y, z, r):
                self.x, self.y, self.z, self.r = x, y, z, r

        class _Jnt:
            def __init__(self, j):
                self.j1, self.j2, self.j3, self.j4 = j

        class _Wrap:
            def __init__(self, p, j):
                self.position = p
                self.joints = j

        return _Wrap(_Pos(self._x, self._y, self._z, self._r), _Jnt(self._j))

    def close(self) -> None:
        pass


def load_teach_yaml(path: Path, table_h: float) -> Dict[str, Any]:
    data: Dict[str, Any] = {
        "coord_frame": "world_abs_mm",
        "table_height_abs_mm": float(table_h),
        "slots_mm": {
            "SLOT_A": [195.0, -70.0, 210.0],
            "SLOT_B": [195.0, 70.0, 210.0],
        },
        "tb3_dock_mm": [-30.0, 245.0, 230.0],
    }
    if path.is_file():
        raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        if isinstance(raw, dict):
            data["table_height_abs_mm"] = float(raw.get("table_height_abs_mm", table_h))
            if isinstance(raw.get("slots_mm"), dict):
                for k in ("SLOT_A", "SLOT_B"):
                    v = raw["slots_mm"].get(k)
                    if isinstance(v, list) and len(v) == 3:
                        data["slots_mm"][k] = [float(x) for x in v]
            v = raw.get("tb3_dock_mm")
            if isinstance(v, list) and len(v) == 3:
                data["tb3_dock_mm"] = [float(x) for x in v]
    return data


def save_teach_yaml(path: Path, data: Dict[str, Any]) -> None:
    payload = {
        "coord_frame": "world_abs_mm",
        "table_height_abs_mm": round(float(data["table_height_abs_mm"]), 2),
        "slots_mm": {
            k: [round(float(v), 2) for v in data["slots_mm"][k]]
            for k in ("SLOT_A", "SLOT_B")
        },
        "tb3_dock_mm": [round(float(v), 2) for v in data["tb3_dock_mm"]],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".yaml.tmp")
    tmp.write_text(
        yaml.safe_dump(payload, sort_keys=False, default_flow_style=False).replace("\r\n", "\n"),
        encoding="utf-8",
        newline="\n",
    )
    os.replace(tmp, path)


def read_key(fd: int) -> str:
    ch = os.read(fd, 1)
    if ch == b"\x1b":
        # Handle arrow keys cleanly (ESC [ A/B/C/D)
        r, _, _ = select.select([fd], [], [], 0.05)
        if r:
            seq = os.read(fd, 2)
            return {
                b"[A": "ARROW_UP",
                b"[B": "ARROW_DOWN",
                b"[C": "ARROW_RIGHT",
                b"[D": "ARROW_LEFT",
            }.get(seq, "ESC")
        return "ESC"
    if ch == b"\x03":
        return "CTRL_C"
    return ch.decode("utf-8", errors="ignore").lower()


def wait_queue(dev: Any, target_idx: int, timeout_s: float = 10.0) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            if int(dev._get_queued_cmd_current_index()) >= target_idx:
                return True
        except Exception:
            pass
        time.sleep(0.03)
    return False


def get_pose_tuple(dev: Any) -> Tuple[float, float, float, float, float, float, float, float]:
    p = dev.get_pose()
    pos, j = p.position, p.joints
    return (
        float(pos.x), float(pos.y), float(pos.z), float(pos.r),
        float(j.j1), float(j.j2), float(j.j3), float(j.j4),
    )


def render_screen(
    pose: Tuple[float, ...],
    step_mm: float,
    suck_on: bool,
    table_h: float,
    teach_data: Dict[str, Any],
    teach_path: Path,
    msg: str,
    dry_run: bool,
) -> None:
    x, y, z, r, j1, j2, j3, j4 = pose
    reach = math.hypot(x, y)
    z_abs = z + table_h

    warn = ""
    if reach > 285.0:
        warn = f"  [주의: 반경 {reach:.1f}mm - 한계 근접!]"
    elif z < -15.0:
        warn = f"  [참고: local_Z={z:.1f}mm - 나중에 dobot_adapter.py 하한값 조정 예정]"

    def fmt_pt(name: str, w_xyz: list[float]) -> str:
        lz = w_xyz[2] - table_h
        return f"  {name:<8}: local=({w_xyz[0]:7.2f}, {w_xyz[1]:7.2f}, {lz:7.2f}) | world_Z={w_xyz[2]:7.2f}"

    lines = [
        "\x1b[2J\x1b[H",
        f"=== Dobot 정밀 조그 & 좌표 티칭 {'[DRY-RUN]' if dry_run else '[실물]'} ===",
        f"현재 위치 (local_mm) : X={x:7.2f}  Y={y:7.2f}  Z={z:7.2f}  R={r:6.2f}  (반경 r={reach:6.1f}mm){warn}",
        f"현재 위치 (world_abs): X={x:7.2f}  Y={y:7.2f}  Z={z_abs:7.2f}  (table_h={table_h:.1f}mm)",
        f"현재 조인트 (deg)    : J1={j1:6.2f}  J2={j2:6.2f}  J3={j3:6.2f}  J4={j4:6.2f}",
        f"이동 간격 (step)     : {step_mm:.2f} mm   |   석션: {'ON' if suck_on else 'OFF'}",
        "-" * 72,
        "방향키/WASD : W/↑(+X 앞)  S/↓(-X 뒤)  A/←(+Y 좌)  D/→(-Y 우)  R(+Z 위)  F(-Z 아래)",
        "간격 설정   : 0(0.1)  1(0.5)  2(1)  3(2)  4(5)  5(10)  6(20mm)  +/-(2배/절반)  J(직접입력)",
        "팁 회전(R)  : U(R -5°)  O(R +5°)  I(R 각도 직접입력, 예: 0 / 90 / -90)",
        "저장 기록   : Z(SLOT_A)  X(SLOT_B)  C(TB3_DOCK)  -> 자동 저장",
        "기타 기능   : V(석션 ON/OFF)  K(좌표 직접이동)  P(위치 갱신)  L(알람해제)  H(홈)  Q(종료)",
        "-" * 72,
        f"저장 파일: {teach_path}",
        fmt_pt("SLOT_A", teach_data["slots_mm"]["SLOT_A"]),
        fmt_pt("SLOT_B", teach_data["slots_mm"]["SLOT_B"]),
        fmt_pt("TB3_DOCK", teach_data["tb3_dock_mm"]),
        "-" * 72,
        f"상태: {msg}",
    ]
    sys.stdout.write("\r\n".join(lines) + "\r\n")
    sys.stdout.flush()


def prompt_line(old_attrs, fd: int, text: str) -> str:
    termios.tcsetattr(fd, termios.TCSADRAIN, old_attrs)
    try:
        return input(f"\n{text}: ").strip()
    except (EOFError, KeyboardInterrupt):
        return ""
    finally:
        tty.setraw(fd)


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Interactive single-key Dobot jog & teaching CLI")
    parser.add_argument("--port", default="/dev/dobot")
    parser.add_argument("--teach-file", default=str(_PKG_ROOT / "config" / "dobot_teach.yaml"))
    parser.add_argument("--table-height-mm", type=float, default=180.0)
    parser.add_argument("--vel-scale", type=float, default=0.25)
    parser.add_argument("--acc-scale", type=float, default=0.25)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--probe-only", action="store_true", help="Print pose once and exit without jogging")
    args = parser.parse_args(argv)

    teach_path = Path(args.teach_file).expanduser().resolve()
    teach_data = load_teach_yaml(teach_path, args.table_height_mm)
    table_h = float(teach_data["table_height_abs_mm"])

    if args.dry_run:
        dev: Any = _MockDevice()
    else:
        from pydobotplus import Dobot  # type: ignore

        dev = Dobot(port=args.port)
        vel_pct = max(5.0, min(100.0, args.vel_scale * 100.0))
        acc_pct = max(5.0, min(100.0, args.acc_scale * 100.0))
        dev.speed(velocity=vel_pct, acceleration=acc_pct)
        dev.clear_alarms()
        dev._set_queued_cmd_start_exec()

    if args.probe_only:
        x, y, z, r, j1, j2, j3, j4 = get_pose_tuple(dev)
        print(
            f"local_mm=({x:.2f}, {y:.2f}, {z:.2f}, r={r:.2f}) "
            f"world_abs_mm=({x:.2f}, {y:.2f}, {z + table_h:.2f}) "
            f"joints=({j1:.2f}, {j2:.2f}, {j3:.2f}, {j4:.2f})"
        )
        dev.close()
        return 0

    step_mm = 5.0
    suck_on = False
    msg = "준비 완료! W/A/S/D/R/F 또는 방향키로 이동하세요."
    fd = sys.stdin.fileno()
    old_attrs = termios.tcgetattr(fd)

    try:
        tty.setraw(fd)
        while True:
            pose = get_pose_tuple(dev)
            render_screen(pose, step_mm, suck_on, table_h, teach_data, teach_path, msg, args.dry_run)
            key = read_key(fd)

            if key in ("q", "ctrl_c"):
                break

            x, y, z, r = pose[:4]
            move_target: Optional[Tuple[float, float, float]] = None
            target_r = r

            if key in ("w", "ARROW_UP"):
                move_target = (x + step_mm, y, z)
                msg = f"+X {step_mm:.2f}mm 이동"
            elif key in ("s", "ARROW_DOWN"):
                move_target = (x - step_mm, y, z)
                msg = f"-X {step_mm:.2f}mm 이동"
            elif key in ("a", "ARROW_LEFT"):
                move_target = (x, y + step_mm, z)
                msg = f"+Y {step_mm:.2f}mm 이동"
            elif key in ("d", "ARROW_RIGHT"):
                move_target = (x, y - step_mm, z)
                msg = f"-Y {step_mm:.2f}mm 이동"
            elif key == "r":
                move_target = (x, y, z + step_mm)
                msg = f"+Z {step_mm:.2f}mm 상승"
            elif key == "f":
                move_target = (x, y, z - step_mm)
                msg = f"-Z {step_mm:.2f}mm 하강"
            elif key == "u":
                target_r = max(-90.0, r - 5.0)
                move_target = (x, y, z)
                msg = f"팁 회전 R -> {target_r:.1f}°"
            elif key == "o":
                target_r = min(90.0, r + 5.0)
                move_target = (x, y, z)
                msg = f"팁 회전 R -> {target_r:.1f}°"
            elif key == "i":
                raw = prompt_line(old_attrs, fd, "원하는 팁 각도 R (deg, -90~90, 예: 0 / 90 / -90)")
                try:
                    val = float(raw)
                    if -90.0 <= val <= 90.0:
                        target_r = val
                        move_target = (x, y, z)
                        msg = f"팁 회전 R 직접 -> {target_r:.1f}°"
                    else:
                        msg = "오류: -90 ~ 90 사이 값을 입력하세요."
                except ValueError:
                    msg = "취소됨"
            elif key in STEP_PRESETS:
                step_mm = STEP_PRESETS[key]
                msg = f"이동 간격을 {step_mm:.2f}mm로 변경"
            elif key in ("+", "="):
                step_mm = min(50.0, round(step_mm * 2.0, 2))
                msg = f"이동 간격 2배 -> {step_mm:.2f}mm"
            elif key == "-":
                step_mm = max(0.1, round(step_mm / 2.0, 2))
                msg = f"이동 간격 절반 -> {step_mm:.2f}mm"
            elif key == "j":
                raw = prompt_line(old_attrs, fd, "원하는 이동 간격(mm, 0.1~50)")
                try:
                    val = float(raw)
                    if 0.1 <= val <= 50.0:
                        step_mm = round(val, 2)
                        msg = f"이동 간격 직접 설정 -> {step_mm:.2f}mm"
                    else:
                        msg = "오류: 0.1 ~ 50.0 사이 값을 입력하세요."
                except ValueError:
                    msg = "취소됨"
            elif key == "k":
                raw = prompt_line(old_attrs, fd, "이동할 local X Y Z (공백 구분, 예: 195 -70 30)")
                parts = raw.split()
                if len(parts) == 3:
                    try:
                        move_target = (float(parts[0]), float(parts[1]), float(parts[2]))
                        msg = f"직접 이동 -> ({move_target[0]:.1f}, {move_target[1]:.1f}, {move_target[2]:.1f})"
                    except ValueError:
                        msg = "오류: 숫자를 입력하세요."
                else:
                    msg = "취소됨"
            elif key == "v":
                suck_on = not suck_on
                idx = int(dev.suck(suck_on))
                wait_queue(dev, idx, timeout_s=3.0)
                msg = f"석션 {'ON' if suck_on else 'OFF'}"
            elif key == "l":
                dev.clear_alarms()
                dev._set_queued_cmd_start_exec()
                msg = "알람 해제 완료"
            elif key == "h":
                msg = "홈(home) 이동 중... (약 40초 소요)"
                render_screen(pose, step_mm, suck_on, table_h, teach_data, teach_path, msg, args.dry_run)
                idx = int(dev.home())
                ok = wait_queue(dev, idx, timeout_s=60.0)
                msg = "홈 완료!" if ok else "홈 대기 시간 초과 (현재 위치 확인)"
            elif key == "p":
                msg = "좌표 새로고침 완료"
            elif key in ("z", "x", "c"):
                target_name = {"z": "SLOT_A", "x": "SLOT_B", "c": "TB3_DOCK"}[key]
                w_xyz = [round(x, 2), round(y, 2), round(z + table_h, 2)]
                if target_name in ("SLOT_A", "SLOT_B"):
                    teach_data["slots_mm"][target_name] = w_xyz
                else:
                    teach_data["tb3_dock_mm"] = w_xyz
                save_teach_yaml(teach_path, teach_data)
                msg = f"{target_name} 저장 완료! local=({x:.2f}, {y:.2f}, {z:.2f}) / world_Z={w_xyz[2]:.2f}"
            else:
                continue

            if move_target is not None:
                tx, ty, tz = move_target
                reach = math.hypot(tx, ty)
                if tz < MIN_LOCAL_Z_MM or tz > MAX_LOCAL_Z_MM:
                    msg = f"[차단] Z={tz:.1f}mm 안전 범위({MIN_LOCAL_Z_MM}~{MAX_LOCAL_Z_MM}mm) 초과"
                elif reach < MIN_REACH_MM or reach > MAX_REACH_MM:
                    msg = f"[차단] 반경 {reach:.1f}mm 작업 범위({MIN_REACH_MM}~{MAX_REACH_MM}mm) 초과"
                else:
                    idx = int(dev.move_to(tx, ty, tz, target_r, wait=False))
                    ok = wait_queue(dev, idx, timeout_s=10.0)
                    if not ok:
                        msg += " (응답 지연 - 리밋/알람 확인)"
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_attrs)
        if suck_on:
            try:
                dev.suck(False)
            except Exception:
                pass
        dev.close()
        print("\n석션 OFF 및 안전 종료 완료.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
