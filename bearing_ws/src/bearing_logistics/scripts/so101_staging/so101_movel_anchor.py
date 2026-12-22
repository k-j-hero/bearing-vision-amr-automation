#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SO-101 MoveL (Cartesian XYZ) Micro-Jog & 12-Pocket Auto-Recalibration Tool.

Standalone in ~/so101_staging/20261222/ (uses local so101_new_calib.urdf + my_follower_arm.json).
Workflow:
  1. [B] Pick bearing from conveyor & hover safely above SLOT_A_P0 (+25mm).
  2. Fine-jog in Cartesian mm (W/S=X, A/D=Y, R/F=Z, 1~5=0.5~10mm step).
     Every keypress solves 5-DOF URDF IK (vertical tip Z, ±X jaw aligned) -> smooth MoveL!
  3. [O] Save exact current (X,Y,Z) as SLOT_A_P0 anchor and REBUILD ALL 12 POCKETS
         (SLOT_A_P0..P5, SLOT_B_P0..P5 + APPROACH +35mm) into so101_12pockets_ik.json!
  4. [N] Test-hover any pocket (SLOT_A_P0..P5 / SLOT_B_P0..P5) immediately!
  5. [G] Gripper open/close   [E] Emergency torque OFF   [Q] Quit.
"""

from __future__ import annotations

import json
import math
import os
import select
import struct
import sys
import termios
import time
import tty
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from so101_jog_teach import (
    ADDR_GOAL_POS,
    JOINTS,
    STSBus,
    load_calib,
)

URDF_PATH = os.path.join(HERE, "so101_new_calib.urdf")
CALIB_PATH = os.path.join(HERE, "my_follower_arm.json")
IK_JSON_PATH = os.path.join(HERE, "so101_12pockets_ik.json")
TEACH_JSON_PATH = os.path.join(HERE, "so101_teach.json")

NAMES5 = JOINTS[:5]
CHAIN = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper_frame_joint"]
STEP_MM_PRESETS = [0.5, 1.0, 2.0, 5.0, 10.0]
SAFE_SPEED = 240
SAFE_ACC = 25


def rpy_to_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def tf(xyz, rpy) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rpy_to_mat(*rpy)
    T[:3, 3] = xyz
    return T


def rot_z(q: float) -> np.ndarray:
    c, s = math.cos(q), math.sin(q)
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    return T


class SO101Kinematics:
    def __init__(self, urdf_path: str, calib_path: str) -> None:
        root = ET.parse(urdf_path).getroot()
        self.joints = {
            j.attrib["name"]: (
                [float(x) for x in j.find("origin").attrib.get("xyz", "0 0 0").split()],
                [float(x) for x in j.find("origin").attrib.get("rpy", "0 0 0").split()],
            )
            for j in root.findall("joint")
        }
        cal = json.load(open(calib_path, encoding="utf-8"))
        self.mids = [2048.0 for _ in NAMES5]  # True STS3215/LeRobot EEPROM zero (fixes elbow -7.2° curve!)
        self.lim_t = [(cal[n]["range_min"], cal[n]["range_max"]) for n in NAMES5]
        self.lim_q = [
            ((lo - m) * 2.0 * math.pi / 4096.0, (hi - m) * 2.0 * math.pi / 4096.0)
            for (lo, hi), m in zip(self.lim_t, self.mids)
        ]

    def fk(self, q5) -> np.ndarray:
        T = np.eye(4)
        for i, nm in enumerate(CHAIN):
            T = T @ tf(*self.joints[nm])
            if i < 5:
                T = T @ rot_z(float(q5[i]))
        return T

    def ticks_to_q(self, ticks5) -> np.ndarray:
        return np.array([(tk - m) * 2.0 * math.pi / 4096.0 for tk, m in zip(ticks5, self.mids)], dtype=float)

    def q_to_ticks(self, q5) -> list[int]:
        return [int(round(float(qi) * 4096.0 / (2.0 * math.pi) + m)) for qi, m in zip(q5, self.mids)]

    def solve_ik(
        self,
        tgt_pos_m: np.ndarray,
        q_init: np.ndarray,
        jaw_yaw_deg: float = 0.0,
    ) -> tuple[np.ndarray, float, float]:
        q = np.array(q_init, dtype=float).copy()
        tip_z = np.array([0.0, 0.0, -1.0])
        yr = math.radians(jaw_yaw_deg)
        jaw_x = np.array([-math.cos(yr), -math.sin(yr), 0.0])
        eps = 1e-5
        for _ in range(300):
            T = self.fk(q)
            p = T[:3, 3]
            zax = T[:3, 2]
            xax = T[:3, 0]
            ep = tgt_pos_m - p
            ez = tip_z - zax
            ex = jaw_x - xax
            if np.linalg.norm(ep) < 2e-5 and np.linalg.norm(ez) < 0.002 and np.linalg.norm(ex) < 0.005:
                break
            J = np.zeros((9, 5))
            for k in range(5):
                q2 = q.copy()
                q2[k] += eps
                T2 = self.fk(q2)
                J[:3, k] = (T2[:3, 3] - p) / eps
                J[3:6, k] = 0.08 * (T2[:3, 2] - zax) / eps
                J[6:9, k] = 0.04 * (T2[:3, 0] - xax) / eps
            err = np.concatenate([ep, 0.08 * ez, 0.04 * ex])
            dq = np.clip(np.linalg.solve(J.T @ J + 5e-4 * np.eye(5), J.T @ err), -0.2, 0.2)
            for k in range(5):
                q[k] = np.clip(q[k] + dq[k], self.lim_q[k][0], self.lim_q[k][1])
        T = self.fk(q)
        err_mm = float(np.linalg.norm(tgt_pos_m - T[:3, 3]) * 1000.0)
        tilt_deg = math.degrees(math.acos(np.clip(float(np.dot(T[:3, 2], tip_z)), -1.0, 1.0)))
        return q, err_mm, tilt_deg


def read_key(timeout: float = 0.15) -> str | None:
    fd = sys.stdin.fileno()
    r, _, _ = select.select([fd], [], [], timeout)
    if not r:
        return None
    ch = os.read(fd, 1)
    if not ch:
        return None
    if ch == b"\x1b":
        r2, _, _ = select.select([fd], [], [], 0.02)
        if not r2:
            return "ESC"
        seq = os.read(fd, 2)
        return {"[A": "UP", "[B": "DOWN", "[C": "RIGHT", "[D": "LEFT"}.get(seq.decode("ascii", "ignore"), "ESC")
    return ch.decode("utf-8", errors="ignore")


def prompt_line(old_settings, msg: str) -> str:
    fd = sys.stdin.fileno()
    termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    try:
        return input("\n" + msg).strip()
    finally:
        tty.setraw(fd)


def load_tray_frame(data: dict) -> dict | None:
    tf_meta = data.get("meta", {}).get("tray_frame")
    if not tf_meta:
        return None
    ex = np.array(tf_meta["ex_mm_per_cad"], dtype=float)
    ey = np.array(tf_meta["ey_mm_per_cad"], dtype=float)
    origin_mm = np.array(tf_meta.get("origin_mm", data["meta"]["anchor_base_link_mm"]), dtype=float)
    return {
        "origin_mm": origin_mm,
        "ex": ex,
        "ey": ey,
        "ux": ex / np.linalg.norm(ex),
        "uy_plus": -ey / np.linalg.norm(ey),  # +Y = toward conveyor (SLOT_A side), -Y = toward SLOT_B
        "yaw_deg": float(tf_meta.get("yaw_deg", math.degrees(math.atan2(ex[1], ex[0])))),
        "scale_x": float(tf_meta.get("scale_x", np.linalg.norm(ex))),
        "scale_y": float(tf_meta.get("scale_y", np.linalg.norm(ey))),
    }


def base_to_tray_mm(p_base_m: np.ndarray, tframe: dict) -> np.ndarray:
    d_mm = p_base_m * 1000.0 - tframe["origin_mm"]
    return np.array([float(np.dot(d_mm, tframe["ux"])), float(np.dot(d_mm, tframe["uy_plus"])), float(d_mm[2])])


def rebuild_12_pockets(kin: SO101Kinematics, data: dict, p_anchor_m: np.ndarray, q_anchor: np.ndarray, jaw_yaw_deg: float) -> tuple[int, float]:
    g_close = int(data["meta"]["grip_close"])
    dz_app = float(data["meta"].get("approach_dz_mm", 25.0)) / 1000.0
    tframe = load_tray_frame(data)
    if tframe is not None:
        ex_m = tframe["ex"] / 1000.0
        ey_m = tframe["ey"] / 1000.0
    else:
        ex_m = np.array([0.001, 0.0, 0.0])
        ey_m = np.array([0.0, -0.001, 0.0])
    max_err = 0.0
    cnt = 0
    for slot_name, slot_cad_y in (("SLOT_A", 0.0), ("SLOT_B", 140.0)):
        for r_idx, row_cad_y in enumerate((0.0, 54.0)):
            for c_idx, col_cad_x in enumerate((0.0, 35.0, 70.0)):
                p_idx = r_idx * 3 + c_idx
                tgt_pl = p_anchor_m + col_cad_x * ex_m + (slot_cad_y + row_cad_y) * ey_m
                tgt_ap = tgt_pl + np.array([0.0, 0.0, dz_app])
                q_pl, e_pl, _ = kin.solve_ik(tgt_pl, q_anchor, jaw_yaw_deg)
                q_ap, e_ap, _ = kin.solve_ik(tgt_ap, q_pl, jaw_yaw_deg)
                data["poses"][f"{slot_name}_P{p_idx}_PLACE"] = kin.q_to_ticks(q_pl) + [g_close]
                data["poses"][f"{slot_name}_P{p_idx}_APPROACH"] = kin.q_to_ticks(q_ap) + [g_close]
                max_err = max(max_err, e_pl, e_ap)
                cnt += 1
    data["meta"]["anchor_base_link_mm"] = [round(float(v * 1000.0), 2) for v in p_anchor_m]
    if "tray_frame" in data["meta"]:
        data["meta"]["tray_frame"]["origin_mm"] = [round(float(v * 1000.0), 3) for v in p_anchor_m]
    data["meta"]["jaw_yaw_deg"] = round(jaw_yaw_deg, 1)
    data["meta"]["max_ik_err_mm"] = round(max_err, 3)
    with open(IK_JSON_PATH, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
        f.write("\n")
    return cnt, max_err


def main() -> int:
    if "--check" in sys.argv:
        kin = SO101Kinematics(URDF_PATH, CALIB_PATH)
        data = json.load(open(IK_JSON_PATH, encoding="utf-8"))
        tframe = load_tray_frame(data)
        for pk in ("SLOT_A_P0", "SLOT_A_P2", "SLOT_A_P3", "SLOT_B_P3"):
            tk = data["poses"][f"{pk}_PLACE"][:5]
            T = kin.fk(kin.ticks_to_q(tk))
            p = T[:3, 3] * 1000.0
            print(f"CHECK OK: {pk}_PLACE FK = ({p[0]:+6.1f}, {p[1]:+6.1f}, {p[2]:+5.1f}) mm | roll-pan={tk[4]-tk[0]:+d}tk | tip_z={T[2,2]:+.4f}")
        if tframe is not None:
            print(f"TRAY_FRAME: yaw={tframe['yaw_deg']:+.2f}° scale=({tframe['scale_x']:.4f}, {tframe['scale_y']:.4f}) ux={np.round(tframe['ux'],4)} uy+={np.round(tframe['uy_plus'],4)}")
        return 0

    ids, limits = load_calib(CALIB_PATH)
    kin = SO101Kinematics(URDF_PATH, CALIB_PATH)
    data = json.load(open(IK_JSON_PATH, encoding="utf-8"))
    teach = json.load(open(TEACH_JSON_PATH, encoding="utf-8")) if os.path.isfile(TEACH_JSON_PATH) else {"poses": {}, "meta": {}}
    tframe = load_tray_frame(data)
    frame_mode = "TRAY" if tframe is not None else "BASE"
    g_open = int(data["meta"]["grip_open"])
    g_close = int(data["meta"]["grip_close"])

    bus = STSBus("/dev/so101")
    torque_on = False
    holding_grip = g_open
    jaw_yaw_deg = float(data["meta"].get("jaw_yaw_deg", 0.0))
    step_idx = 2  # 2.0 mm default
    speed = SAFE_SPEED
    status = "READY — [B] 베어링 집고 SLOT_A_P0 위 호버 | [H] 바로 SLOT_A_P0 위 호버"

    # Initialize virtual MoveL target from current arm reading
    cur_pos = [bus.read_pos(sid) for sid in ids]
    if any(p is None for p in cur_pos):
        print("ERROR: failed reading servos")
        bus.close()
        return 2
    q_cur = kin.ticks_to_q(cur_pos[:5])
    p_tgt = kin.fk(q_cur)[:3, 3].copy()

    def sync_write_timed(targets6: list[int], speeds6: list[int]) -> None:
        # STS3215 SyncWrite (addr=42, 6 bytes/servo: pos(2), time=0(2), speed(2))
        # Proportional per-joint speeds make ALL 6 joints finish at the EXACT same ms!
        params = bytearray([ADDR_GOAL_POS, 6])
        for sid, t, sp in zip(ids, targets6, speeds6):
            params.append(sid)
            params.extend(struct.pack("<HHH", int(t), 0, max(20, min(800, int(sp)))))
        body = bytes([0xFE, len(params) + 2, 0x83]) + bytes(params)
        pkt = b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])
        os.write(bus.fd, pkt)

    def send_movel(new_p: np.ndarray, new_jaw_deg: float, grip_tick: int, wait_s: float = 0.0) -> bool:
        nonlocal q_cur, p_tgt, jaw_yaw_deg, torque_on, status
        p_start = p_tgt.copy()
        dist_m = float(np.linalg.norm(new_p - p_start))
        n_seg = max(1, int(math.ceil(dist_m / 0.002)))  # 2.0mm Cartesian linear sub-steps
        q_end, err_end, tilt_end = kin.solve_ik(new_p, q_cur, new_jaw_deg)
        if err_end > 3.0:
            status = f"LIMIT: 도달 불가 (err={err_end:.1f}mm)"
            return False
        bus.set_safe_limits(ids, speed=speed, acc=SAFE_ACC)
        bus.set_torque(ids, True)
        q_step = q_cur.copy()
        prev_tk = kin.q_to_ticks(q_cur) + [int(grip_tick)]
        for s_idx in range(1, n_seg + 1):
            frac = s_idx / n_seg
            p_i = p_start + (new_p - p_start) * frac
            j_i = jaw_yaw_deg + (new_jaw_deg - jaw_yaw_deg) * frac
            q_step, _, _ = kin.solve_ik(p_i, q_step, j_i)
            tk = kin.q_to_ticks(q_step) + [int(grip_tick)]
            tk = [max(lo, min(hi, t)) for t, (lo, hi) in zip(tk, limits)]
            deltas = [abs(a - b) for a, b in zip(tk[:5], prev_tk[:5])] + [0]
            max_d = max(1, max(deltas))
            # Scale each joint speed strictly proportional to its delta so all finish together!
            spds = [max(25, int(round(speed * d / max_d))) if d > 0 else speed for d in deltas]
            sync_write_timed(tk, spds)
            # Wait proportional to actual travel time at `speed` ticks/s so servo never lags behind!
            step_wait = max(0.035, min(0.25, max_d / max(60.0, float(speed))))
            time.sleep(step_wait)
            prev_tk = tk
        if wait_s > 0:
            time.sleep(wait_s)
        # Check real encoder tracking error (reveals gravity sag if > 15 ticks!)
        actual = [bus.read_pos(sid) for sid in ids[:5]]
        lag = max((abs(a - t) for a, t in zip(actual, prev_tk[:5]) if a is not None), default=0)
        q_cur = q_step
        p_tgt = kin.fk(q_step)[:3, 3].copy()
        jaw_yaw_deg = new_jaw_deg
        torque_on = True
        status = f"MoveL {n_seg}seg (sync-speed, IK={err_end:.2f}mm, tilt={tilt_end:.1f}°, lag={lag}tk)"
        return True

    def pick_and_hover(hover_dz_m: float = 0.025) -> None:
        nonlocal holding_grip, q_cur, p_tgt, torque_on, status
        p = data["poses"]
        def wg(pose, g): out = list(pose); out[5] = int(g); return out
        seq = [
            ("TRANSIT_HIGH (open)",  wg(p["TRANSIT_HIGH"], g_open)),
            ("CONV_APPROACH (open)", wg(p["CONV_APPROACH"], g_open)),
            ("CONV_PICK (open)",     wg(p["CONV_PICK"], g_open)),
            ("GRIP_CLOSE",           wg(p["CONV_PICK"], g_close)),
            ("CONV_LIFT (hold)",     wg(p["CONV_APPROACH"], g_close)),
            ("TRANSIT_HIGH (hold)",  wg(p["TRANSIT_HIGH"], g_close)),
        ]
        torque_on = True
        for lbl, tgt in seq:
            ok = bus.move_all_smooth(ids, tgt, limits, speed=speed, acc=SAFE_ACC, timeout_s=8.0, check_gripper=(tgt[5] != g_close))
            if not ok:
                status = f"ABORT at {lbl}"
                return
            time.sleep(0.55 if lbl == "GRIP_CLOSE" else 0.15)
        holding_grip = g_close
        # Hover directly above SLOT_A_P0 (+hover_dz_m) using exact MoveL!
        q_a0 = kin.ticks_to_q(p["SLOT_A_P0_PLACE"][:5])
        p_a0 = kin.fk(q_a0)[:3, 3]
        q_cur = kin.ticks_to_q(p["TRANSIT_HIGH"][:5])
        p_hover = p_a0 + np.array([0.0, 0.0, hover_dz_m])
        q_h, _, _ = kin.solve_ik(p_hover, q_a0, jaw_yaw_deg)
        ok = bus.move_all_smooth(ids, kin.q_to_ticks(q_h) + [g_close], limits, speed=speed, acc=SAFE_ACC, timeout_s=8.0, check_gripper=False)
        q_cur = q_h
        p_tgt = kin.fk(q_h)[:3, 3].copy()
        status = f"SLOT_A_P0 +{hover_dz_m*1000:.0f}mm 호버 중! ({'OK' if ok else 'TIMEOUT'}) — 이제 미세조그!"

    def hover_pocket(pk: str, dz_m: float = 0.025) -> None:
        nonlocal q_cur, p_tgt, torque_on, status
        key = f"{pk}_PLACE"
        if key not in data["poses"]:
            status = f"없는 포켓: {pk}"
            return
        q_pk = kin.ticks_to_q(data["poses"][key][:5])
        p_pk = kin.fk(q_pk)[:3, 3]
        q_h, _, _ = kin.solve_ik(p_pk + np.array([0.0, 0.0, dz_m]), q_pk, jaw_yaw_deg)
        ok = bus.move_all_smooth(ids, data["poses"][f"{pk}_APPROACH"][:5] + [holding_grip], limits, speed=speed, acc=SAFE_ACC, timeout_s=8.0, check_gripper=(holding_grip != g_close))
        ok2 = bus.move_all_smooth(ids, kin.q_to_ticks(q_h) + [holding_grip], limits, speed=speed, acc=SAFE_ACC, timeout_s=8.0, check_gripper=(holding_grip != g_close))
        q_cur = q_h
        p_tgt = kin.fk(q_h)[:3, 3].copy()
        torque_on = True
        status = f"{pk} +{dz_m*1000:.0f}mm 호버 ({'OK' if (ok and ok2) else 'TIMEOUT'})"

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    def axis_vec(axis: str) -> np.ndarray:
        if frame_mode == "TRAY" and tframe is not None:
            if axis == "X":
                return tframe["ux"]
            if axis == "Y":
                return tframe["uy_plus"]
        return {"X": np.array([1.0, 0.0, 0.0]), "Y": np.array([0.0, 1.0, 0.0]), "Z": np.array([0.0, 0.0, 1.0])}[axis]

    def render() -> None:
        tq = "\033[92mON\033[0m" if torque_on else "\033[93mOFF\033[0m"
        gs = "CLOSED(잡음)" if holding_grip == g_close else "OPEN(열림)"
        fm = f"TRAY ({tframe['yaw_deg']:+.2f}°+경사보정)" if (frame_mode == "TRAY" and tframe is not None) else "BASE (로봇 base_link)"
        tray_line = ""
        if tframe is not None:
            pt = base_to_tray_mm(p_tgt, tframe)
            tray_line = f" | tray(P0기준): ({pt[0]:+6.1f}, {pt[1]:+6.1f}, dZ={pt[2]:+5.1f})"
        lines = [
            f"\033[2J\033[H=== SO-101 MoveL 정밀 조그 & 12포켓 자동 보정 [축: {fm}] ===",
            f"토크: {tq}  |  그리퍼: {gs} ({holding_grip})  |  MoveL 간격: ±{STEP_MM_PRESETS[step_idx]:.1f} mm  |  속도: {speed}",
            f"현재 MoveL 목표:  X = {p_tgt[0]*1000:+7.2f} mm  |  Y = {p_tgt[1]*1000:+7.2f} mm  |  Z = {p_tgt[2]*1000:+7.2f} mm  |  jaw = {jaw_yaw_deg:+.1f}°{tray_line}",
            f"현재 tick      : {kin.q_to_ticks(q_cur) + [holding_grip]}",
            f"저장된 포즈({len(teach['poses']):2d}): {', '.join(teach['poses'].keys()) or '(없음)'}",
            f"메시지         : {status}",
            "-------------------------------------------------------------------------",
            "[B] 베어링 집고 SLOT_A_P0 위(+25mm) 호버    [H] 바로 SLOT_A_P0 위(+25mm)",
            "[W/↑] +X (멀리)   [S/↓] -X (SO-101쪽)   [A/←] +Y (컨베이어쪽)   [D/→] -Y (SLOT_B쪽)",
            "[R] +Z (위로)     [F] -Z (아래로)       [Z/X] jaw ±5°   [C] 축 전환(TRAY↔BASE)",
            "[1]0.5mm  [2]1mm  [3]2mm  [4]5mm  [5]10mm   [V] 속도(150/240/400)",
            "[G] 그리퍼 열기/닫기    [O] 현재 XYZ를 SLOT_A_P0로 저장 -> 12포켓 전체 재계산!",
            "[P] 현재 자세 이름저장(so101_teach.json)  [M] 저장자세 이동  [T] 토크 ON/OFF",
            "[N] 원하는 포켓(+25mm) 확인 이동          [E] 비상 토크 OFF   [Q] 종료",
        ]
        sys.stdout.write("\r\n".join(lines) + "\r\n")
        sys.stdout.flush()

    try:
        tty.setraw(fd)
        while True:
            render()
            k = read_key(0.2)
            if k is None:
                continue
            step_m = STEP_MM_PRESETS[step_idx] / 1000.0
            if k in ("q", "Q", "\x03"):
                break
            elif k in ("e", "E"):
                bus.set_torque(ids, False)
                torque_on = False
                status = "EMERGENCY TORQUE OFF!"
            elif k in ("b", "B"):
                pick_and_hover(0.025)
            elif k in ("h", "H"):
                hover_pocket("SLOT_A_P0", 0.025)
            elif k in "12345":
                step_idx = int(k) - 1
                status = f"MoveL 간격 -> ±{STEP_MM_PRESETS[step_idx]:.1f} mm"
            elif k in ("v", "V"):
                speed = {150: 240, 240: 400, 400: 150}.get(speed, 240)
                status = f"속도 -> {speed}"
            elif k in ("c", "C"):
                if tframe is not None:
                    frame_mode = "BASE" if frame_mode == "TRAY" else "TRAY"
                    status = f"MoveL 축 전환 -> {frame_mode}"
                else:
                    status = "tray_frame 메타 없음 (BASE 고정)"
            elif k in ("w", "W", "UP"):
                send_movel(p_tgt + axis_vec("X") * step_m, jaw_yaw_deg, holding_grip)
            elif k in ("s", "S", "DOWN"):
                send_movel(p_tgt - axis_vec("X") * step_m, jaw_yaw_deg, holding_grip)
            elif k in ("a", "A", "LEFT"):
                send_movel(p_tgt + axis_vec("Y") * step_m, jaw_yaw_deg, holding_grip)
            elif k in ("d", "D", "RIGHT"):
                send_movel(p_tgt - axis_vec("Y") * step_m, jaw_yaw_deg, holding_grip)
            elif k in ("r", "R"):
                send_movel(p_tgt + np.array([0.0, 0.0, +step_m]), jaw_yaw_deg, holding_grip)
            elif k in ("f", "F"):
                send_movel(p_tgt + np.array([0.0, 0.0, -step_m]), jaw_yaw_deg, holding_grip)
            elif k in ("z", "Z"):
                send_movel(p_tgt, jaw_yaw_deg - 5.0, holding_grip)
            elif k in ("x", "X"):
                send_movel(p_tgt, jaw_yaw_deg + 5.0, holding_grip)
            elif k in ("g", "G"):
                holding_grip = g_open if holding_grip == g_close else g_close
                bus.set_safe_limits(ids, speed=speed, acc=SAFE_ACC)
                bus.set_torque(ids, True)
                bus.write_reg(ids[5], ADDR_GOAL_POS, struct.pack("<H", holding_grip))
                torque_on = True
                status = f"그리퍼 -> {'OPEN' if holding_grip == g_open else 'CLOSE'} ({holding_grip})"
            elif k in ("o", "O"):
                cnt, max_e = rebuild_12_pockets(kin, data, p_tgt, q_cur, jaw_yaw_deg)
                tframe = load_tray_frame(data)
                status = f"저장 완료! SLOT_A_P0=({p_tgt[0]*1000:+.1f},{p_tgt[1]*1000:+.1f},{p_tgt[2]*1000:+.1f}) -> {cnt}포켓 재계산 (max err={max_e:.2f}mm)"
            elif k in ("p", "P"):
                raw = prompt_line(old_settings, "저장 이름 입력 (예: A0_PLACE, A0_HOVER, A2_PLACE ...): ")
                name = raw.upper()
                if name:
                    real_pos = [bus.read_pos(sid) for sid in ids]
                    if all(v is not None for v in real_pos):
                        teach["poses"][name] = [int(v) for v in real_pos]
                        with open(TEACH_JSON_PATH, "w", encoding="utf-8") as tf_:
                            json.dump(teach, tf_, indent=2, ensure_ascii=False)
                            tf_.write("\n")
                        status = f"저장됨: {name} = {teach['poses'][name]}  (XYZ={p_tgt[0]*1000:+.1f},{p_tgt[1]*1000:+.1f},{p_tgt[2]*1000:+.1f}mm)"
                    else:
                        status = "ERR: 서보 읽기 실패로 저장 취소"
            elif k in ("m", "M"):
                names = list(teach["poses"].keys())
                if not names:
                    status = "저장된 포즈가 없습니다."
                else:
                    menu = "  ".join(f"{i+1}:{nm}" for i, nm in enumerate(names))
                    raw = prompt_line(old_settings, f"이동할 포즈 ({menu}): ")
                    name = names[int(raw) - 1] if raw.isdigit() and 1 <= int(raw) <= len(names) else raw.upper()
                    if name in teach["poses"]:
                        tgt_tk = teach["poses"][name]
                        ok = bus.move_all_smooth(ids, tgt_tk, limits, speed=speed, acc=SAFE_ACC, timeout_s=8.0, check_gripper=(holding_grip != g_close))
                        q_cur = kin.ticks_to_q(tgt_tk[:5])
                        p_tgt = kin.fk(q_cur)[:3, 3].copy()
                        torque_on = True
                        status = f"이동 완료 -> {name} ({'OK' if ok else 'TIMEOUT'})"
                    else:
                        status = f"없는 포즈: {name}"
            elif k in ("t", "T"):
                if not torque_on:
                    cur_now = [bus.read_pos(sid) for sid in ids]
                    if all(v is not None for v in cur_now):
                        bus.set_safe_limits(ids, speed=speed, acc=SAFE_ACC)
                        for sid, v in zip(ids, cur_now):
                            bus.write_reg(sid, ADDR_GOAL_POS, struct.pack("<H", v))
                        bus.set_torque(ids, True)
                        q_cur = kin.ticks_to_q(cur_now[:5])
                        p_tgt = kin.fk(q_cur)[:3, 3].copy()
                        torque_on = True
                        status = "TORQUE ON (현재 위치에서 MoveL 재동기화!)"
                else:
                    bus.set_torque(ids, False)
                    torque_on = False
                    status = "TORQUE OFF (프리드라이브)"
            elif k in ("n", "N"):
                pk = prompt_line(old_settings, "확인 이동할 포켓 (예: SLOT_A_P1, SLOT_B_P0): ").upper()
                if pk:
                    hover_pocket(pk, 0.025)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        bus.set_torque(ids, False)
        bus.close()
        print("\nSO-101 토크 OFF & 시리얼 해제 완료.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
