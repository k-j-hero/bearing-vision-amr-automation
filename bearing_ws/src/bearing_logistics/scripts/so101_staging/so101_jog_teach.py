#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Interactive SO-101 Freedrive + Single-Key Jog & Teach Tool (Pure stdlib, zero deps).

Works directly on /dev/so101 (Feetech STS3215 @ 1Mbps) with exact limits loaded from
my_follower_arm.json. Safety-first:
  - Starts with TORQUE OFF (freedrive).
  - Always writes safe Goal_Speed=300 and Acceleration=25 before ANY move.
  - Strictly clamps every goal inside [range_min, range_max].
  - 'E' instantly disables torque on all 6 servos.

Usage:
  python3 ~/so101_staging/20261222/so101_jog_teach.py          # Interactive UI
  python3 ~/so101_staging/20261222/so101_jog_teach.py --check  # Read-only status check
"""

from __future__ import annotations

import argparse
import json
import os
import select
import struct
import sys
import termios
import time
import tty

PORT_DEFAULT = "/dev/so101"
HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_DEFAULT = os.path.join(HERE, "my_follower_arm.json")
TEACH_DEFAULT = os.path.join(HERE, "so101_teach.json")

JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]

SAFE_SPEED = 300   # ~26 deg/s (low speed!)
SAFE_ACC = 25      # gentle ramp
STEP_PRESETS = [5, 15, 30, 60, 120]  # ticks (120 ticks ≈ 10.5 deg)

# STS3215 control table addresses
ADDR_TORQUE_ENABLE = 40
ADDR_ACC = 41
ADDR_GOAL_POS = 42
ADDR_GOAL_SPEED = 46
ADDR_PRESENT_POS = 56
ADDR_PRESENT_VOLT = 62
ADDR_PRESENT_TEMP = 63

QUICK_NAMES = [
    "HOME",
    "CONV_APPROACH",
    "CONV_PICK",
    "SLOT_A_APPROACH",
    "SLOT_A_PLACE",
    "SLOT_B_APPROACH",
    "SLOT_B_PLACE",
    "NG_APPROACH",
    "NG_ZONE",
    "GRIP_OPEN",
    "GRIP_CLOSE",
]


class STSBus:
    def __init__(self, port: str = PORT_DEFAULT) -> None:
        self.port = port
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B1000000
        attrs[5] = termios.B1000000
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    @staticmethod
    def _pkt(sid: int, instr: int, params: bytes = b"") -> bytes:
        body = bytes([sid, len(params) + 2, instr]) + params
        return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])

    def _xfer(self, p: bytes, expect_reply: bool = True, timeout: float = 0.05) -> bytes:
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, p)
        if not expect_reply:
            return b""
        buf = b""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            r, _, _ = select.select([self.fd], [], [], 0.008)
            if r:
                chunk = os.read(self.fd, 64)
                if chunk:
                    buf += chunk
                    i = buf.find(b"\xff\xff")
                    if i >= 0 and len(buf) >= i + 4 and len(buf) >= i + 4 + buf[i + 3]:
                        break
        return buf

    def read_reg(self, sid: int, addr: int, count: int) -> bytes | None:
        resp = self._xfer(self._pkt(sid, 0x02, bytes([addr, count])), timeout=0.05)
        i = resp.find(b"\xff\xff")
        if i < 0 or len(resp) < i + 5 + count:
            return None
        r = resp[i:]
        ln = r[3]
        if len(r) < 4 + ln:
            return None
        if ((~sum(r[2 : 3 + ln])) & 0xFF) != r[3 + ln]:
            return None
        return r[5 : 5 + count]

    def write_reg(self, sid: int, addr: int, data: bytes) -> None:
        # Ignore status reply timeout harmlessly (broadcast/status-return-level safe)
        self._xfer(self._pkt(sid, 0x03, bytes([addr]) + data), expect_reply=True, timeout=0.03)

    def read_pos(self, sid: int) -> int | None:
        b = self.read_reg(sid, ADDR_PRESENT_POS, 2)
        return struct.unpack("<H", b)[0] if b else None

    def read_all(self, ids: list[int]) -> tuple[list[int | None], list[float | None], list[int | None]]:
        pos, volts, temps = [], [], []
        for sid in ids:
            pos.append(self.read_pos(sid))
            vb = self.read_reg(sid, ADDR_PRESENT_VOLT, 1)
            tb = self.read_reg(sid, ADDR_PRESENT_TEMP, 1)
            volts.append(vb[0] / 10.0 if vb else None)
            temps.append(tb[0] if tb else None)
        return pos, volts, temps

    def set_torque(self, ids: list[int], on: bool) -> None:
        val = b"\x01" if on else b"\x00"
        for sid in ids:
            self.write_reg(sid, ADDR_TORQUE_ENABLE, val)

    def set_safe_limits(self, ids: list[int], speed: int = SAFE_SPEED, acc: int = SAFE_ACC) -> None:
        spd_b = struct.pack("<H", max(20, min(800, int(speed))))
        acc_b = bytes([max(5, min(60, int(acc)))])
        for sid in ids:
            self.write_reg(sid, ADDR_ACC, acc_b)
            self.write_reg(sid, ADDR_GOAL_SPEED, spd_b)

    def move_one(self, sid: int, tick: int, speed: int = SAFE_SPEED, acc: int = SAFE_ACC) -> None:
        self.write_reg(sid, ADDR_ACC, bytes([max(5, min(60, int(acc)))]))
        self.write_reg(sid, ADDR_GOAL_SPEED, struct.pack("<H", max(20, min(800, int(speed)))))
        self.write_reg(sid, ADDR_TORQUE_ENABLE, b"\x01")
        self.write_reg(sid, ADDR_GOAL_POS, struct.pack("<H", int(tick)))

    def move_all_smooth(self, ids: list[int], targets: list[int], limits: list[tuple[int, int]], speed: int = SAFE_SPEED, acc: int = SAFE_ACC, timeout_s: float = 6.0, check_gripper: bool = True) -> bool:
        clamped = [max(lo, min(hi, int(t))) for t, (lo, hi) in zip(targets, limits)]
        self.set_safe_limits(ids, speed=speed, acc=acc)
        self.set_torque(ids, True)
        for sid, tgt in zip(ids, clamped):
            self.write_reg(sid, ADDR_GOAL_POS, struct.pack("<H", tgt))
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            cur = [self.read_pos(sid) for sid in ids]
            pairs = list(zip(cur, clamped)) if check_gripper else list(zip(cur[:5], clamped[:5]))
            if all(c is not None and abs(c - tgt) <= 35 for c, tgt in pairs):
                return True
            time.sleep(0.08)
        return False

    def close(self) -> None:
        try:
            os.close(self.fd)
        except Exception:
            pass


def load_calib(path: str) -> tuple[list[int], list[tuple[int, int]]]:
    with open(path, "r", encoding="utf-8") as f:
        cal = json.load(f)
    ids = [int(cal[j]["id"]) for j in JOINTS]
    limits = [(int(cal[j]["range_min"]), int(cal[j]["range_max"])) for j in JOINTS]
    return ids, limits


def load_teach(path: str) -> dict:
    if os.path.isfile(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            pass
    return {"poses": {}, "meta": {"port": PORT_DEFAULT, "speed": SAFE_SPEED, "acc": SAFE_ACC}}


def save_teach(path: str, data: dict) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
        f.write("\n")


def read_key(timeout: float = 0.2) -> str | None:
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
        if seq == b"[A": return "UP"
        if seq == b"[B": return "DOWN"
        if seq == b"[C": return "RIGHT"
        if seq == b"[D": return "LEFT"
        return "ESC"
    return ch.decode("utf-8", errors="ignore")


def prompt_line(old_settings, msg: str) -> str:
    fd = sys.stdin.fileno()
    termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    try:
        return input("\n" + msg).strip()
    finally:
        tty.setraw(fd)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=PORT_DEFAULT)
    ap.add_argument("--calib", default=CALIB_DEFAULT)
    ap.add_argument("--teach", default=TEACH_DEFAULT)
    ap.add_argument("--check", action="store_true", help="Read-only status check and exit")
    args = ap.parse_args()

    ids, limits = load_calib(args.calib)
    teach = load_teach(args.teach)
    bus = STSBus(args.port)

    if args.check:
        try:
            pos, volts, temps = bus.read_all(ids)
            print(f"=== SO-101 READ-ONLY CHECK ({args.port}) ===")
            for j, sid, p, v, t, (lo, hi) in zip(JOINTS, ids, pos, volts, temps, limits):
                print(f"  ID={sid} {j:<14}: pos={p} [{lo}..{hi}]  V={v}V  T={t}C")
            return 0 if all(p is not None for p in pos) else 2
        finally:
            bus.close()

    # Interactive mode (starts with TORQUE OFF = freedrive!)
    bus.set_torque(ids, False)
    torque_on = False
    sel = 0
    step_idx = 2  # 30 ticks (~2.6 deg)
    speed = SAFE_SPEED
    status = "READY (TORQUE OFF - 손으로 자유롭게 움직이세요!)"
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    def render(cur_pos, volts, temps) -> None:
        tq_str = "\033[92mON (HOLD/JOG)\033[0m" if torque_on else "\033[93mOFF (FREEDRIVE)\033[0m"
        lines = [
            "\033[2J\033[H=== SO-101 프리드라이브 · 단일키 조그 & 티칭 도구 (Jetson /dev/so101) ===",
            f"토크: {tq_str}   |   속도: {speed}   |   가속: {SAFE_ACC}   |   조그 간격: ±{STEP_PRESETS[step_idx]} tick",
            f"저장 파일: {args.teach}  (저장된 포즈: {len(teach['poses'])}개)",
            "------------------------------------------------------------------------",
        ]
        for idx, (j, sid, p, v, t, (lo, hi)) in enumerate(zip(JOINTS, ids, cur_pos, volts, temps, limits)):
            mark = "▶" if idx == sel else " "
            p_s = f"{p:4d}" if p is not None else " ERR"
            v_s = f"{v:4.1f}V" if v is not None else " -- "
            t_s = f"{t:2d}C" if t is not None else "--"
            lines.append(f" {mark} [{idx+1}] ID={sid} {j:<14} = {p_s}  [{lo:4d}..{hi:4d}]   {v_s}  {t_s}")
        lines += [
            "------------------------------------------------------------------------",
            f"저장 포즈: {', '.join(teach['poses'].keys()) or '(없음)'}",
            f"메시지   : {status}",
            "------------------------------------------------------------------------",
            "[T] 토크 ON/OFF (프리드라이브)   [E] 비상 토크 OFF   [1~6] 관절 선택",
            "[↑/+] +tick   [↓/-] -tick   [←/→] 조그 단위   [V] 속도(150/300/500)",
            "[P] 현재 자세 저장   [M] 저장 자세로 저속 이동   [G] 그리퍼 열기/닫기",
            "[S] Pick->Place 1사이클 재생 테스트            [Q] 종료 (토크 OFF)",
        ]
        sys.stdout.write("\r\n".join(lines) + "\r\n")
        sys.stdout.flush()

    grip_open_state = False
    try:
        tty.setraw(fd)
        while True:
            cur_pos, volts, temps = bus.read_all(ids)
            render(cur_pos, volts, temps)
            k = read_key(0.35)
            if k is None:
                continue
            if k in ("q", "Q", "\x03"):
                break
            elif k in ("e", "E"):
                bus.set_torque(ids, False)
                torque_on = False
                status = "EMERGENCY TORQUE OFF!"
            elif k in ("t", "T"):
                if not torque_on:
                    # Lock safely at CURRENT position first so arm doesn't snap!
                    if all(p is not None for p in cur_pos):
                        bus.set_safe_limits(ids, speed=speed, acc=SAFE_ACC)
                        for sid, p in zip(ids, cur_pos):
                            bus.write_reg(sid, ADDR_GOAL_POS, struct.pack("<H", p))
                        bus.set_torque(ids, True)
                        torque_on = True
                        status = "TORQUE ON (현재 위치 고정 완료)"
                    else:
                        status = "ERR: 읽기 실패로 토크 ON 취소"
                else:
                    bus.set_torque(ids, False)
                    torque_on = False
                    status = "TORQUE OFF (프리드라이브)"
            elif k in "123456":
                sel = int(k) - 1
                status = f"선택 관절: {JOINTS[sel]} (ID={ids[sel]})"
            elif k == "RIGHT":
                step_idx = min(len(STEP_PRESETS) - 1, step_idx + 1)
                status = f"조그 간격: ±{STEP_PRESETS[step_idx]} tick"
            elif k == "LEFT":
                step_idx = max(0, step_idx - 1)
                status = f"조그 간격: ±{STEP_PRESETS[step_idx]} tick"
            elif k in ("v", "V"):
                speed = {150: 300, 300: 500, 500: 150}.get(speed, 300)
                status = f"안전 속도 변경: {speed}"
            elif k in ("UP", "+", "=", "w", "W", "DOWN", "-", "_", "s", "S") and k not in ("s", "S"):
                sign = 1 if k in ("UP", "+", "=", "w", "W") else -1
                if cur_pos[sel] is not None:
                    lo, hi = limits[sel]
                    tgt = max(lo, min(hi, cur_pos[sel] + sign * STEP_PRESETS[step_idx]))
                    bus.move_one(ids[sel], tgt, speed=speed, acc=SAFE_ACC)
                    torque_on = True
                    status = f"{JOINTS[sel]} -> {tgt} tick"
            elif k in ("g", "G"):
                poses = teach["poses"]
                if "GRIP_OPEN" not in poses or "GRIP_CLOSE" not in poses:
                    status = "먼저 GRIP_OPEN, GRIP_CLOSE를 [P]로 저장하세요."
                else:
                    grip_open_state = not grip_open_state
                    key = "GRIP_OPEN" if grip_open_state else "GRIP_CLOSE"
                    tgt = poses[key][5]
                    lo, hi = limits[5]
                    bus.move_one(ids[5], max(lo, min(hi, tgt)), speed=speed, acc=SAFE_ACC)
                    torque_on = True
                    status = f"그리퍼 -> {key} ({tgt})"
            elif k in ("p", "P"):
                if not all(p is not None for p in cur_pos):
                    status = "ERR: 읽기 실패로 저장 취소"
                else:
                    hint = ", ".join(f"{i+1}:{nm}" for i, nm in enumerate(QUICK_NAMES[:6]))
                    raw = prompt_line(old_settings, f"저장 이름 입력 ({hint} / 직접입력): ")
                    if raw.isdigit() and 1 <= int(raw) <= len(QUICK_NAMES):
                        name = QUICK_NAMES[int(raw) - 1]
                    else:
                        name = raw.upper()
                    if name:
                        teach["poses"][name] = [int(p) for p in cur_pos]
                        save_teach(args.teach, teach)
                        status = f"저장 완료: {name} = {teach['poses'][name]}"
            elif k in ("m", "M"):
                names = list(teach["poses"].keys())
                if not names:
                    status = "저장된 포즈가 없습니다."
                else:
                    menu = "  ".join(f"{i+1}:{nm}" for i, nm in enumerate(names))
                    raw = prompt_line(old_settings, f"이동할 포즈 번호/이름 ({menu}): ")
                    name = names[int(raw) - 1] if raw.isdigit() and 1 <= int(raw) <= len(names) else raw.upper()
                    if name in teach["poses"]:
                        ok = bus.move_all_smooth(ids, teach["poses"][name], limits, speed=speed, acc=SAFE_ACC)
                        torque_on = True
                        status = f"이동 완료 -> {name} ({'OK' if ok else 'TIMEOUT'})"
                    else:
                        status = f"없는 포즈: {name}"
            elif k in ("s", "S"):
                # Safe 1-cycle Pick -> Place demo using saved poses
                p_map = teach["poses"]
                target_prefix = prompt_line(old_settings, "플레이스 대상 입력 (SLOT_A / SLOT_B / NG, 엔터=SLOT_A): ").upper() or "SLOT_A"
                if target_prefix == "NG":
                    req = ["HOME", "CONV_APPROACH", "CONV_PICK", "NG_APPROACH", "NG_ZONE"]
                else:
                    req = ["HOME", "CONV_APPROACH", "CONV_PICK", f"{target_prefix}_APPROACH", f"{target_prefix}_PLACE"]
                missing = [r for r in req if r not in p_map]
                if missing:
                    status = f"누락된 포즈: {', '.join(missing)}"
                else:
                    g_open = p_map.get("GRIP_OPEN", [None]*6)[5]
                    g_close = p_map.get("GRIP_CLOSE", [None]*6)[5]
                    def _with_grip(pose, g):
                        out = list(pose)
                        if g is not None: out[5] = g
                        return out
                    seq = [
                        ("HOME", p_map["HOME"]),
                        ("CONV_APPROACH(open)", _with_grip(p_map["CONV_APPROACH"], g_open)),
                        ("CONV_PICK(open)", _with_grip(p_map["CONV_PICK"], g_open)),
                        ("GRIP_CLOSE", _with_grip(p_map["CONV_PICK"], g_close)),
                        ("CONV_LIFT", _with_grip(p_map["CONV_APPROACH"], g_close)),
                        (f"{target_prefix}_APPROACH", _with_grip(p_map[req[3]], g_close)),
                        (f"{target_prefix}_PLACE", _with_grip(p_map[req[4]], g_close)),
                        ("GRIP_OPEN", _with_grip(p_map[req[4]], g_open)),
                        (f"{target_prefix}_LIFT", _with_grip(p_map[req[3]], g_open)),
                        ("HOME", p_map["HOME"]),
                    ]
                    torque_on = True
                    ok_all = True
                    for label, tgt in seq:
                        ok = bus.move_all_smooth(ids, tgt, limits, speed=speed, acc=SAFE_ACC, check_gripper=(tgt[5] != g_close))
                        time.sleep(0.6 if label in ('GRIP_CLOSE', 'GRIP_OPEN') else 0.25)
                        if not ok:
                            status = f"중단: {label} 도달 타임아웃"
                            ok_all = False
                            break
                    if ok_all:
                        status = f"1사이클 Pick->Place ({target_prefix}) 완료!"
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
