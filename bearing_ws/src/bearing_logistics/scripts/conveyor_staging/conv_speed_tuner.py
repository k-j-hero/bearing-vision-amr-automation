#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Interactive Decimal-Parameter Tuner for RP5 conv_profile.py.

Edits conv_profile.py's exact decimal parameters live:
  - TargetSpeed  (초, 반주기 지연 — 작을수록 빠름, 예: 0.0001)
  - InitialSpeed (초, 출발 반주기 지연, 예: 0.0005)
  - RATIO        (초/스텝, 가속 감소량, 예: 0.0000005)

GPIO pins match conv_profile.py exactly:
  dir=17, step=27, enable=22, btn1=23, btn2=24 (chip: 'pinctrl-rp1')
"""

from __future__ import annotations

import os
import select
import sys
import termios
import threading
import time
import tty

import gpiod

DIR_PIN = 17
STEP_PIN = 27
ENABLE_PIN = 22
BTN1_PIN = 23
BTN2_PIN = 24

PARAMS = ["TargetSpeed", "InitialSpeed", "RATIO"]
INC_PRESETS = {
    "TargetSpeed":  [0.000005, 0.00001, 0.00005, 0.0001, 0.0005],
    "InitialSpeed": [0.00005, 0.0001, 0.0005, 0.001],
    "RATIO":        [0.0000001, 0.0000005, 0.000001, 0.000005],
}


def wait_half(hp: float, mode: str, next_edge: float) -> float:
    if mode == "sleep":
        time.sleep(hp)
        return time.perf_counter()
    rem = next_edge - time.perf_counter()
    if rem > 0.0003:
        time.sleep(rem - 0.00018)
    while time.perf_counter() < next_edge:
        pass
    return next_edge


class DecimalConveyorTuner:
    def __init__(self) -> None:
        self.chip = gpiod.Chip("pinctrl-rp1", gpiod.Chip.OPEN_BY_LABEL)
        self.dir_line = self.chip.get_line(DIR_PIN)
        self.step_line = self.chip.get_line(STEP_PIN)
        self.enable_line = self.chip.get_line(ENABLE_PIN)
        self.btn1_line = self.chip.get_line(BTN1_PIN)
        self.btn2_line = self.chip.get_line(BTN2_PIN)

        self.dir_line.request(consumer="dir", type=gpiod.LINE_REQ_DIR_OUT, default_val=0)
        self.step_line.request(consumer="step", type=gpiod.LINE_REQ_DIR_OUT, default_val=0)
        self.enable_line.request(consumer="enable", type=gpiod.LINE_REQ_DIR_OUT, default_val=1)
        self.btn1_line.request(consumer="button1", type=gpiod.LINE_REQ_DIR_IN, flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_UP)
        self.btn2_line.request(consumer="button2", type=gpiod.LINE_REQ_DIR_IN, flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_UP)

        self.lock = threading.Lock()
        self.running = False
        self.stop_event = threading.Event()
        self.worker: threading.Thread | None = None

        # Exact conv_profile.py defaults
        self.direction = 0  # 0=CW, 1=CCW
        self.values = {
            "TargetSpeed":  0.0005,   # Start safely at 0.0005 (1000 Hz)
            "InitialSpeed": 0.0008,
            "RATIO":        0.0000005,
        }
        self.selected = "TargetSpeed"
        self.inc_idx = {
            "TargetSpeed":  1,   # 0.00001
            "InitialSpeed": 1,   # 0.0001
            "RATIO":        1,   # 0.0000005
        }
        self.timer_mode = "sleep"  # Match conv_profile.py default!
        self.use_ramp = True

        self.current_speed = self.values["InitialSpeed"]
        self.actual_hz = 0.0
        self.total_steps = 0
        self.marked_min: tuple[float, float, str] | None = None  # (TargetSpeed, actual_hz, timer_mode)
        self.marked_max: tuple[float, float, str] | None = None
        self.status_msg = "READY (motor disabled) — defaults loaded"

    def _run_loop(self, burst_steps: int | None = None) -> None:
        self.dir_line.set_value(self.direction)
        self.enable_line.set_value(0)
        time.sleep(0.002)

        with self.lock:
            speed = self.values["InitialSpeed"] if self.use_ramp else self.values["TargetSpeed"]
        is_accel = self.use_ramp
        steps_done = 0
        win_steps = 0
        win_t0 = time.perf_counter()
        next_edge = time.perf_counter()
        last_btn1 = self.btn1_line.get_value()
        last_btn2 = self.btn2_line.get_value()

        try:
            while not self.stop_event.is_set():
                b1 = self.btn1_line.get_value()
                b2 = self.btn2_line.get_value()
                if (b1 == 0 and last_btn1 == 1) or (b2 == 0 and last_btn2 == 1):
                    self.status_msg = "STOPPED by physical button!"
                    break
                last_btn1, last_btn2 = b1, b2

                with self.lock:
                    tgt = self.values["TargetSpeed"]
                    ini = self.values["InitialSpeed"]
                    ratio = self.values["RATIO"]
                    tmode = self.timer_mode
                    ramp = self.use_ramp

                if burst_steps is not None and steps_done >= burst_steps:
                    self.status_msg = f"BURST DONE ({burst_steps} steps)"
                    break

                if not ramp:
                    speed = tgt
                else:
                    if is_accel or speed > tgt:
                        speed -= ratio
                        if speed <= tgt:
                            speed = tgt
                            is_accel = False
                    elif speed < tgt:
                        # If user slowed TargetSpeed down while running, ramp up smoothly (slower)
                        speed += ratio
                        if speed >= tgt:
                            speed = tgt

                speed = max(0.00002, min(0.05, speed))
                if tmode == "perf":
                    now = time.perf_counter()
                    if next_edge < now - 0.01:
                        next_edge = now
                    self.step_line.set_value(1)
                    next_edge += speed
                    wait_half(speed, tmode, next_edge)
                    self.step_line.set_value(0)
                    next_edge += speed
                    wait_half(speed, tmode, next_edge)
                else:
                    self.step_line.set_value(1)
                    time.sleep(speed)
                    self.step_line.set_value(0)
                    time.sleep(speed)

                steps_done += 1
                win_steps += 1
                self.total_steps += 1
                self.current_speed = speed

                t_now = time.perf_counter()
                dt = t_now - win_t0
                if dt >= 0.25:
                    self.actual_hz = win_steps / dt
                    win_steps = 0
                    win_t0 = t_now
        finally:
            self.step_line.set_value(0)
            self.enable_line.set_value(1)
            self.running = False
            self.actual_hz = 0.0

    def start(self, burst_steps: int | None = None) -> None:
        if self.running:
            return
        self.stop_event.clear()
        self.running = True
        self.status_msg = f"RUNNING ({'BURST ' + str(burst_steps) if burst_steps else 'CONTINUOUS'})"
        self.worker = threading.Thread(target=self._run_loop, args=(burst_steps,), daemon=True)
        self.worker.start()

    def stop(self) -> None:
        if self.worker is not None and self.worker.is_alive():
            self.stop_event.set()
            self.worker.join(timeout=1.5)
        self.step_line.set_value(0)
        self.enable_line.set_value(1)
        self.running = False
        self.actual_hz = 0.0

    def adjust(self, sign: int) -> None:
        name = self.selected
        inc = INC_PRESETS[name][self.inc_idx[name]]
        with self.lock:
            val = self.values[name] + sign * inc
            if name == "RATIO":
                val = max(0.00000005, min(0.0001, val))
            else:
                val = max(0.00002, min(0.05, val))
            self.values[name] = round(val, 8)
        self.status_msg = f"{name} = {self.values[name]:.7f}"

    def close(self) -> None:
        self.stop()
        for ln in (self.dir_line, self.step_line, self.enable_line, self.btn1_line, self.btn2_line):
            try:
                ln.release()
            except Exception:
                pass
        try:
            self.chip.close()
        except Exception:
            pass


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
        if seq == b"[A":
            return "UP"
        if seq == b"[B":
            return "DOWN"
        if seq == b"[C":
            return "RIGHT"
        if seq == b"[D":
            return "LEFT"
        return "ESC"
    return ch.decode("utf-8", errors="ignore")


def render(t: DecimalConveyorTuner) -> None:
    state = "\033[92mRUNNING\033[0m" if t.running else "\033[93mSTOPPED\033[0m"
    dstr = "CW (0)" if t.direction == 0 else "CCW (1)"

    def row(idx: int, name: str) -> str:
        mark = "▶" if t.selected == name else " "
        val = t.values[name]
        inc = INC_PRESETS[name][t.inc_idx[name]]
        extra = f"  (이론 {1.0/(2.0*val):7.1f} Hz)" if name != "RATIO" else ""
        return f" {mark} [{idx}] {name:<13} = {val:.7f}   [증감 ±{inc:.7f}]{extra}"

    tgt = t.values["TargetSpeed"]
    ini = t.values["InitialSpeed"]
    rat = t.values["RATIO"]
    ramp_steps = int(max(0.0, ini - tgt) / rat) if rat > 0 else 0
    min_s = f"Speed={t.marked_min[0]:.7f} | 이론 {1/(2*t.marked_min[0]):.1f} Hz | 실측 {t.marked_min[1]:.1f} Hz [{t.marked_min[2]}]" if t.marked_min else "-"
    max_s = f"Speed={t.marked_max[0]:.7f} | 이론 {1/(2*t.marked_max[0]):.1f} Hz | 실측 {t.marked_max[1]:.1f} Hz [{t.marked_max[2]}]" if t.marked_max else "-"

    lines = [
        "\033[2J\033[H=== conv_profile.py 소수점 파라미터 튜너 ===",
        f"상태: {state}   |   방향: {dstr}   |   타이머: {t.timer_mode}   |   램프: {'ON' if t.use_ramp else 'OFF'}",
        "------------------------------------------------------------------",
        row(1, "TargetSpeed"),
        row(2, "InitialSpeed"),
        row(3, "RATIO"),
        f"  ※ 가속 스텝수(Initial→Target): {ramp_steps} steps  |  현재 Speed: {t.current_speed:.7f} s  |  실측: {t.actual_hz:.1f} Hz",
        "------------------------------------------------------------------",
        f"기록 MIN (가장 느림): {min_s}",
        f"기록 MAX (가장 빠름): {max_s}",
        f"메시지: {t.status_msg}",
        "------------------------------------------------------------------",
        "[Space] 시작/정지   [D] 방향 전환   [1/2/3] 파라미터 선택",
        "[↑/+] 값 증가(느려짐)   [↓/-] 값 감소(빨라짐)   [←/→] 증감 단위 변경",
        "[A] 선택값 소수점 직접 입력   [T] 타이머(sleep/perf)   [R] 램프 ON/OFF",
        "[B] 버스트 스텝 이동   [M] MIN 기록   [X] MAX 기록   [Q] 종료",
        "※ TargetSpeed는 작을수록 빠릅니다! 물리 버튼(23/24) = 비상 정지",
    ]
    sys.stdout.write("\r\n".join(lines) + "\r\n")
    sys.stdout.flush()


def prompt_line(old_settings, msg: str) -> str:
    fd = sys.stdin.fileno()
    termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    try:
        return input("\n" + msg).strip()
    finally:
        tty.setraw(fd)


def main() -> int:
    tuner = DecimalConveyorTuner()
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        render(tuner)
        while True:
            k = read_key(0.15)
            if k is None:
                if tuner.running:
                    render(tuner)
                continue

            if k in ("q", "Q", "\x03"):
                break
            elif k == " ":
                if tuner.running:
                    tuner.stop()
                    tuner.status_msg = "STOPPED"
                else:
                    tuner.start()
            elif k in ("d", "D"):
                was = tuner.running
                if was:
                    tuner.stop()
                tuner.direction = 1 - tuner.direction
                tuner.status_msg = f"Direction -> {'CW (0)' if tuner.direction == 0 else 'CCW (1)'}"
                if was:
                    tuner.start()
            elif k in ("1", "2", "3"):
                tuner.selected = PARAMS[int(k) - 1]
                tuner.status_msg = f"Selected -> {tuner.selected}"
            elif k in ("UP", "+", "=", "w", "W"):
                tuner.adjust(+1)
            elif k in ("DOWN", "-", "_", "s", "S"):
                tuner.adjust(-1)
            elif k == "RIGHT":
                p = tuner.selected
                tuner.inc_idx[p] = (tuner.inc_idx[p] + 1) % len(INC_PRESETS[p])
                tuner.status_msg = f"{p} increment -> ±{INC_PRESETS[p][tuner.inc_idx[p]]:.7f}"
            elif k == "LEFT":
                p = tuner.selected
                tuner.inc_idx[p] = (tuner.inc_idx[p] - 1) % len(INC_PRESETS[p])
                tuner.status_msg = f"{p} increment -> ±{INC_PRESETS[p][tuner.inc_idx[p]]:.7f}"
            elif k in ("t", "T"):
                with tuner.lock:
                    tuner.timer_mode = "perf" if tuner.timer_mode == "sleep" else "sleep"
                tuner.status_msg = f"Timer -> {tuner.timer_mode}"
            elif k in ("r", "R"):
                with tuner.lock:
                    tuner.use_ramp = not tuner.use_ramp
                tuner.status_msg = f"Ramp -> {'ON' if tuner.use_ramp else 'OFF'}"
            elif k in ("m", "M"):
                tuner.marked_min = (tuner.values["TargetSpeed"], tuner.actual_hz, tuner.timer_mode)
                tuner.status_msg = f"Marked MIN Speed={tuner.marked_min[0]:.7f} (실측 {tuner.marked_min[1]:.1f} Hz)"
            elif k in ("x", "X"):
                tuner.marked_max = (tuner.values["TargetSpeed"], tuner.actual_hz, tuner.timer_mode)
                tuner.status_msg = f"Marked MAX Speed={tuner.marked_max[0]:.7f} (실측 {tuner.marked_max[1]:.1f} Hz)"
            elif k in ("a", "A"):
                p = tuner.selected
                raw = prompt_line(old_settings, f"{p} 소수점 값 직접 입력 (현재 {tuner.values[p]:.7f}): ")
                try:
                    val = float(raw)
                    if val <= 0:
                        raise ValueError()
                    with tuner.lock:
                        tuner.values[p] = val
                    tuner.status_msg = f"{p} set -> {val:.7f}"
                except ValueError:
                    tuner.status_msg = f"Invalid input: {raw!r}"
            elif k in ("b", "B"):
                tuner.stop()
                raw = prompt_line(old_settings, "버스트 이동 스텝 수 입력 (엔터=1000): ")
                try:
                    n_steps = int(raw) if raw else 1000
                    if n_steps > 0:
                        tuner.start(burst_steps=n_steps)
                except ValueError:
                    tuner.status_msg = f"Invalid step count: {raw!r}"
            render(tuner)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        tuner.close()
        print("\n=== 종료 요약 (conv_profile.py 복붙용) ===")
        print(f"InitialSpeed = {tuner.values['InitialSpeed']:.7f}")
        print(f"TargetSpeed  = {tuner.values['TargetSpeed']:.7f}")
        print(f"RATIO        = {tuner.values['RATIO']:.7f}")
        if tuner.marked_min is not None:
            sp, ah, tm = tuner.marked_min
            print(f"MIN(느림) TargetSpeed = {sp:.7f} | 이론 {1/(2*sp):.1f} Hz | 실측 {ah:.1f} Hz [{tm}]")
        if tuner.marked_max is not None:
            sp, ah, tm = tuner.marked_max
            print(f"MAX(빠름) TargetSpeed = {sp:.7f} | 이론 {1/(2*sp):.1f} Hz | 실측 {ah:.1f} Hz [{tm}]")
        import json
        log_p = os.path.expanduser("~/conveyor_staging/20261222/speed_marks.json")
        with open(log_p, "w", encoding="utf-8") as lf:
            json.dump({"InitialSpeed": tuner.values["InitialSpeed"], "TargetSpeed": tuner.values["TargetSpeed"], "RATIO": tuner.values["RATIO"], "min": tuner.marked_min, "max": tuner.marked_max}, lf, indent=2)
        print(f"저장됨: {log_p}\nGPIO 해제 및 모터 Disable 완료.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
