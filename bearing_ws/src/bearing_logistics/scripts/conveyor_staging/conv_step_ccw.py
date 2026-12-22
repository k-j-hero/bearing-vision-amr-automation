#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CCW Trapezoidal Step-Feed & mm-Calibration Tool for RP5 Conveyor.

Uses measured limits (2026-12-22):
  - Direction     : CCW (dir_pin = 1)
  - MIN (slowest) : TargetSpeed = 0.0055200 (~90.6 Hz)
  - MAX (fastest) : TargetSpeed = 0.0000200 (~6,180 Hz actual on RP5)
  - Safe default  : InitialSpeed = 0.0008, TargetSpeed = 0.0003 (~1,600 Hz), RATIO = 0.0000006

Usage:
  python3 conv_step_ccw.py                # Interactive mode (adjust steps/speed & calibrate mm)
  python3 conv_step_ccw.py --steps 1000   # Run one CCW trapezoidal move and exit
"""

from __future__ import annotations

import argparse
import json
import os
import time

import gpiod

DIR_PIN = 17
STEP_PIN = 27
ENABLE_PIN = 22
BTN1_PIN = 23
BTN2_PIN = 24

CCW_DIR = 1

# Verified physical limits (half-period seconds)
MIN_SPEED_SLOWEST = 0.0055200  # ~90.6 Hz
MAX_SPEED_FASTEST = 0.0000200  # ~6180 Hz actual

# Safe cruise defaults for bearing Stop-and-Pick (zero slip)
DEFAULT_INITIAL_SPEED = 0.0008000
DEFAULT_TARGET_SPEED = 0.0003000   # ~1600 Hz (safe margin below ~6180 Hz)
DEFAULT_RATIO = 0.0000006
CALIB_PATH = os.path.expanduser("~/conveyor_staging/20261222/conveyor_calib.json")


class ConveyorCCW:
    def __init__(
        self,
        initial_speed: float = DEFAULT_INITIAL_SPEED,
        target_speed: float = DEFAULT_TARGET_SPEED,
        ratio: float = DEFAULT_RATIO,
        direction: int = CCW_DIR,
    ) -> None:
        self.direction = int(direction)
        self.initial_speed = float(initial_speed)
        self.target_speed = float(max(MAX_SPEED_FASTEST, min(MIN_SPEED_SLOWEST, target_speed)))
        self.ratio = float(ratio)

        self.chip = gpiod.Chip("pinctrl-rp1", gpiod.Chip.OPEN_BY_LABEL)
        self.dir_line = self.chip.get_line(DIR_PIN)
        self.step_line = self.chip.get_line(STEP_PIN)
        self.enable_line = self.chip.get_line(ENABLE_PIN)
        self.btn1_line = self.chip.get_line(BTN1_PIN)
        self.btn2_line = self.chip.get_line(BTN2_PIN)

        self.dir_line.request(consumer="dir", type=gpiod.LINE_REQ_DIR_OUT, default_val=self.direction)
        self.step_line.request(consumer="step", type=gpiod.LINE_REQ_DIR_OUT, default_val=0)
        self.enable_line.request(consumer="enable", type=gpiod.LINE_REQ_DIR_OUT, default_val=1)
        self.btn1_line.request(consumer="button1", type=gpiod.LINE_REQ_DIR_IN, flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_UP)
        self.btn2_line.request(consumer="button2", type=gpiod.LINE_REQ_DIR_IN, flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_UP)

    def move_steps(self, total_steps: int) -> tuple[int, float, float]:
        """Run smooth trapezoidal accel -> cruise -> decel move in CCW direction.
        Returns (steps_executed, elapsed_s, avg_hz). Physical button aborts immediately."""
        total_steps = int(total_steps)
        if total_steps <= 0:
            return 0, 0.0, 0.0

        ini = max(self.initial_speed, self.target_speed)
        tgt = self.target_speed
        ratio = max(1e-8, self.ratio)

        # Ramp steps needed to go from ini -> tgt (capped at half total_steps for short moves)
        full_ramp = int((ini - tgt) / ratio) if ini > tgt else 0
        ramp_steps = min(full_ramp, total_steps // 2)

        self.dir_line.set_value(self.direction)
        self.enable_line.set_value(0)  # Active LOW
        time.sleep(0.005)

        t0 = time.perf_counter()
        done = 0
        last_b1 = self.btn1_line.get_value()
        last_b2 = self.btn2_line.get_value()
        aborted = False

        try:
            for i in range(total_steps):
                # Check physical buttons every 20 steps for zero overhead emergency stop
                if (i % 20) == 0:
                    b1 = self.btn1_line.get_value()
                    b2 = self.btn2_line.get_value()
                    if (b1 == 0 and last_b1 == 1) or (b2 == 0 and last_b2 == 1):
                        print("\n[E-STOP] 물리 버튼 감지 → 즉시 정지!")
                        aborted = True
                        break
                    last_b1, last_b2 = b1, b2

                if i < ramp_steps:
                    spd = ini - ratio * i
                elif i >= total_steps - ramp_steps:
                    rem = total_steps - 1 - i
                    spd = ini - ratio * rem
                else:
                    spd = tgt

                spd = max(MAX_SPEED_FASTEST, min(MIN_SPEED_SLOWEST, spd))
                self.step_line.set_value(1)
                time.sleep(spd)
                self.step_line.set_value(0)
                time.sleep(spd)
                done += 1
        finally:
            self.step_line.set_value(0)
            time.sleep(0.02)
            self.enable_line.set_value(1)

        elapsed = time.perf_counter() - t0
        avg_hz = done / elapsed if elapsed > 0 else 0.0
        if aborted:
            print(f"중단됨: {done}/{total_steps} steps ({elapsed:.3f}s)")
        return done, elapsed, avg_hz

    def close(self) -> None:
        self.step_line.set_value(0)
        self.enable_line.set_value(1)
        for ln in (self.dir_line, self.step_line, self.enable_line, self.btn1_line, self.btn2_line):
            try:
                ln.release()
            except Exception:
                pass
        try:
            self.chip.close()
        except Exception:
            pass


def load_calib() -> dict:
    if os.path.isfile(CALIB_PATH):
        try:
            with open(CALIB_PATH, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            pass
    return {}


def save_calib(data: dict) -> None:
    with open(CALIB_PATH, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    print(f"저장됨: {CALIB_PATH}")


def main() -> int:
    ap = argparse.ArgumentParser(description="CCW conveyor step-feed & mm calibration")
    ap.add_argument("--steps", type=int, default=0, help="Run once with N steps and exit")
    ap.add_argument("--target", type=float, default=DEFAULT_TARGET_SPEED, help="TargetSpeed (s)")
    ap.add_argument("--initial", type=float, default=DEFAULT_INITIAL_SPEED, help="InitialSpeed (s)")
    ap.add_argument("--ratio", type=float, default=DEFAULT_RATIO, help="RATIO (s/step)")
    args = ap.parse_args()

    conv = ConveyorCCW(args.initial, args.target, args.ratio, direction=CCW_DIR)
    try:
        if args.steps > 0:
            done, el, hz = conv.move_steps(args.steps)
            print(f"CCW 완료: {done} steps | {el:.3f}s | 평균 {hz:.1f} Hz")
            return 0

        cal = load_calib()
        steps_per_mm = cal.get("steps_per_mm")
        print("=== RP5 컨베이어 CCW 정지형 1스텝 공급 & 거리 캘리브레이션 ===")
        print(f"방향: CCW (dir={CCW_DIR}) | Initial={conv.initial_speed:.7f} | Target={conv.target_speed:.7f} | RATIO={conv.ratio:.7f}")
        print(f"측정 한계: MIN={MIN_SPEED_SLOWEST:.7f} (~90.6Hz) / MAX={MAX_SPEED_FASTEST:.7f} (~6180Hz 실측)")
        if steps_per_mm:
            print(f"현재 저장된 보정값: {steps_per_mm:.3f} steps/mm")
        print("명령: [엔터/숫자]=스텝 이동 | s=속도설정 | c=mm보정 | m=목표mm로 이동 | q=종료\n")

        last_steps = 1000
        while True:
            cmd = input(f"[CCW | Target={conv.target_speed:.6f} | 기본={last_steps}스텝] > ").strip()
            if cmd.lower() == "q":
                break
            elif cmd.lower() == "s":
                try:
                    t = input(f"  TargetSpeed ({conv.target_speed:.7f}): ").strip()
                    i = input(f"  InitialSpeed ({conv.initial_speed:.7f}): ").strip()
                    r = input(f"  RATIO ({conv.ratio:.7f}): ").strip()
                    if t:
                        conv.target_speed = max(MAX_SPEED_FASTEST, min(MIN_SPEED_SLOWEST, float(t)))
                    if i:
                        conv.initial_speed = max(MAX_SPEED_FASTEST, min(MIN_SPEED_SLOWEST, float(i)))
                    if r:
                        conv.ratio = max(1e-8, float(r))
                    print(f"  설정됨: Initial={conv.initial_speed:.7f}, Target={conv.target_speed:.7f}, RATIO={conv.ratio:.7f}")
                except ValueError:
                    print("  잘못된 숫자입니다.")
            elif cmd.lower() == "c":
                raw = input(f"  방금 {last_steps}스텝 실제 이동 거리(mm): ").strip()
                try:
                    mm = float(raw)
                    if mm <= 0:
                        raise ValueError()
                    steps_per_mm = last_steps / mm
                    save_calib({
                        "direction": "CCW",
                        "dir_pin_val": CCW_DIR,
                        "min_speed_s": MIN_SPEED_SLOWEST,
                        "max_speed_s": MAX_SPEED_FASTEST,
                        "max_actual_hz": 6180.0,
                        "initial_speed": conv.initial_speed,
                        "target_speed": conv.target_speed,
                        "ratio": conv.ratio,
                        "steps_per_mm": round(steps_per_mm, 4),
                        "calib_sample_steps": last_steps,
                        "calib_sample_mm": mm,
                    })
                    print(f"  보정 완료: {steps_per_mm:.4f} steps/mm ({mm/last_steps:.5f} mm/step)")
                except ValueError:
                    print("  잘못된 거리입니다.")
            elif cmd.lower() == "m":
                if not steps_per_mm:
                    print("  먼저 스텝 이동 후 [c]로 mm 보정값을 저장하세요.")
                    continue
                raw = input("  이동할 거리(mm): ").strip()
                try:
                    mm = float(raw)
                    n = int(round(mm * steps_per_mm))
                    if n <= 0:
                        raise ValueError()
                    last_steps = n
                    done, el, hz = conv.move_steps(n)
                    print(f"  CCW 완료: {mm:.1f}mm ({done} steps) | {el:.3f}s | 평균 {hz:.1f} Hz")
                except ValueError:
                    print("  잘못된 거리입니다.")
            else:
                try:
                    n = int(cmd) if cmd else last_steps
                    if n <= 0:
                        raise ValueError()
                    last_steps = n
                    done, el, hz = conv.move_steps(n)
                    est = f" | 예상 {done/steps_per_mm:.2f}mm" if steps_per_mm else ""
                    print(f"  CCW 완료: {done} steps | {el:.3f}s | 평균 {hz:.1f} Hz{est}")
                except ValueError:
                    print("  알 수 없는 명령입니다.")
    except KeyboardInterrupt:
        print("\n종료 요청됨.")
    finally:
        conv.close()
        print("GPIO 해제 및 모터 Disable 완료.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
