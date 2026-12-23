#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Conveyor hardware adapter layer (RealGpiodDriver / MockConveyorDriver).

Separates RP5 gpiod stepper control from the Modbus TCP 4-Phase server so
logic can be tested identically with --mock or real hardware.
"""

from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True)
class MoveResult:
    ok: bool
    steps_done: int
    elapsed_s: float
    aborted: bool = False
    reason: str = ""


class ConveyorDriver(Protocol):
    def move_one_step(self, steps: int) -> MoveResult: ...
    def stop(self) -> None: ...
    def close(self) -> None: ...


class MockConveyorDriver:
    """Dry-run driver for testing 4-Phase Req/Ack without moving the belt."""

    def __init__(self, cfg: dict) -> None:
        self.cfg = cfg
        self._stop_req = False

    def move_one_step(self, steps: int) -> MoveResult:
        self._stop_req = False
        t0 = time.monotonic()
        dur = min(1.5, max(0.2, steps * 0.0006))
        while time.monotonic() - t0 < dur:
            if self._stop_req:
                return MoveResult(False, 0, time.monotonic() - t0, aborted=True, reason="STOP_REQ")
            time.sleep(0.02)
        return MoveResult(True, steps, time.monotonic() - t0)

    def stop(self) -> None:
        self._stop_req = True

    def close(self) -> None:
        self.stop()


class RealGpiodDriver:
    """RP5 gpiod trapezoidal CCW stepper driver (matches conv_profile.py pins)."""

    def __init__(self, cfg: dict) -> None:
        import gpiod  # Lazy import so --mock works anywhere

        self._gpiod = gpiod
        g = cfg["gpio"]
        m = cfg["motion"]

        self.dir_val = int(m["dir_pin_val"])  # CCW = 1
        self.min_speed_s = float(m["min_speed_s"])  # slowest (largest delay)
        self.max_speed_s = float(m["max_speed_s"])  # fastest (smallest delay)
        self.initial_speed_s = float(m["initial_speed_s"])
        self.target_speed_s = max(self.max_speed_s, min(self.min_speed_s, float(m["target_speed_s"])))
        self.ratio = max(1e-8, float(m["ratio_s_per_step"]))
        self._stop_req = False

        self.chip = gpiod.Chip(g["chip_label"], gpiod.Chip.OPEN_BY_LABEL)
        self.dir_line = self.chip.get_line(int(g["dir_pin"]))
        self.step_line = self.chip.get_line(int(g["step_pin"]))
        self.enable_line = self.chip.get_line(int(g["enable_pin"]))
        self.btn1_line = self.chip.get_line(int(g["btn1_estop_pin"]))
        self.btn2_line = self.chip.get_line(int(g["btn2_estop_pin"]))

        self.dir_line.request(consumer="dir", type=gpiod.LINE_REQ_DIR_OUT, default_val=self.dir_val)
        self.step_line.request(consumer="step", type=gpiod.LINE_REQ_DIR_OUT, default_val=0)
        self.enable_line.request(consumer="enable", type=gpiod.LINE_REQ_DIR_OUT, default_val=1)
        self.btn1_line.request(consumer="btn1", type=gpiod.LINE_REQ_DIR_IN, flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_UP)
        self.btn2_line.request(consumer="btn2", type=gpiod.LINE_REQ_DIR_IN, flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_UP)

    def move_one_step(self, steps: int) -> MoveResult:
        self._stop_req = False
        total = int(steps)
        if total <= 0:
            return MoveResult(False, 0, 0.0, reason="INVALID_STEPS")

        ini = max(self.initial_speed_s, self.target_speed_s)
        tgt = self.target_speed_s
        full_ramp = int((ini - tgt) / self.ratio) if ini > tgt else 0
        ramp_steps = min(full_ramp, total // 2)

        self.dir_line.set_value(self.dir_val)
        self.enable_line.set_value(0)  # Active LOW enable
        time.sleep(0.005)

        def _wait_until(t_goal: float) -> None:
            rem = t_goal - time.perf_counter()
            if rem > 0.0003:
                time.sleep(rem - 0.00018)
            while time.perf_counter() < t_goal:
                pass

        t0 = time.perf_counter()
        nxt = t0
        done = 0
        last_b1 = self.btn1_line.get_value()
        last_b2 = self.btn2_line.get_value()
        aborted = False
        reason = ""

        try:
            for i in range(total):
                if self._stop_req:
                    aborted, reason = True, "STOP_REQ"
                    break
                if (i % 20) == 0:
                    b1 = self.btn1_line.get_value()
                    b2 = self.btn2_line.get_value()
                    if (b1 == 0 and last_b1 == 1) or (b2 == 0 and last_b2 == 1):
                        aborted, reason = True, "ESTOP_BUTTON"
                        break
                    last_b1, last_b2 = b1, b2

                if i < ramp_steps:
                    spd = ini - (ini - tgt) * (i / ramp_steps) if ramp_steps > 0 else tgt
                elif i >= total - ramp_steps:
                    rem = total - 1 - i
                    spd = ini - (ini - tgt) * (rem / ramp_steps) if ramp_steps > 0 else tgt
                else:
                    spd = tgt

                spd = max(self.max_speed_s, min(self.min_speed_s, spd))
                self.step_line.set_value(1)
                nxt += spd
                _wait_until(nxt)
                self.step_line.set_value(0)
                nxt += spd
                _wait_until(nxt)
                done += 1
        finally:
            self.step_line.set_value(0)
            time.sleep(0.02)
            self.enable_line.set_value(1)

        elapsed = time.perf_counter() - t0
        return MoveResult(ok=(not aborted and done == total), steps_done=done, elapsed_s=elapsed, aborted=aborted, reason=reason)

    def stop(self) -> None:
        self._stop_req = True
        try:
            self.step_line.set_value(0)
            self.enable_line.set_value(1)
        except Exception:
            pass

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


def load_config(config_path: str, calib_path: str | None = None) -> dict:
    with open(config_path, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    if calib_path and os.path.isfile(calib_path):
        with open(calib_path, "r", encoding="utf-8") as f:
            cal = json.load(f)
        if cal.get("steps_per_mm"):
            cfg["motion"]["steps_per_mm"] = float(cal["steps_per_mm"])
    return cfg
