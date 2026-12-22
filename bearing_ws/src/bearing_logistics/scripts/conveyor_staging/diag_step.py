#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import sys, time, gpiod

STEPS = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
DIRECTION = int(sys.argv[2]) if len(sys.argv) > 2 else 1  # 1=CCW, 0=CW
INI_HP = 0.0015   # 333 Hz start
TGT_HP = 0.0010   # 500 Hz cruise (high torque, zero stall!)
RAMP = min(250, STEPS // 2)

chip = gpiod.Chip("pinctrl-rp1", gpiod.Chip.OPEN_BY_LABEL)
dir_l = chip.get_line(17); step_l = chip.get_line(27); en_l = chip.get_line(22)
dir_l.request(consumer="dir", type=gpiod.LINE_REQ_DIR_OUT, default_val=DIRECTION)
step_l.request(consumer="step", type=gpiod.LINE_REQ_DIR_OUT, default_val=0)
en_l.request(consumer="en", type=gpiod.LINE_REQ_DIR_OUT, default_val=1)

def wait_until(t_goal: float) -> float:
    rem = t_goal - time.perf_counter()
    if rem > 0.0003:
        time.sleep(rem - 0.00018)
    while time.perf_counter() < t_goal:
        pass
    return time.perf_counter() - t_goal

try:
    dir_l.set_value(DIRECTION)
    en_l.set_value(0)
    time.sleep(0.020)

    t0 = time.perf_counter()
    nxt = t0
    max_jit = 0.0
    for i in range(STEPS):
        if i < RAMP:
            hp = INI_HP - (INI_HP - TGT_HP) * (i / RAMP)
        elif i >= STEPS - RAMP:
            rem = STEPS - 1 - i
            hp = INI_HP - (INI_HP - TGT_HP) * (rem / RAMP)
        else:
            hp = TGT_HP
        step_l.set_value(1)
        nxt += hp
        j1 = wait_until(nxt)
        step_l.set_value(0)
        nxt += hp
        j2 = wait_until(nxt)
        if abs(j1) > max_jit: max_jit = abs(j1)
        if abs(j2) > max_jit: max_jit = abs(j2)
    el = time.perf_counter() - t0
    step_l.set_value(0)
    time.sleep(0.030)
    en_l.set_value(1)
    dname = "CCW" if DIRECTION == 1 else "CW"
    print(f"DONE {dname} {STEPS} steps | elapsed={el:.4f}s | actual={STEPS/el:.1f} Hz | max_jitter={max_jit*1e6:.1f} us")
finally:
    step_l.set_value(0)
    en_l.set_value(1)
    for l in (dir_l, step_l, en_l):
        l.release()
    chip.close()
