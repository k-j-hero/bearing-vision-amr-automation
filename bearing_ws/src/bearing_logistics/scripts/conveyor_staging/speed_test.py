#!/usr/bin/env python3
import sys, time, gpiod

STEPS = int(sys.argv[1])
TGT_HP = float(sys.argv[2])
INI_HP = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0015
RAMP = min(int(sys.argv[4]) if len(sys.argv) > 4 else 400, STEPS // 2)

chip = gpiod.Chip("pinctrl-rp1", gpiod.Chip.OPEN_BY_LABEL)
d_l = chip.get_line(17); s_l = chip.get_line(27); e_l = chip.get_line(22)
d_l.request(consumer="d", type=gpiod.LINE_REQ_DIR_OUT, default_val=1)
s_l.request(consumer="s", type=gpiod.LINE_REQ_DIR_OUT, default_val=0)
e_l.request(consumer="e", type=gpiod.LINE_REQ_DIR_OUT, default_val=1)

def wait_until(tg: float) -> float:
    rem = tg - time.perf_counter()
    if rem > 0.0003:
        time.sleep(rem - 0.00018)
    while time.perf_counter() < tg:
        pass
    return time.perf_counter() - tg

try:
    d_l.set_value(1); e_l.set_value(0); time.sleep(0.020)
    t0 = time.perf_counter(); nxt = t0; mj = 0.0
    for i in range(STEPS):
        if i < RAMP:
            hp = INI_HP - (INI_HP - TGT_HP) * (i / RAMP)
        elif i >= STEPS - RAMP:
            rem = STEPS - 1 - i
            hp = INI_HP - (INI_HP - TGT_HP) * (rem / RAMP)
        else:
            hp = TGT_HP
        s_l.set_value(1); nxt += hp; j1 = wait_until(nxt)
        s_l.set_value(0); nxt += hp; j2 = wait_until(nxt)
        if abs(j1) > mj: mj = abs(j1)
        if abs(j2) > mj: mj = abs(j2)
    el = time.perf_counter() - t0
    s_l.set_value(0); time.sleep(0.030); e_l.set_value(1)
    print(f"DONE CCW {STEPS} steps | TGT={TGT_HP:.6f} ({1/(2*TGT_HP):.0f}Hz) | elapsed={el:.3f}s | avg={STEPS/el:.1f}Hz | max_jit={mj*1e6:.1f}us | est_mm={STEPS/49.554:.1f}mm ({(STEPS/49.554)/el:.1f}mm/s)")
finally:
    s_l.set_value(0); e_l.set_value(1)
    for l in (d_l, s_l, e_l): l.release()
    chip.close()
