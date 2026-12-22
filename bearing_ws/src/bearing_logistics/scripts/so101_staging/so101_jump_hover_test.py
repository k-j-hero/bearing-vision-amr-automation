#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Safe Jump (Z=+75mm) + Proportional SyncWrite 4-corner hover verification for SO-101.

Guarantees ZERO floor-dipping between pockets:
  1. Proportional SyncWrite (0x83, addr=42, 6B) so ALL 5 joints finish simultaneously.
  2. Every pocket transition JUMPs: UP to Z=75mm -> ACROSS at Z=75mm -> DOWN to APPROACH (+25mm).
  3. Waits for true settle (max_err <= 10tk OR stopped moving for 0.35s) before logging FK error.
"""

from __future__ import annotations

import argparse
import json
import os
import struct
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from so101_jog_teach import ADDR_GOAL_POS, STSBus, load_calib
from so101_movel_anchor import CALIB_PATH, IK_JSON_PATH, SO101Kinematics, URDF_PATH

SAFE_Z_M = 0.075


def sync_write_timed(bus: STSBus, ids: list[int], targets6: list[int], speeds6: list[int]) -> None:
    params = bytearray([ADDR_GOAL_POS, 6])
    for sid, t, sp in zip(ids, targets6, speeds6):
        params.append(sid)
        params.extend(struct.pack("<HHH", int(t), 0, max(20, min(800, int(sp)))))
    body = bytes([0xFE, len(params) + 2, 0x83]) + bytes(params)
    pkt = b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])
    os.write(bus.fd, pkt)


def move_sync_settled(
    bus: STSBus,
    ids: list[int],
    tgt6: list[int],
    limits: list[tuple[int, int]],
    speed: int = 200,
    acc: int = 20,
    tol_tk: int = 10,
    timeout_s: float = 8.0,
) -> tuple[bool, list[int], int, float]:
    clamped = [max(lo, min(hi, int(t))) for t, (lo, hi) in zip(tgt6, limits)]
    cur = [bus.read_pos(sid) for sid in ids]
    if any(v is None for v in cur):
        return False, cur, -1, 0.0
    deltas = [abs(t - c) for t, c in zip(clamped, cur)]
    max_d = max(1, max(deltas[:5]))
    spds = [max(20, int(round(speed * d / max_d))) if d > 0 else speed for d in deltas]
    bus.set_safe_limits(ids, speed=speed, acc=acc)
    bus.set_torque(ids, True)
    sync_write_timed(bus, ids, clamped, spds)

    t0 = time.monotonic()
    prev = list(cur)
    still_since: float | None = None
    while time.monotonic() - t0 < timeout_s:
        time.sleep(0.08)
        now = [bus.read_pos(sid) for sid in ids]
        if any(v is None for v in now):
            continue
        lag = max(abs(a - t) for a, t in zip(now[:5], clamped[:5]))
        moved = max(abs(a - b) for a, b in zip(now[:5], prev[:5]))
        prev = now
        if lag <= tol_tk:
            return True, now, lag, time.monotonic() - t0
        if moved <= 1 and (time.monotonic() - t0) > 0.35:
            if still_since is None:
                still_since = time.monotonic()
            elif time.monotonic() - still_since >= 0.40:
                return True, now, lag, time.monotonic() - t0
        else:
            still_since = None
    lag = max((abs(a - t) for a, t in zip(prev[:5], clamped[:5]) if a is not None), default=-1)
    return False, prev, lag, time.monotonic() - t0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("pockets", nargs="*", default=["SLOT_A_P0", "SLOT_A_P2", "SLOT_A_P3", "SLOT_B_P3"])
    ap.add_argument("--speed", type=int, default=200)
    ap.add_argument("--acc", type=int, default=20)
    ap.add_argument("--safe-z-mm", type=float, default=75.0)
    ap.add_argument("--pause", type=float, default=2.0)
    args = ap.parse_args()

    safe_z_m = args.safe_z_mm / 1000.0
    ids, limits = load_calib(CALIB_PATH)
    kin = SO101Kinematics(URDF_PATH, CALIB_PATH)
    data = json.load(open(IK_JSON_PATH, encoding="utf-8"))
    poses = data["poses"]
    g_open = int(data["meta"]["grip_open"])

    def solve_high(pk: str) -> tuple[list[int], np.ndarray]:
        qa = kin.ticks_to_q(poses[f"{pk}_APPROACH"][:5])
        xyz = kin.fk(qa)[:3, 3].copy()
        xyz[2] = safe_z_m
        qh, err, _ = kin.solve_ik(xyz, qa, 0.0)
        if err > 2.0:
            raise RuntimeError(f"{pk} SAFE_Z={args.safe_z_mm:.0f}mm IK err={err:.2f}mm")
        return kin.q_to_ticks(qh) + [g_open], kin.fk(qh)[:3, 3]

    plan = []
    for pk in [x.upper() for x in args.pockets]:
        tk_hi, _ = solve_high(pk)
        tk_ap = poses[f"{pk}_APPROACH"][:5] + [g_open]
        plan.append((pk, tk_hi, tk_ap))

    bus = STSBus("/dev/so101")
    try:
        cur = [bus.read_pos(sid) for sid in ids]
        if any(v is None for v in cur):
            print("ERROR: failed reading servos")
            return 2
        q_cur = kin.ticks_to_q(cur[:5])
        p_cur = kin.fk(q_cur)[:3, 3].copy()
        print(f"START: tk={cur} FK=({p_cur[0]*1000:+.1f},{p_cur[1]*1000:+.1f},{p_cur[2]*1000:+.1f})mm", flush=True)

        # Always lift straight up first if below SAFE_Z
        if p_cur[2] < safe_z_m - 0.005:
            p_up = p_cur.copy()
            p_up[2] = safe_z_m
            q_up, err_up, _ = kin.solve_ik(p_up, q_cur, 0.0)
            if err_up <= 3.0:
                tk_up = kin.q_to_ticks(q_up) + [g_open]
                ok, act, lag, dt = move_sync_settled(bus, ids, tk_up, limits, speed=args.speed, acc=args.acc)
                print(f"  [JUMP_UP_START  Z={args.safe_z_mm:.0f}] ok={ok} t={dt:.2f}s lag={lag}tk", flush=True)

        # Move to TRANSIT_HIGH (+90mm)
        th = poses["TRANSIT_HIGH"][:5] + [g_open]
        ok, _, lag, dt = move_sync_settled(bus, ids, th, limits, speed=args.speed, acc=args.acc)
        print(f"  [TRANSIT_HIGH   Z=90] ok={ok} t={dt:.2f}s lag={lag}tk", flush=True)
        if not ok:
            return 2

        for pk, tk_hi, tk_ap in plan:
            # 1) ACROSS at SAFE_Z
            ok, act_hi, lag_hi, dt_hi = move_sync_settled(bus, ids, tk_hi, limits, speed=args.speed, acc=args.acc)
            p_hi = kin.fk(kin.ticks_to_q(act_hi[:5]))[:3, 3] * 1000.0
            print(f"  [{pk}_HIGH Z={args.safe_z_mm:.0f} ] ok={ok} t={dt_hi:.2f}s act_Z={p_hi[2]:+5.1f}mm lag={lag_hi}tk", flush=True)
            if not ok:
                return 2

            # 2) DOWN straight to APPROACH (+25mm)
            ok, act_ap, lag_ap, dt_ap = move_sync_settled(bus, ids, tk_ap, limits, speed=args.speed, acc=args.acc)
            p_tgt = kin.fk(kin.ticks_to_q(tk_ap[:5]))[:3, 3] * 1000.0
            p_act = kin.fk(kin.ticks_to_q(act_ap[:5]))[:3, 3] * 1000.0
            err_mm = float(np.linalg.norm(p_act - p_tgt))
            diffs = [a - t for a, t in zip(act_ap[:5], tk_ap[:5])]
            print(
                f"  [{pk}_HOVER +25] ok={ok} t={dt_ap:.2f}s | "
                f"tgt=({p_tgt[0]:+6.1f},{p_tgt[1]:+6.1f},{p_tgt[2]:+5.1f}) "
                f"act=({p_act[0]:+6.1f},{p_act[1]:+6.1f},{p_act[2]:+5.1f}) "
                f"err={err_mm:.2f}mm lag={lag_ap}tk d={diffs}",
                flush=True,
            )
            if not ok:
                return 2
            time.sleep(args.pause)

            # 3) UP straight back to SAFE_Z before next pocket!
            ok, _, lag_u, dt_u = move_sync_settled(bus, ids, tk_hi, limits, speed=args.speed, acc=args.acc)
            print(f"  [{pk}_UP   Z={args.safe_z_mm:.0f} ] ok={ok} t={dt_u:.2f}s lag={lag_u}tk", flush=True)
            if not ok:
                return 2

        ok, _, lag, dt = move_sync_settled(bus, ids, th, limits, speed=args.speed, acc=args.acc)
        print(f"  [TRANSIT_HIGH  (end)] ok={ok} t={dt:.2f}s lag={lag}tk", flush=True)
        print("JUMP_HOVER_4CORNERS_DONE", flush=True)
        return 0
    finally:
        bus.set_torque(ids, False)
        bus.close()


if __name__ == "__main__":
    raise SystemExit(main())
