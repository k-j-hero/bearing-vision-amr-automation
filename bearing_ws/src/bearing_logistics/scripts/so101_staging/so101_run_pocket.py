#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Run SO-101 Pick -> Place (or --no-pick dry-place) with MANDATORY safety:
  1. Jump (SAFE_Z=+75mm) between pockets / stations (ZERO floor dipping).
  2. Proportional-speed SyncWrite (0x83, addr=42, 6B) so all 5 joints finish together.
  3. True settle wait (<=10tk OR stopped for 0.40s) + FK accuracy log.
  4. Optional closed-loop deadband trim (default ON at APPROACH/PLACE) to eliminate
     STS3215 P=16 static-friction error (pan +-3~4tk = 1.2~2.3mm!) on BOTH SLOT_A & SLOT_B.

Examples:
  python3 so101_run_pocket.py SLOT_A_P0
  python3 so101_run_pocket.py SLOT_A_P0 SLOT_A_P2 SLOT_A_P3 SLOT_B_P3 --no-pick --grip-tick 2208
  python3 so101_run_pocket.py NG_ZONE --hover-only --park-left90
  python3 so101_run_pocket.py NG_ZONE --park-left90
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from so101_jog_teach import STSBus, load_calib
from so101_jump_hover_test import move_sync_settled, sync_write_timed
from so101_movel_anchor import CALIB_PATH, IK_JSON_PATH, SO101Kinematics, TEACH_JSON_PATH, URDF_PATH
from so101_ng_router import (
    SO101_LEFT90_PAN_MAX_TICK,
    SO101_LEFT90_STANDBY_TICKS,
    check_so101_left90_safe,
    normalize_target_name,
    resolve_ng_poses,
)


def trim_deadband(
    bus: STSBus,
    ids: list[int],
    tgt6: list[int],
    limits: list[tuple[int, int]],
    rounds: int = 5,
    tol_tk: int = 1,
    max_comp_tk: int = 16,
    speed: int = 90,
) -> tuple[list[int], list[int]]:
    """Micro-trim STS3215 static-friction deadband (P=16, I=0) without overshoot."""
    clamped = [max(lo, min(hi, int(t))) for t, (lo, hi) in zip(tgt6, limits)]
    comp = [0, 0, 0, 0, 0]
    act = [bus.read_pos(sid) for sid in ids]
    for _ in range(rounds):
        if any(v is None for v in act[:5]):
            break
        err = [clamped[i] - act[i] for i in range(5)]
        if max(abs(e) for e in err) <= tol_tk:
            break
        cmd = list(clamped)
        for i in range(5):
            # Step 0.90x of remaining error, clamped to ±max_comp_tk total
            step_c = int(round(0.90 * err[i]))
            if step_c == 0 and abs(err[i]) > tol_tk:
                step_c = 1 if err[i] > 0 else -1
            comp[i] = max(-max_comp_tk, min(max_comp_tk, comp[i] + step_c))
            lo, hi = limits[i]
            cmd[i] = max(lo, min(hi, clamped[i] + comp[i]))
        sync_write_timed(bus, ids, cmd, [speed] * 5 + [speed])
        time.sleep(0.32)
        act = [bus.read_pos(sid) for sid in ids]
    return act, comp


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("pockets", nargs="+", help="SLOT_A_P0..P5, SLOT_B_P0..P5, or NG_ZONE (alias: NG)")
    ap.add_argument("--speed", type=int, default=200)
    ap.add_argument("--acc", type=int, default=20)
    ap.add_argument("--safe-z-mm", type=float, default=75.0)
    ap.add_argument("--pause", type=float, default=1.5, help="Pause seconds at PLACE pose (for visual check)")
    ap.add_argument("--no-trim", action="store_true", help="Disable closed-loop deadband trim at APPROACH/PLACE")
    ap.add_argument("--grip-open-pick", type=int, default=None, help="Gripper open tick for conveyor pick (default: meta.grip_open_pick or 2340)")
    ap.add_argument("--grip-open-release", type=int, default=None, help="Minimal gripper open tick for tray release (default: meta.grip_open_release or 2280)")
    ap.add_argument("--no-pick", action="store_true", help="Skip conveyor pick; Jump directly into PLACE for dry verification")
    ap.add_argument("--hover-only", action="store_true", help="Stop at APPROACH pose without descending to PLACE or releasing gripper")
    ap.add_argument("--park-left90", action="store_true", help="End at DEC-068 LEFT90 standby and verify encoder pan <= 1120")
    ap.add_argument("--grip-tick", type=int, default=None, help="Override gripper tick during --no-pick (default: grip_close)")
    ap.add_argument("--ik-json", default=IK_JSON_PATH)
    ap.add_argument("--teach-json", default=TEACH_JSON_PATH, help="Fallback teach JSON for NG_APPROACH / NG_ZONE poses")
    ap.add_argument("--calib", default=CALIB_PATH)
    ap.add_argument("--urdf", default=URDF_PATH)
    args = ap.parse_args()

    safe_z_m = args.safe_z_mm / 1000.0
    ids, limits = load_calib(args.calib)
    kin = SO101Kinematics(args.urdf, args.calib)
    data = json.load(open(args.ik_json, encoding="utf-8"))
    p = data["poses"]
    g_open_rel = int(args.grip_open_release) if args.grip_open_release is not None else int(data["meta"].get("grip_open_release", 2280))
    g_open_pick = int(args.grip_open_pick) if args.grip_open_pick is not None else int(data["meta"].get("grip_open_pick", 2340))
    g_close = int(data["meta"]["grip_close"])
    g_dry = int(args.grip_tick) if args.grip_tick is not None else g_close

    pockets = [normalize_target_name(x) for x in args.pockets]
    ng_poses: tuple[list[int], list[int], str] | None = None
    if "NG_ZONE" in pockets:
        teach_poses = None
        if os.path.exists(args.teach_json):
            teach_data = json.load(open(args.teach_json, encoding="utf-8"))
            teach_poses = teach_data.get("poses", teach_data)
        try:
            ng_poses = resolve_ng_poses(p, teach_poses)
            print(f"NG_ZONE source: {ng_poses[2]}", flush=True)
        except (KeyError, ValueError) as exc:
            print(f"ABORT: {exc}", flush=True)
            return 3

    for pk in pockets:
        if pk == "NG_ZONE":
            continue
        if f"{pk}_PLACE" not in p:
            raise SystemExit(f"Unknown pocket: {pk}")

    def get_pair(pk: str) -> tuple[list[int], list[int]]:
        if pk == "NG_ZONE":
            assert ng_poses is not None
            return ng_poses[0], ng_poses[1]
        return p[f"{pk}_APPROACH"], p[f"{pk}_PLACE"]

    def wg(pose, g: int) -> list[int]:
        out = list(pose)
        out[5] = int(g)
        return out

    def solve_high(pk: str, g: int) -> list[int]:
        app_pose, _ = get_pair(pk)
        qa = kin.ticks_to_q(app_pose[:5])
        xyz = kin.fk(qa)[:3, 3].copy()
        # Keep taught NG_APPROACH directly if it is already at or above SAFE_Z
        if pk == "NG_ZONE" and xyz[2] >= safe_z_m - 0.005:
            return wg(app_pose, g)
        xyz[2] = safe_z_m
        qh, err, _ = kin.solve_ik(xyz, qa, 0.0)
        if err > 2.0:
            raise RuntimeError(f"{pk} SAFE_Z={args.safe_z_mm:.0f}mm IK err={err:.2f}mm")
        tk_hi = kin.q_to_ticks(qh) + [int(g)]
        if pk == "NG_ZONE":
            # Preserve taught NG_APPROACH wrist_roll so far-side NG moves don't flip 90 deg
            tk_hi[4] = max(limits[4][0], min(limits[4][1], int(app_pose[4])))
        return tk_hi

    def step(
        bus: STSBus,
        label: str,
        tgt: list[int],
        check_err: bool = False,
        dwell: float = 0.12,
        do_trim: bool = False,
        trim_rounds: int = 5,
        trim_max_tk: int = 16,
    ) -> bool:
        ok, act, lag, dt = move_sync_settled(
            bus, ids, tgt, limits, speed=args.speed, acc=args.acc, tol_tk=10, timeout_s=8.0
        )
        comp_str = ""
        if ok and do_trim and not args.no_trim:
            act_pre = list(act)
            act, comp = trim_deadband(bus, ids, tgt, limits, rounds=trim_rounds, tol_tk=1, max_comp_tk=trim_max_tk, speed=90)
            if all(v is not None for v in act[:5]):
                lag = max(abs(a - t) for a, t in zip(act[:5], tgt[:5]))
            comp_str = f" trim={comp}"
            _ = act_pre
        if check_err and all(v is not None for v in act[:5]):
            pt = kin.fk(kin.ticks_to_q(tgt[:5]))[:3, 3] * 1000.0
            pa = kin.fk(kin.ticks_to_q(act[:5]))[:3, 3] * 1000.0
            err = float(np.linalg.norm(pa - pt))
            d5 = [a - t for a, t in zip(act[:5], tgt[:5])]
            print(
                f"  [{label:<24}] ok={ok} t={dt:.2f}s | "
                f"tgt=({pt[0]:+6.1f},{pt[1]:+6.1f},{pt[2]:+5.1f}) "
                f"act=({pa[0]:+6.1f},{pa[1]:+6.1f},{pa[2]:+5.1f}) "
                f"err={err:.2f}mm lag={lag}tk d={d5}{comp_str}",
                flush=True,
            )
        else:
            print(f"  [{label:<24}] ok={ok} t={dt:.2f}s lag={lag}tk{comp_str}", flush=True)
        if not ok:
            print(f"ABORT at {label}", flush=True)
            return False
        if dwell > 0:
            time.sleep(dwell)
        return True

    bus = STSBus("/dev/so101")
    t_all = time.monotonic()
    try:
        cur = [bus.read_pos(sid) for sid in ids]
        if any(v is None for v in cur):
            print("ERROR: failed reading servos")
            return 2
        q_cur = kin.ticks_to_q(cur[:5])
        p_cur = kin.fk(q_cur)[:3, 3].copy()
        print(f"START: tk={cur} FK=({p_cur[0]*1000:+.1f},{p_cur[1]*1000:+.1f},{p_cur[2]*1000:+.1f})mm", flush=True)

        # Safe vertical lift before any horizontal move
        if p_cur[2] < safe_z_m - 0.005:
            p_up = p_cur.copy()
            p_up[2] = safe_z_m
            q_up, err_up, _ = kin.solve_ik(p_up, q_cur, 0.0)
            if err_up <= 3.0:
                tk_up = kin.q_to_ticks(q_up) + [g_dry if args.no_pick else g_open_rel]
                tk_up[4] = max(limits[4][0], min(limits[4][1], int(cur[4])))
                if not step(bus, f"JUMP_UP_START Z={args.safe_z_mm:.0f}", tk_up):
                    return 2

        g_idle = g_dry if args.no_pick else g_open_rel
        if not step(bus, "TRANSIT_HIGH", wg(p["TRANSIT_HIGH"], g_idle), dwell=0.20):
            return 2

        for pk in pockets:
            if not args.no_pick:
                pick_seq = [
                    ("CONV_APPROACH (open)", wg(p["CONV_APPROACH"], g_open_pick), 0.15, False),
                    ("CONV_PICK (open)",     wg(p["CONV_PICK"], g_open_pick),     0.20, True),
                    ("GRIP_CLOSE",           wg(p["CONV_PICK"], g_close),         0.55, False),
                    ("CONV_LIFT (hold)",     wg(p["CONV_APPROACH"], g_close),     0.15, False),
                    ("TRANSIT_HIGH (hold)",  wg(p["TRANSIT_HIGH"], g_close),      0.15, False),
                ]
                for lbl, tgt, dw, dt_flag in pick_seq:
                    if not step(bus, lbl, tgt, dwell=dw, do_trim=dt_flag):
                        return 2
                g_work = g_close
            else:
                g_work = g_dry

            app_pose, place_pose = get_pair(pk)
            tk_hi = solve_high(pk, g_work)
            if not step(bus, f"{pk}_HIGH Z={args.safe_z_mm:.0f}", tk_hi, dwell=0.12):
                return 2
            if not step(
                bus,
                f"{pk}_APPROACH (+25)",
                wg(app_pose, g_work),
                check_err=True,
                dwell=args.pause if args.hover_only else 0.20,
                do_trim=True,
                trim_rounds=6,
                trim_max_tk=24,
            ):
                return 2

            if args.hover_only:
                g_lift = g_work
            else:
                if not step(bus, f"{pk}_PLACE", wg(place_pose, g_work), check_err=True, dwell=args.pause, do_trim=True, trim_rounds=4, trim_max_tk=10):
                    return 2

                if not args.no_pick:
                    if not step(bus, "GRIP_OPEN (release)", wg(place_pose, g_open_rel), dwell=0.55):
                        return 2
                    g_lift = g_open_rel
                else:
                    g_lift = g_dry

                if not step(bus, f"{pk}_LIFT (+25)", wg(app_pose, g_lift), dwell=0.12):
                    return 2

            if not step(bus, f"{pk}_UP Z={args.safe_z_mm:.0f}", solve_high(pk, g_lift), dwell=0.12):
                return 2

        if not step(bus, "TRANSIT_HIGH (end)", wg(p["TRANSIT_HIGH"], g_idle), dwell=0.15):
            return 2
        if args.park_left90:
            if not step(bus, "PARK_LEFT90 (DEC-068)", SO101_LEFT90_STANDBY_TICKS, dwell=0.15):
                return 2
            cur_end = [bus.read_pos(sid) for sid in ids]
            if not check_so101_left90_safe(cur_end):
                print(
                    f"ABORT: LEFT90 verify failed! pos={cur_end} (need pan <= {SO101_LEFT90_PAN_MAX_TICK})",
                    flush=True,
                )
                return 3
            print(f"SO101_PARKED_LEFT90_VERIFIED pos={cur_end}", flush=True)
        print(f"DONE {pockets} in {time.monotonic()-t_all:.2f}s", flush=True)
        return 0
    finally:
        bus.set_torque(ids, False)
        bus.close()


if __name__ == "__main__":
    raise SystemExit(main())
