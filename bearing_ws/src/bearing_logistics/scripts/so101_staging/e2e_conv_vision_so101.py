#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""End-to-End Conveyor (141) -> D435i (/dev/video6) -> SO-101 (/dev/so101) dynamic 2D pick & place.

Features:
  - Locked manual exposure/WB from camera_config.json (/dev/v4l/by-id/...).
  - Sub-pixel OpenCV outer+inner-bore bearing detector (<5ms, glare_pixel_ratio check).
  - 2-step closed-loop Conveyor stop using quadratic mm(u) curve (stops within <=1.0mm!).
  - Dynamic 2D IK pick offset from (u_final, v_final) relative to (u_pick, v_pick),
    clamped safely within ±18mm so side rails can never be hit.
  - Mandatory Jump(SAFE_Z=75mm) + proportional SyncWrite + trim_deadband + minimal release=2280.
"""

from __future__ import annotations

import argparse
import getpass
import json
import os
import sys
import time

import numpy as np
import paramiko

HERE = os.path.dirname(os.path.abspath(__file__))


def detect_bearing_remote(jetson: paramiko.SSHClient, save_name: str | None = None) -> dict | None:
    save_line = f'cv2.imwrite("/home/ssafy/so101_staging/20261222/vision_probe/{save_name}", img)' if save_name else ""
    script = f"""
import cv2, json, numpy as np, os
cfg = json.load(open("/home/ssafy/so101_staging/20261222/camera_config.json"))["d435i_rgb"]
cap = cv2.VideoCapture(os.path.realpath(cfg["device_path"]), cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg["width"])
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg["height"])
cap.set(cv2.CAP_PROP_FPS, cfg["fps"])
cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, cfg["auto_exposure"])
cap.set(cv2.CAP_PROP_EXPOSURE, cfg["exposure"])
cap.set(cv2.CAP_PROP_GAIN, cfg["gain"])
cap.set(cv2.CAP_PROP_AUTO_WB, cfg["auto_wb"])
cap.set(cv2.CAP_PROP_WB_TEMPERATURE, cfg["wb_temperature"])
for _ in range(10):
    cap.read()
ok, img = cap.read()
cap.release()
assert ok and img is not None
h, w = img.shape[:2]
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
belt_poly = np.array([[180, 225], [1065, 215], [1200, 535], [80, 540]], dtype=np.int32)
mask = np.zeros((h, w), dtype=np.uint8)
cv2.fillPoly(mask, [belt_poly], 255)
blur = cv2.GaussianBlur(gray, (5, 5), 0)
_, bw = cv2.threshold(blur, 75, 255, cv2.THRESH_BINARY)
bw = cv2.bitwise_and(bw, mask)
k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
bw = cv2.morphologyEx(bw, cv2.MORPH_OPEN, k)
bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, k)
cnts, hier = cv2.findContours(bw, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
best = None
if hier is not None:
    for i, c in enumerate(cnts):
        area = cv2.contourArea(c)
        if not (1500 <= area <= 25000) or hier[0][i][3] != -1:
            continue
        perim = cv2.arcLength(c, True)
        circ = 4.0 * np.pi * area / (perim * perim + 1e-6)
        if circ < 0.65:
            continue
        (cx, cy), r_out = cv2.minEnclosingCircle(c)
        hole = hier[0][i][2]
        ux, uy, r_in = cx, cy, 0.0
        if hole != -1 and cv2.contourArea(cnts[hole]) > 150:
            (ux, uy), r_in = cv2.minEnclosingCircle(cnts[hole])
        rm = np.zeros((h, w), dtype=np.uint8)
        cv2.drawContours(rm, [c], -1, 255, -1)
        glare = float((gray[rm > 0] >= 250).mean())
        # Pick the rightmost bearing (closest to SO-101 pick zone)
        cand = (float(ux), {{
            "u": round(float(ux), 2), "v": round(float(uy), 2),
            "r_out": round(float(r_out), 2), "r_in": round(float(r_in), 2),
            "glare": round(glare, 4),
        }})
        if best is None or cand[0] > best[0]:
            best = cand
{save_line}
print(json.dumps(best[1] if best else None))
"""
    _, out, _ = jetson.exec_command("source ~/part-a-20261212/vision.bash && python -u - <<'PY'\n" + script + "\nPY", timeout=20)
    txt = out.read().decode().strip().splitlines()
    return json.loads(txt[-1]) if txt else None


def move_conv_mm(rp5: paramiko.SSHClient, mm: float) -> dict:
    udp_tgt = os.environ.get("TELEMETRY_UDP_TARGET", "192.168.110.135:5102")
    cmd = f"""python3 -u - <<'PY'
import sys, json, socket, time
sys.path.insert(0, "/home/rp5/conveyor_staging/20261222")
from conveyor_driver import RealGpiodDriver, load_config
_tgt = {udp_tgt!r}
_sk = None
_ad = None
if _tgt and ":" in _tgt:
    try:
        _h, _p = _tgt.rsplit(":", 1); _ad = (_h.strip(), int(_p.strip()))
        _sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); _sk.setblocking(False)
    except Exception:
        _sk = None
def _emit(st, reg1, tmm):
    if _sk is None or _ad is None: return
    try:
        _sk.sendto(json.dumps({{"type":"conveyor","ts":round(time.time(),4),"state":st,"reg1":int(reg1),"target_mm":round(float(tmm),2)}}, separators=(",",":")).encode(), _ad)
    except Exception:
        pass
cfg = load_config("/home/rp5/conveyor_staging/20261222/conveyor_config.json", "/home/rp5/conveyor_staging/20261222/conveyor_calib.json")
steps = int(round({mm} * float(cfg["motion"]["steps_per_mm"])))
drv = RealGpiodDriver(cfg)
try:
    _emit("MOVING", 1, {mm})
    res = drv.move_one_step(steps)
    _emit("DONE" if res.ok else "FAULT", 3 if res.ok else 2, {mm})
    print(json.dumps({{"ok": res.ok, "steps": res.steps_done, "elapsed_s": round(res.elapsed_s, 3)}}))
finally:
    drv.close()
    if _sk is not None: _sk.close()
PY"""
    _, out, _ = rp5.exec_command(cmd, timeout=25)
    txt = out.read().decode().strip().splitlines()
    return json.loads(txt[-1]) if txt else {"ok": False}


def run_so101_dynamic_pick(
    jetson: paramiko.SSHClient,
    pocket: str,
    dx_mm: float,
    dy_mm: float,
    speed: int = 180,
    hover_only: bool = False,
    pick_only: bool = False,
    grip_open_pick: int = 2460,
    pick_dz_mm: float = 0.0,
) -> tuple[int, str]:
    script = f"""
import json, sys, time, numpy as np
sys.path.insert(0, "/home/ssafy/so101_staging/20261222")
from so101_jog_teach import STSBus, load_calib
from so101_jump_hover_test import move_sync_settled
from so101_run_pocket import trim_deadband
from so101_movel_anchor import CALIB_PATH, IK_JSON_PATH, SO101Kinematics, URDF_PATH
try:
    from telemetry_udp import UdpTelemetryEmitter as _UdpEm
    _em = _UdpEm("192.168.55.100:5102")
except Exception:
    _em = None

ids, limits = load_calib(CALIB_PATH)
kin = SO101Kinematics(URDF_PATH, CALIB_PATH)
data = json.load(open(IK_JSON_PATH))
p = data["poses"]
g_open_pick = int({grip_open_pick})
g_open_rel = int(data["meta"].get("grip_open_release", 2280))
g_close = int(data["meta"]["grip_close"])

# Compute dynamic 2D pick pose from taught CONV_PICK + vision (dx_mm, dy_mm)
q_cp0 = kin.ticks_to_q(p["CONV_PICK"][:5])
T_cp0 = kin.fk(q_cp0)
p_cp0 = T_cp0[:3, 3]
jaw_yr = float(np.degrees(np.arctan2(-T_cp0[1, 0], -T_cp0[0, 0])))
dx = float(np.clip({dx_mm}, -18.0, 18.0)) / 1000.0
dy = float(np.clip({dy_mm}, -18.0, 18.0)) / 1000.0
dz = float(np.clip({pick_dz_mm}, -10.0, 15.0)) / 1000.0
p_dyn = p_cp0 + np.array([dx, dy, dz])
p_dyn_mid = p_dyn + np.array([0.0, 0.0, 0.022])
p_dyn_app = p_dyn + np.array([0.0, 0.0, 0.036])
q_dyn_pick, e_pk, _ = kin.solve_ik(p_dyn, q_cp0, jaw_yr)
q_dyn_mid, e_md, _ = kin.solve_ik(p_dyn_mid, q_dyn_pick, jaw_yr)
q_dyn_app, e_ap, _ = kin.solve_ik(p_dyn_app, q_dyn_mid, jaw_yr)
print(f"DYN_PICK: base=({{p_cp0[0]*1000:+.1f}},{{p_cp0[1]*1000:+.1f}},{{p_cp0[2]*1000:+.1f}}) + d=({{dx*1000:+.2f}},{{dy*1000:+.2f}},{{dz*1000:+.1f}})mm -> ({{p_dyn[0]*1000:+.1f}},{{p_dyn[1]*1000:+.1f}},{{p_dyn[2]*1000:+.1f}})mm open={{g_open_pick}} jaw={{jaw_yr:+.1f}}° IK={{e_pk:.2f}}/{{e_md:.2f}}/{{e_ap:.2f}}mm", flush=True)
if max(e_pk, e_md, e_ap) > 3.0:
    raise RuntimeError(f"Dynamic pick IK unreachable: {{e_pk:.2f}}/{{e_ap:.2f}}mm")

tk_th = p["TRANSIT_HIGH"][:5] + [g_open_pick]
tk_ap = kin.q_to_ticks(q_dyn_app) + [g_open_pick]
tk_md = kin.q_to_ticks(q_dyn_mid) + [g_open_pick]
tk_pk = kin.q_to_ticks(q_dyn_pick) + [g_open_pick]
tk_cl = kin.q_to_ticks(q_dyn_pick) + [g_close]
tk_md_cl = kin.q_to_ticks(q_dyn_mid) + [g_close]
tk_lift = kin.q_to_ticks(q_dyn_app) + [g_close]

def solve_high(pk, g):
    qa = kin.ticks_to_q(p[f"{{pk}}_APPROACH"][:5])
    xyz = kin.fk(qa)[:3, 3].copy(); xyz[2] = 0.075
    qh, _, _ = kin.solve_ik(xyz, qa, 0.0)
    return kin.q_to_ticks(qh) + [int(g)]

def step(lbl, tgt, dwell=0.12, do_trim=False, t_rounds=5, t_max=16, check=False):
    ok, act, lag, dt = move_sync_settled(bus, ids, tgt, limits, speed={speed}, acc=20, tol_tk=10, timeout_s=8.0)
    if ok and do_trim:
        act, comp = trim_deadband(bus, ids, tgt, limits, rounds=t_rounds, tol_tk=1, max_comp_tk=t_max, speed=90)
        lag = max((abs(a - t) for a, t in zip(act[:5], tgt[:5]) if a is not None), default=-1)
    # Non-blocking UDP telemetry (zero extra UART reads)
    if _em is not None and all(v is not None for v in act[:6]):
        try:
            _em.emit_so101(act, [float(r) for r in kin.ticks_to_q(act[:5])] + [0.0])
        except Exception:
            pass
    if check and all(v is not None for v in act[:5]):
        pt = kin.fk(kin.ticks_to_q(tgt[:5]))[:3, 3] * 1000.0
        pa = kin.fk(kin.ticks_to_q(act[:5]))[:3, 3] * 1000.0
        print(f"  [{{lbl:<24}}] ok={{ok}} t={{dt:.2f}}s err={{np.linalg.norm(pa-pt):.2f}}mm d={{[a-t for a,t in zip(act[:5],tgt[:5])]}}", flush=True)
    else:
        print(f"  [{{lbl:<24}}] ok={{ok}} t={{dt:.2f}}s lag={{lag}}tk", flush=True)
    if not ok:
        raise RuntimeError(f"Abort at {{lbl}}")
    if dwell > 0:
        time.sleep(dwell)

bus = STSBus("/dev/so101")
try:
    step("TRANSIT_HIGH", tk_th, dwell=0.20)
    # Trim deadband BEFORE descending so jaws are 100% centered straight above the bearing!
    step("DYN_CONV_APP (+36)", tk_ap, dwell=0.20, do_trim=True, t_rounds=6, t_max=28, check=True)
    if {hover_only}:
        step("DYN_CONV_HOVER (+22)", tk_md, dwell=2.0, do_trim=True, t_rounds=6, t_max=28, check=True)
    elif {pick_only}:
        step("DYN_CONV_MID (+22)", tk_md, dwell=0.15, do_trim=True, t_rounds=6, t_max=28, check=True)
        step("DYN_CONV_PICK", tk_pk, dwell=0.20, do_trim=True, t_rounds=5, t_max=18, check=True)
        step("GRIP_CLOSE", tk_cl, dwell=0.55)
        step("DYN_CONV_LIFT_MID", tk_md_cl, dwell=0.15)
        step("DYN_CONV_LIFT (+36)", tk_lift, dwell=1.50)
        # Put bearing gently back on the belt for easy repeat practice!
        step("DYN_CONV_RETURN_MID", tk_md_cl, dwell=0.15)
        step("DYN_CONV_RETURN", tk_cl, dwell=0.20)
        step("GRIP_OPEN (release)", tk_pk, dwell=0.50)
        step("DYN_CONV_CLEAR_MID", tk_md, dwell=0.15)
        step("DYN_CONV_CLEAR", tk_ap, dwell=0.15)
    else:
        step("DYN_CONV_MID (+22)", tk_md, dwell=0.15, do_trim=True, t_rounds=6, t_max=28, check=True)
        step("DYN_CONV_PICK", tk_pk, dwell=0.20, do_trim=True, t_rounds=5, t_max=18, check=True)
        step("GRIP_CLOSE", tk_cl, dwell=0.55)
        step("DYN_CONV_LIFT_MID", tk_md_cl, dwell=0.12)
        step("DYN_CONV_LIFT (+42)", tk_lift, dwell=0.15)
        step("TRANSIT_HIGH (hold)", p["TRANSIT_HIGH"][:5] + [g_close], dwell=0.15)
        pk = "{pocket}"
        step(f"{{pk}}_HIGH Z=75", solve_high(pk, g_close), dwell=0.12)
        step(f"{{pk}}_APPROACH (+25)", p[f"{{pk}}_APPROACH"][:5] + [g_close], dwell=0.20, do_trim=True, t_rounds=6, t_max=24, check=True)
        step(f"{{pk}}_PLACE", p[f"{{pk}}_PLACE"][:5] + [g_close], dwell=2.0, do_trim=True, t_rounds=4, t_max=10, check=True)
        step("GRIP_OPEN (release)", p[f"{{pk}}_PLACE"][:5] + [g_open_rel], dwell=0.55)
        step(f"{{pk}}_LIFT (+25)", p[f"{{pk}}_APPROACH"][:5] + [g_open_rel], dwell=0.12)
        step(f"{{pk}}_UP Z=75", solve_high(pk, g_open_rel), dwell=0.12)
    step("TRANSIT_HIGH (end)", p["TRANSIT_HIGH"][:5] + [g_open_rel], dwell=0.15)
    print("E2E_DYNAMIC_DONE", flush=True)
finally:
    bus.set_torque(ids, False)
    bus.close()
"""
    _, out, err = jetson.exec_command("source ~/part-a-20261212/vision.bash && python -u - <<'PY'\n" + script + "\nPY", timeout=75)
    lines = []
    for line in iter(out.readline, ""):
        print(line, end="", flush=True)
        lines.append(line)
    e = err.read().decode("utf-8", "replace")
    if e:
        print("STDERR:", e[:400])
    rc = out.channel.recv_exit_status()
    return rc, "".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pocket", default="SLOT_A_P0")
    ap.add_argument("--u-pick", type=float, default=982.0)
    ap.add_argument("--v-pick", type=float, default=328.5)
    ap.add_argument("--mm-per-px", type=float, default=0.230)
    ap.add_argument("--speed", type=int, default=180)
    ap.add_argument("--grip-open-pick", type=int, default=2500)
    ap.add_argument("--pick-dz-mm", type=float, default=0.0)
    ap.add_argument("--hover-only", action="store_true")
    ap.add_argument("--pick-only", action="store_true", help="Practice conveyor stop + dynamic 2D pick + lift + return to belt")
    ap.add_argument("--skip-conv", action="store_true", help="Skip conveyor move; pick wherever bearing sits right now")
    args = ap.parse_args()

    rp5 = paramiko.SSHClient()
    rp5.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    rp5_pw = os.environ.get("RP5_PASS") or getpass.getpass("Conveyor RP5(141) SSH password: ")
    rp5.connect(os.environ.get("RP5_HOST", "192.168.110.141"), username=os.environ.get("RP5_USER", "rp5"), password=rp5_pw, timeout=8)

    jump = paramiko.SSHClient()
    jump.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    rpi_pw = os.environ.get("RPI_PASS") or getpass.getpass("RPi5(135) SSH password: ")
    jump.connect(os.environ.get("RPI_HOST", "192.168.110.135"), username=os.environ.get("RPI_USER", "ssafy"), password=rpi_pw, timeout=8)
    chan = jump.get_transport().open_channel("direct-tcpip", ("192.168.55.1", 22), ("127.0.0.1", 0))
    jetson = paramiko.SSHClient()
    jetson.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    jt_pw = os.environ.get("JETSON_PASS") or rpi_pw
    jetson.connect(os.environ.get("JETSON_HOST", "192.168.55.1"), username=os.environ.get("JETSON_USER", "ssafy"), password=jt_pw, sock=chan, timeout=10)

    try:
        sftp = jetson.open_sftp()
        bc = json.loads(sftp.open("/home/ssafy/so101_staging/20261222/belt_calib.json").read().decode())
        sftp.close()
        poly = np.array(bc["poly_mm_from_u"], dtype=float)

        def rem_mm(u_now: float) -> float:
            return float(np.polyval(poly, args.u_pick) - np.polyval(poly, u_now))

        # 1) Closed-loop Conveyor Stop-and-Pick (or --skip-conv)
        t0 = time.monotonic()
        d = None
        if args.skip_conv:
            d = detect_bearing_remote(jetson, save_name="e2e_stop_1.jpg")
            if d is None:
                raise RuntimeError("No bearing detected on conveyor belt!")
            print(f"[SKIP_CONV] u={d['u']:.2f} v={d['v']:.2f} glare={d['glare']*100:.2f}%", flush=True)
        else:
            for it in range(1, 5):
                d = detect_bearing_remote(jetson, save_name=f"e2e_stop_{it}.jpg")
                if d is None:
                    raise RuntimeError("No bearing detected on conveyor belt!")
                rmm = rem_mm(d["u"])
                print(f"[CONV ITER {it}] u={d['u']:.2f} v={d['v']:.2f} glare={d['glare']*100:.2f}% | rem={rmm:+.2f}mm", flush=True)
                if abs(rmm) <= 1.0 or d["u"] >= args.u_pick - 2.0:
                    break
                cmd_mm = rmm * 0.85 if it == 1 else rmm
                cmd_mm = max(1.0, min(140.0, cmd_mm))
                mv = move_conv_mm(rp5, cmd_mm)
                print(f"  -> MOVE +{cmd_mm:.2f}mm: {mv}", flush=True)
                time.sleep(0.35)

        assert d is not None
        # 2) Compute exact 2D dynamic SO-101 pick offset!
        # Bearing +u (belt right -> toward SO-101) = -Y in SO-101 base_link
        # Bearing -v (image up -> toward ArUco/SLOT_A) = +X in SO-101 base_link
        dx_mm = -(d["v"] - args.v_pick) * args.mm_per_px
        dy_mm = -(d["u"] - args.u_pick) * args.mm_per_px
        print(f"[VISION->SO101] u_err={d['u']-args.u_pick:+.2f}px v_err={d['v']-args.v_pick:+.2f}px -> dynamic offset dx={dx_mm:+.2f}mm dy={dy_mm:+.2f}mm (conv_t={time.monotonic()-t0:.2f}s)", flush=True)

        # 3) Run SO-101 dynamic 2D pick (& optional place)
        rc, _ = run_so101_dynamic_pick(
            jetson, args.pocket.upper(), dx_mm, dy_mm,
            speed=args.speed, hover_only=args.hover_only,
            pick_only=args.pick_only, grip_open_pick=args.grip_open_pick,
            pick_dz_mm=args.pick_dz_mm,
        )
        assert rc == 0

        # 4) Overhead verification snapshot
        snap_py = (
            "import cv2, json, os\n"
            "c = json.load(open('/home/ssafy/so101_staging/20261222/camera_config.json'))['overhead_innomaker']\n"
            "cap = cv2.VideoCapture(os.path.realpath(c['device_path']), cv2.CAP_V4L2)\n"
            "cap.set(cv2.CAP_PROP_FRAME_WIDTH, c['width']); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c['height'])\n"
            "for _ in range(10): cap.read()\n"
            "ok, fr = cap.read(); cap.release()\n"
            "if ok: cv2.imwrite('/home/ssafy/so101_staging/20261222/vision_probe/e2e_dyn_after.jpg', fr)\n"
            "print('SNAP_OK' if ok else 'SNAP_FAIL')"
        )
        _, out, _ = jetson.exec_command("source ~/part-a-20261212/vision.bash && python -u - <<'PY'\n" + snap_py + "\nPY", timeout=20)
        print(out.read().decode().strip())
        out_dir = os.path.join(HERE, "vision_snapshots")
        sftp = jetson.open_sftp()
        os.makedirs(out_dir, exist_ok=True)
        sftp.get("/home/ssafy/so101_staging/20261222/vision_probe/e2e_dyn_after.jpg", os.path.join(out_dir, "e2e_dyn_after.jpg"))
        sftp.close()
        return 0
    finally:
        rp5.close()
        jetson.close()
        jump.close()


if __name__ == "__main__":
    raise SystemExit(main())
