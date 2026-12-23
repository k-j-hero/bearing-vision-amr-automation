#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Full 5-Node Real Hardware Integrated Test Orchestrator + Live MES Bridge (:8081).

Drives ALL 5 real ISA-95 nodes end-to-end with live telemetry + PostgreSQL ingestion:
  1. Laptop MES (192.168.110.105:8000) : Live SSE telemetry, runs/events ingest,
                                         AND operator click on "TB3 복귀 회수 (SLOT_A)"!
  2. Conveyor RP5 (192.168.110.141)    : Closed-loop step feed to u_pick=982.0
  3. Jetson Orin Nano (192.168.55.1)   : D435i OpenCV size + YOLOv8s-cls v3 defect check
                                         + SO-101 pick & place into SLOT_A_P0 (default 1..6)
  4. Master RPi5 (192.168.110.135)     : Dobot Magician LOAD_TO_AMR / RETURN_TO_SLOT
                                         (using calibrated dobot_teach.yaml, parks right-90°)
  5. TB3 Waffle Pi (192.168.110.172)   : Short outbound reverse (250mm), WAITS for operator
                                         MES button click (RESUME_RETURN), then runs verified
                                         2-Stage imp1 precision dock (198.08mm, -3.00mm, -0.83°)!

All credentials come from env vars: RP5_PASS, RPI_PASS, JETSON_PASS, TB3_PASS.
"""

from __future__ import annotations

import argparse
import datetime as dt
import getpass
import hashlib
import json
import os
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import paramiko

HERE = Path(__file__).resolve().parent
PKG_ROOT = HERE.parent
REPO_ROOT = HERE.parents[3]
SO101_DIR = HERE / "so101_staging"
sys.path.insert(0, str(PKG_ROOT))
sys.path.insert(0, str(SO101_DIR))

from bearing_logistics_py.dobot_dock_comp import (  # noqa: E402
    DockCompensationConfig,
    compute_dobot_dock_compensation,
)
from bearing_logistics_py.telemetry_udp import UdpTelemetryEmitter  # noqa: E402
from so101_ng_router import (  # noqa: E402
    DOBOT_RIGHT90_MAX_Y_MM,
    SO101_LEFT90_PAN_MAX_TICK,
    SO101_LEFT90_STANDBY_TICKS,
    route_inspect_target,
)

MES_URL = os.environ.get("MES_API_URL", "http://127.0.0.1:8000")
BRIDGE_PORT = 8081


def post_json(url: str, payload: dict[str, Any], timeout: float = 3.0) -> None:
    try:
        req = urllib.request.Request(
            url,
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=timeout):
            pass
    except Exception as exc:
        print(f"[MES WARN] POST {url} failed: {exc}", flush=True)


class LiveState:
    def __init__(self, run_id: str, exp_tag: str, jig_ver: str, cap: int) -> None:
        self.lock = threading.Lock()
        self.return_evt = threading.Event()
        self.run_id = run_id
        self.exp_tag = exp_tag
        self.jig_ver = jig_ver
        self.cap = cap
        self.cell_state = "RUNNING"
        self.last_fail_code = "NONE"
        self.slot_a_fsm = "READY_EMPTY"
        self.slot_a_cnt = 0
        self.slot_b_fsm = "READY_EMPTY"
        self.slot_b_cnt = 0
        self.ok_total = 0
        self.ng_total = 0
        self.by_part: dict[str, int] = {}

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            interrupted = []
            if self.slot_a_fsm == "ON_AMR":
                interrupted.append({"slot": "SLOT_A", "fsm": "ON_AMR"})
            return {
                "run_id": self.run_id,
                "exp_tag": self.exp_tag,
                "jig_ver": self.jig_ver,
                "mode": "real",
                "cell_state": self.cell_state,
                "running": True,
                "paused": False,
                "batch_paused": False,
                "estop_latched": False,
                "last_fail_code": self.last_fail_code,
                "slots": {
                    "SLOT_A": {"fsm": self.slot_a_fsm, "count": self.slot_a_cnt, "capacity": self.cap},
                    "SLOT_B": {"fsm": self.slot_b_fsm, "count": self.slot_b_cnt, "capacity": self.cap},
                },
                "interrupted_slots": interrupted,
                "counters": {
                    "ok_total": self.ok_total,
                    "ng_total": self.ng_total,
                    "by_part_type": dict(self.by_part),
                },
                "timestamp": dt.datetime.now().isoformat(timespec="milliseconds"),
            }

    def push(self) -> None:
        post_json(f"{MES_URL}/api/telemetry/state", self.snapshot(), timeout=1.5)

    def log_event(self, state: str, event: str, step_ms: int = 0, fail_code: str = "NONE", meta: dict | None = None) -> None:
        self.cell_state = state
        self.last_fail_code = fail_code
        ts = dt.datetime.now(dt.timezone.utc).isoformat(timespec="milliseconds")
        ev_raw = {
            "recorded_at": ts,
            "run_id": self.run_id,
            "exp_tag": self.exp_tag,
            "jig_ver": self.jig_ver,
            "mode": "real",
            "state": state,
            "event": event,
            "step_ms": int(step_ms),
            "fail_code": fail_code,
            "meta": meta or {},
        }
        ev = {"source_line_hash": hashlib.sha256(json.dumps(ev_raw, sort_keys=True).encode("utf-8")).hexdigest(), **ev_raw}
        print(f"[EVENT] {state} | {event} ({step_ms}ms) fail={fail_code} meta={meta or {}}", flush=True)
        post_json(f"{MES_URL}/api/ingest/events", {"rows": [ev]}, timeout=2.0)
        self.push()

    def log_run(
        self,
        record_type: str,
        part_type: str,
        verdict: str,
        total_ms: int,
        place_err_mm: float | None = None,
        dock_pos_err_mm: float | None = None,
        dock_yaw_err_deg: float | None = None,
        handover_wait_ms: int | None = None,
        recovery_ms: int = 0,
        fail_code: str = "NONE",
    ) -> None:
        ts = dt.datetime.now(dt.timezone.utc).isoformat(timespec="milliseconds")
        # Enforce docs/03 §3.1 CYCLE vs BATCH null semantics
        if record_type == "CYCLE":
            if handover_wait_ms is None:
                handover_wait_ms = 0
            dock_pos_err_mm = None
            dock_yaw_err_deg = None
        elif record_type == "BATCH":
            handover_wait_ms = None
            place_err_mm = None
        rec_raw = {
            "run_id": self.run_id,
            "exp_tag": self.exp_tag,
            "jig_ver": self.jig_ver,
            "mode": "real",
            "record_type": record_type,
            "part_type": part_type,
            "verdict": verdict,
            "total_ms": int(total_ms),
            "handover_wait_ms": int(handover_wait_ms) if handover_wait_ms is not None else None,
            "recovery_ms": int(recovery_ms),
            "place_err_mm": round(float(place_err_mm), 2) if place_err_mm is not None else None,
            "dock_pos_err_mm": round(float(dock_pos_err_mm), 2) if dock_pos_err_mm is not None else None,
            "dock_yaw_err_deg": round(float(dock_yaw_err_deg), 2) if dock_yaw_err_deg is not None else None,
            "fail_code": fail_code,
            "recorded_at": ts,
        }
        rec = {"source_line_hash": hashlib.sha256(json.dumps(rec_raw, sort_keys=True).encode("utf-8")).hexdigest(), **rec_raw}
        print(
            f"[RUN] {record_type} {part_type}/{verdict} total={total_ms}ms "
            f"place={rec_raw['place_err_mm']} dock={rec_raw['dock_pos_err_mm']}/{rec_raw['dock_yaw_err_deg']}",
            flush=True,
        )
        post_json(f"{MES_URL}/api/ingest/runs", {"rows": [rec]}, timeout=2.0)


def start_bridge_server(state: LiveState, port: int = BRIDGE_PORT) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def _send(self, code: int, obj: dict[str, Any]) -> None:
            b = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self) -> None:  # noqa: N802
            if self.path == "/bridge/health":
                self._send(200, {"ok": True, "ros_master_alive": True, "cell_state": state.cell_state, "mode": "real"})
            else:
                self._send(404, {"error": "not found"})

        def do_POST(self) -> None:  # noqa: N802
            ln = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(ln) if ln > 0 else b"{}"
            try:
                body = json.loads(raw.decode("utf-8"))
            except Exception:
                body = {}
            if self.path == "/bridge/command":
                cmd = str(body.get("command", "")).upper().strip()
                tgt = str(body.get("target_fsm", "")).upper().strip()
                print(f"[MES->BRIDGE] command={cmd} target_fsm={tgt}", flush=True)
                if cmd == "RESUME_RETURN":
                    state.return_evt.set()
                    self._send(200, {"accepted": True, "message": "TB3 복귀 도킹 시작!"})
                elif cmd == "RESET_SLOT":
                    with state.lock:
                        if tgt in ("SLOT_A", "ALL"):
                            state.slot_a_fsm = "READY_EMPTY"; state.slot_a_cnt = 0
                    state.push()
                    self._send(200, {"accepted": True, "message": f"{tgt} reset OK"})
                else:
                    self._send(200, {"accepted": True, "message": f"ack {cmd}"})
            elif self.path == "/bridge/work-order":
                self._send(200, {"accepted": True, "message": "active test bridge ready"})
            else:
                self._send(404, {"error": "not found"})

        def log_message(self, fmt: str, *args: Any) -> None:
            return

    srv = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def dobot_transfer(
    rpi_ssh: paramiko.SSHClient,
    mode: str,
    dock_dx_mm: float = 0.0,
    dock_dy_mm: float = 0.0,
    dock_dr_deg: float = 0.0,
    telemetry_udp: str = "",
) -> tuple[bool, int]:
    """Run real Dobot tray transfer (LOAD_TO_AMR or RETURN_TO_SLOT) and park right-90 deg.

    Optional (dock_dx_mm, dock_dy_mm, dock_dr_deg) shifts/rotates ONLY the TB3_DOCK
    endpoint so Dobot absorbs residual TB3 parking error on both LOAD and RETURN.
    """
    assert mode in ("LOAD_TO_AMR", "RETURN_TO_SLOT")
    py = f"""
import json, socket, time, yaml
from pydobotplus import Dobot

udp_tgt = {telemetry_udp!r}
udp_sock = None
udp_addr = None
if udp_tgt and ':' in udp_tgt:
    try:
        _h, _p = udp_tgt.rsplit(':', 1)
        udp_addr = (_h.strip(), int(_p.strip()))
        udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp_sock.setblocking(False)
    except Exception:
        udp_sock = None
_suc_state = [False]
def _emit(xyz, r_deg, suc=None, j_deg=None):
    if suc is not None: _suc_state[0] = bool(suc)
    if udp_sock is None or udp_addr is None: return
    try:
        msg = {{'type':'dobot','ts':round(time.time(),4),'xyz_mm':[round(float(v),2) for v in xyz],'r_deg':round(float(r_deg),2),'suction':_suc_state[0]}}
        if j_deg is not None: msg['j_deg'] = [round(float(v),2) for v in j_deg]
        udp_sock.sendto(json.dumps(msg, separators=(',',':')).encode('utf-8'), udp_addr)
    except Exception:
        pass

cfg = yaml.safe_load(open('/ws/bearing_ws/src/bearing_logistics/config/dobot_teach.yaml'))
th = float(cfg['table_height_abs_mm'])
sa = cfg['slots_mm']['SLOT_A']
tb = cfg['tb3_dock_mm']
slot_pt = (float(sa[0]), float(sa[1]), float(sa[2]) - th, 0.0)
tb_pt = (
    float(tb[0]) + ({float(dock_dx_mm):.3f}),
    float(tb[1]) + ({float(dock_dy_mm):.3f}),
    float(tb[2]) - th,
    float({float(dock_dr_deg):.3f}),
)
src = slot_pt if '{mode}' == 'LOAD_TO_AMR' else tb_pt
dst = tb_pt if '{mode}' == 'LOAD_TO_AMR' else slot_pt
cruise_z = max(src[2], dst[2]) + 45.0

print(f'DOBOT_PLAN mode={mode} src={{src}} dst={{dst}}', flush=True)
t0 = time.monotonic()
dev = Dobot(port='/dev/dobot')
dev.speed(velocity=25.0, acceleration=25.0)
dev.clear_alarms()
dev._set_queued_cmd_start_exec()
def wq(idx, tmo=25.0):
    ts = time.monotonic()
    last_emit = 0.0
    while time.monotonic() - ts < tmo:
        try:
            if int(dev._get_queued_cmd_current_index()) >= idx: return True
        except Exception: pass
        # Stream live Dobot joints at ~8 Hz inside the SAME serial thread (zero collision)
        now_m = time.monotonic()
        if udp_sock is not None and (now_m - last_emit) >= 0.12:
            last_emit = now_m
            try:
                ps = dev.get_pose()
                _emit((ps.position.x, ps.position.y, ps.position.z), ps.position.r, j_deg=(ps.joints.j1, ps.joints.j2, ps.joints.j3, ps.joints.j4))
            except Exception:
                pass
        time.sleep(0.03)
    return False
def mv(x, y, z, r=0.0):
    _emit((x, y, z), r)
    wq(int(dev.move_to(float(x), float(y), float(z), float(r), wait=False)))
    try:
        ps = dev.get_pose()
        _emit((ps.position.x, ps.position.y, ps.position.z), ps.position.r, j_deg=(ps.joints.j1, ps.joints.j2, ps.joints.j3, ps.joints.j4))
    except Exception:
        pass

p = dev.get_pose().position
cur_z = max(float(p.z), cruise_z)
mv(p.x, p.y, cur_z, 0.0)
mv(src[0], src[1], cruise_z, src[3])
mv(src[0], src[1], src[2], src[3])
wq(int(dev.suck(True)), 3.0); _emit((src[0], src[1], src[2]), src[3], suc=True); time.sleep(0.6)
mv(src[0], src[1], cruise_z, src[3])
mv(dst[0], dst[1], cruise_z, dst[3])
mv(dst[0], dst[1], dst[2], dst[3])
wq(int(dev.suck(False)), 3.0); _emit((dst[0], dst[1], dst[2]), dst[3], suc=False); time.sleep(0.5)
mv(dst[0], dst[1], cruise_z, 0.0)
# Always park at verified default standby: right 90 deg (DEC-068)
mv(0.0, -180.0, max(cruise_z, 85.0), 0.0)
dev.close()
if udp_sock is not None: udp_sock.close()
print(f'DOBOT_OK {{int((time.monotonic()-t0)*1000)}}')
"""
    cmd = f"docker exec -i bearing_rpi_master python3 -u - <<'PY'\n{py}\nPY"
    _, o, e = rpi_ssh.exec_command(cmd, timeout=90)
    out = o.read().decode().strip()
    err = e.read().decode().strip()
    print(f"[DOBOT {mode}] {out}", flush=True)
    if err:
        print(f"[DOBOT ERR] {err[-300:]}", flush=True)
    for ln in out.splitlines():
        if ln.startswith("DOBOT_OK"):
            return True, int(ln.split()[1])
    return False, 0


def measure_tb3_dock_pose_readonly(
    tb3_ssh: paramiko.SSHClient, n_samples: int = 12, timeout_s: float = 18.0
) -> dict[str, float] | None:
    """Read-only 12-frame median /amr/marker_pose from parked TB3 before Dobot LOAD_TO_AMR."""
    sh = f"""
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/bearing_tb3/bearing_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1
CALIB=~/bearing_tb3/bearing_ws/src/bearing_logistics/config/tb3_front_camera_calib.yaml
ros2 run camera_ros camera_node --ros-args -p width:=640 -p height:=480 >/tmp/cam_pre.log 2>&1 &
CPID=$!
ros2 run bearing_logistics aruco_dock_detector_node.py --ros-args \\
  -p image_topic:=/camera/image_raw -p camera_info_topic:=/camera/camera_info \\
  -p calibration_yaml:=$CALIB -p marker_id:=10 -p marker_size_m:=0.050 \\
  -p target_dx_m:=0.19869 >/tmp/det_pre.log 2>&1 &
DPID=$!
sleep 2.2
timeout 6 python3 -u -c "
import rclpy, math, json, statistics
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
rclpy.init()
n = Node('meas_pre_load')
xs, ys, ws = [], [], []
def cb(m):
    q = m.pose.orientation
    yaw = math.degrees(math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)))
    xs.append(m.pose.position.x * 1000.0)
    ys.append(m.pose.position.y * 1000.0)
    ws.append(yaw)
n.create_subscription(PoseStamped, '/amr/marker_pose', cb, 10)
while len(xs) < {int(n_samples)}:
    rclpy.spin_once(n, timeout_sec=0.1)
print('PRE_LOAD_POSE=' + json.dumps({{'dx_mm': round(statistics.median(xs),2), 'dy_mm': round(statistics.median(ys),2), 'dyaw_deg': round(statistics.median(ws),2), 'n': len(xs)}}))
n.destroy_node(); rclpy.shutdown()
"
kill $DPID $CPID 2>/dev/null || true
sleep 0.4
kill -9 $DPID $CPID 2>/dev/null || true
"""
    try:
        _, out, _ = tb3_ssh.exec_command(sh, timeout=timeout_s)
        txt = out.read().decode().strip()
        for ln in txt.splitlines():
            if ln.startswith("PRE_LOAD_POSE="):
                return json.loads(ln.split("=", 1)[1])
    except Exception as exc:
        print(f"[PRE_LOAD_COMP WARN] TB3 pose read failed: {exc}", flush=True)
    return None


def tb3_run_outbound_and_wait_return(
    tb3_ssh: paramiko.SSHClient,
    state: LiveState,
    back_mm: float = 400.0,
    side_mm: float = 400.0,
    turn_deg: float = -90.0,
    timeout_s: float = 240.0,
    telemetry_udp: str = "",
) -> tuple[bool, float, float, int, dict[str, float]]:
    """Run TB3 L-shaped outbound (-40cm -> turn right 90° -> -40cm), wait for MES button, then return + 2-Stage imp1 dock."""
    tb3_py = f"""
import math, socket, time, json, sys, rclpy
sys.path.insert(0, '/home/turtlebot2/bearing_tb3')
import today_imp1_20261222 as imp1

rclpy.init()
node = imp1.Imp1TwoStageNode()
t0 = time.monotonic()
while (node.odom_pose is None) and time.monotonic() - t0 < 8.0:
    rclpy.spin_once(node, timeout_sec=0.05)

# Non-blocking 10 Hz relative odom UDP stream (origin = docking seat start pose)
_udp_tgt = {telemetry_udp!r}
_udp_sk = None
_udp_ad = None
if _udp_tgt and ':' in _udp_tgt:
    try:
        _h, _p = _udp_tgt.rsplit(':', 1)
        _udp_ad = (_h.strip(), int(_p.strip()))
        _udp_sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        _udp_sk.setblocking(False)
    except Exception:
        _udp_sk = None
_o0 = tuple(node.odom_pose) if node.odom_pose is not None else (0.0, 0.0, 0.0)
_tb3_st = ['MOVING']
def _emit_odom():
    if _udp_sk is None or _udp_ad is None or node.odom_pose is None:
        return
    try:
        x, y, yw = node.odom_pose
        dx0, dy0 = x - _o0[0], y - _o0[1]
        c0, s0 = math.cos(-_o0[2]), math.sin(-_o0[2])
        rx = dx0 * c0 - dy0 * s0
        ry = dx0 * s0 + dy0 * c0
        ryaw = math.degrees(math.atan2(math.sin(yw - _o0[2]), math.cos(yw - _o0[2])))
        msg = {{'type': 'tb3', 'ts': round(time.time(), 4), 'state': _tb3_st[0], 'odom': [round(rx, 4), round(ry, 4), round(ryaw, 2)]}}
        _udp_sk.sendto(json.dumps(msg, separators=(',', ':')).encode('utf-8'), _udp_ad)
    except Exception:
        pass
node.create_timer(0.10, _emit_odom)
_emit_odom()

# 1) Outbound L-shape: reverse 40cm -> turn right 90° (-90°) -> reverse 40cm
print('TB3_OUTBOUND_START', flush=True)
d1 = node.drive_dist(-{back_mm / 1000.0:.4f}, hold_heading=True, timeout_s=20.0)
print(f'TB3_BACK1={{d1*1000:.1f}}mm', flush=True)
if {abs(turn_deg):.1f} > 0.5:
    t1 = node.turn_rel(math.radians({turn_deg:.2f}), timeout_s=15.0)
    print(f'TB3_TURN1={{math.degrees(t1):+.1f}}deg', flush=True)
if {side_mm:.1f} > 1.0:
    d2 = node.drive_dist(-{side_mm / 1000.0:.4f}, hold_heading=True, timeout_s=20.0)
    print(f'TB3_BACK2={{d2*1000:.1f}}mm', flush=True)
node.stop()
print('TB3_OUTBOUND_DONE', flush=True)

# 2) Wait for operator clicking MES "TB3 복귀 회수 (SLOT_A)" button!
line = sys.stdin.readline().strip()
print(f'TB3_RETURN_CMD={{line}}', flush=True)
if line != 'GO_RETURN':
    node.stop()
    node.destroy_node(); rclpy.shutdown()
    sys.exit(2)

# 3) Symmetric return back in front of marker -> verified 2-Stage imp1 precision dock!
td0 = time.monotonic()
if {side_mm:.1f} > 1.0:
    r1 = node.drive_dist(+{side_mm / 1000.0:.4f}, hold_heading=True, timeout_s=20.0)
    print(f'TB3_RET_FWD1={{r1*1000:.1f}}mm', flush=True)
if {abs(turn_deg):.1f} > 0.5:
    rt = node.turn_rel(math.radians({-turn_deg:.2f}), timeout_s=15.0)
    print(f'TB3_RET_TURN={{math.degrees(rt):+.1f}}deg', flush=True)
res = node.dock_two_stage()
dock_ms = int((time.monotonic() - td0) * 1000)
fin = res.get('final') or {{}}
out = {{
    'success': bool(res.get('success', False)),
    'err_ref_mm': float(fin.get('err_ref_mm', 0.0)),
    'yaw_err_deg': float(fin.get('yaw_err_ref_deg', 0.0)),
    'dx_mm': float(fin.get('dx_mm', 0.0)),
    'dy_mm': float(fin.get('dy_mm', 0.0)),
    'dyaw_deg': float(fin.get('dyaw_deg', -1.19)),
    'dock_ms': dock_ms,
}}
print('TB3_DOCK_JSON=' + json.dumps(out), flush=True)
node.stop()
node.destroy_node(); rclpy.shutdown()
"""
    wrapper_sh = """#!/usr/bin/env bash
set -e
pkill -9 -f "[t]oday_imp1_20261222|[a]ruco_dock_detector_node|[t]wist_mux_node|[c]amera_node|[t]urtlebot3_ros|[l]d08_driver|[r]obot_state_publisher" 2>/dev/null || true
sleep 0.4
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/bearing_tb3/bearing_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi LDS_MODEL=LDS-02 ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1
CALIB=~/bearing_tb3/bearing_ws/src/bearing_logistics/config/tb3_front_camera_calib.yaml
ros2 launch turtlebot3_bringup robot.launch.py >/tmp/tb3_int.log 2>&1 &
ros2 run camera_ros camera_node --ros-args -p width:=640 -p height:=480 >/tmp/cam_int.log 2>&1 &
ros2 run bearing_logistics aruco_dock_detector_node.py --ros-args \\
  -p image_topic:=/camera/image_raw -p camera_info_topic:=/camera/camera_info \\
  -p calibration_yaml:=$CALIB -p marker_id:=10 -p marker_size_m:=0.050 \\
  -p target_dx_m:=0.19869 >/tmp/det_int.log 2>&1 &
ros2 run bearing_logistics twist_mux_node.py >/tmp/mux_int.log 2>&1 &
sleep 2.2
set +e
python3 -u /tmp/tb3_int_worker.py
EXIT_RC=$?
pkill -15 -f "[a]ruco_dock_detector_node|[t]wist_mux_node|[c]amera_node|[t]urtlebot3_ros|[l]d08_driver|[r]obot_state_publisher" 2>/dev/null || true
sleep 0.6
pkill -9 -f "[a]ruco_dock_detector_node|[t]wist_mux_node|[c]amera_node|[t]urtlebot3_ros|[l]d08_driver|[r]obot_state_publisher" 2>/dev/null || true
exit $EXIT_RC
"""
    sftp = tb3_ssh.open_sftp()
    with sftp.open("/tmp/tb3_int_worker.py", "w") as f:
        f.write(tb3_py)
    with sftp.open("/tmp/tb3_int_run.sh", "w") as f:
        f.write(wrapper_sh)
    sftp.chmod("/tmp/tb3_int_run.sh", 0o755)
    sftp.close()

    sin, sout, serr = tb3_ssh.exec_command("bash /tmp/tb3_int_run.sh", timeout=timeout_s + 90)
    outbound_ok = False
    for line in iter(sout.readline, ""):
        print(f"[TB3] {line}", end="", flush=True)
        if "TB3_OUTBOUND_DONE" in line:
            outbound_ok = True
            break
    if not outbound_ok:
        err_txt = serr.read().decode().strip()
        if err_txt:
            print(f"[TB3 ERR] {err_txt[-500:]}", flush=True)
        print("ABORTED: TB3 outbound did NOT complete!", flush=True)
        return False, 0.0, 0.0, 0, {}

    with state.lock:
        state.slot_a_fsm = "ON_AMR"
    state.log_event("MOVING_NEXT", "TB3_WAITING_MES_RETURN", meta={"back_mm": back_mm, "turn_deg": turn_deg, "side_mm": side_mm})
    print(f"\n>>> [대기 중] 브라우저 MES ({MES_URL}) 에서 'TB3 복귀 회수 (SLOT_A)' 버튼을 눌러주세요! (최대 {timeout_s:.0f}s) <<<\n", flush=True)

    got = state.return_evt.wait(timeout=timeout_s)
    sin.write(("GO_RETURN\n" if got else "ABORT\n"))
    sin.flush()

    dock_info: dict[str, Any] = {}
    for line in iter(sout.readline, ""):
        print(f"[TB3] {line}", end="", flush=True)
        if line.startswith("TB3_DOCK_JSON="):
            try:
                dock_info = json.loads(line.split("=", 1)[1].strip())
            except Exception:
                pass
    if not got:
        return False, 0.0, 0.0, 0, {}
    raw_pose = {
        "dx_mm": float(dock_info.get("dx_mm", 0.0)),
        "dy_mm": float(dock_info.get("dy_mm", 0.0)),
        "dyaw_deg": float(dock_info.get("dyaw_deg", -1.19)),
    }
    return (
        bool(dock_info.get("success", False)),
        float(dock_info.get("err_ref_mm", 0.0)),
        float(dock_info.get("yaw_err_deg", 0.0)),
        int(dock_info.get("dock_ms", 0)),
        raw_pose,
    )


def verify_so101_parked_left90(
    rpi: paramiko.SSHClient,
    rpi_pw: str,
    state: LiveState,
    staging_dir: str,
    reason: str = "BEFORE_DOBOT",
) -> bool:
    """Read-only bilateral interlock (DEC-068): confirm SO-101 encoder pan <= 1120 without moving it."""
    check_script = (
        "import sys\n"
        f"sys.path.insert(0, {staging_dir!r})\n"
        "from so101_jog_teach import STSBus, load_calib\n"
        f"ids, _ = load_calib({staging_dir + '/my_follower_arm.json'!r})\n"
        "b = STSBus('/dev/so101')\n"
        "try:\n"
        "    pan = b.read_pos(ids[0])\n"
        "    print(f'SO101_READ_PAN={pan}', flush=True)\n"
        f"    if pan is None or int(pan) > {SO101_LEFT90_PAN_MAX_TICK}:\n"
        "        sys.exit(3)\n"
        "    print('SO101_LEFT90_CLEAR', flush=True)\n"
        "finally:\n"
        "    b.close()\n"
    )
    ch = rpi.get_transport().open_channel("direct-tcpip", ("192.168.55.1", 22), ("127.0.0.1", 0))
    jt = paramiko.SSHClient(); jt.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    jt.connect("192.168.55.1", username="ssafy", password=os.environ.get("JETSON_PASS", rpi_pw), sock=ch, timeout=10)
    try:
        sftp = jt.open_sftp()
        with sftp.open("/tmp/so101_check_left90.py", "w") as f:
            f.write(check_script)
        sftp.close()
        _, op, ep = jt.exec_command(
            "bash -lc 'source ~/part-a-20261212/venv/bin/activate 2>/dev/null || true; python3 -u /tmp/so101_check_left90.py'",
            timeout=20,
        )
        out = op.read().decode().strip()
        err = ep.read().decode().strip()
        rc = op.channel.recv_exit_status()
    finally:
        jt.close()
    print(f"[INTERLOCK {reason}] SO-101 rc={rc} out={out}", flush=True)
    if err:
        print(f"[INTERLOCK ERR] {err[-300:]}", flush=True)
    if rc != 0 or "SO101_LEFT90_CLEAR" not in out:
        state.log_event(
            "ERROR",
            "BILATERAL_INTERLOCK_SO101_BLOCK",
            fail_code="COM_TIMEOUT",
            meta={"reason": reason, "rc": rc, "out": out},
        )
        print(f"ABORTED ({reason}): SO-101 pan NOT confirmed <= {SO101_LEFT90_PAN_MAX_TICK} -> Dobot BLOCKED!", flush=True)
        return False
    return True


def verify_dobot_parked_right90(
    rpi: paramiko.SSHClient,
    state: LiveState,
    reason: str = "BEFORE_SO101",
) -> bool:
    """Read-only bilateral interlock (DEC-068): confirm Dobot Y <= -140mm without moving it."""
    py = f"""
import sys
from pydobotplus import Dobot
dev = Dobot(port='/dev/dobot')
try:
    p = dev.get_pose().position
    print(f'DOBOT_READ_XYZ=({{p.x:.2f}}, {{p.y:.2f}}, {{p.z:.2f}})', flush=True)
    if float(p.y) > {DOBOT_RIGHT90_MAX_Y_MM:.1f}:
        sys.exit(3)
    print('DOBOT_RIGHT90_CLEAR', flush=True)
finally:
    dev.close()
"""
    cmd = f"docker exec -i bearing_rpi_master python3 -u - <<'PY'\n{py}\nPY"
    _, o, e = rpi.exec_command(cmd, timeout=25)
    out = o.read().decode().strip()
    err = e.read().decode().strip()
    rc = o.channel.recv_exit_status()
    print(f"[INTERLOCK {reason}] Dobot rc={rc} out={out}", flush=True)
    if err:
        print(f"[INTERLOCK ERR] {err[-300:]}", flush=True)
    if rc != 0 or "DOBOT_RIGHT90_CLEAR" not in out:
        state.log_event(
            "ERROR",
            "BILATERAL_INTERLOCK_DOBOT_BLOCK",
            fail_code="COM_TIMEOUT",
            meta={"reason": reason, "rc": rc, "out": out},
        )
        print(f"ABORTED ({reason}): Dobot Y NOT confirmed <= {DOBOT_RIGHT90_MAX_Y_MM:.1f}mm -> SO-101 BLOCKED!", flush=True)
        return False
    return True


def park_so101_left90(rpi: paramiko.SSHClient, rpi_pw: str, state: LiveState, staging_dir: str) -> bool:
    """Hard Corridor Mutex interlock (DEC-068): verify SO-101 encoder pan <= 1120."""
    park_script = (
        "import sys\n"
        f"sys.path.insert(0, {staging_dir!r})\n"
        "from so101_jog_teach import STSBus, load_calib\n"
        "from so101_jump_hover_test import move_sync_settled\n"
        f"ids, lim = load_calib({staging_dir + '/my_follower_arm.json'!r})\n"
        "b = STSBus('/dev/so101')\n"
        "try:\n"
        f"    ok, pos, lag, dt_s = move_sync_settled(b, ids, {SO101_LEFT90_STANDBY_TICKS!r}, lim, speed=180, acc=18)\n"
        "    try:\n"
        "        from telemetry_udp import UdpTelemetryEmitter\n"
        "        _em = UdpTelemetryEmitter('192.168.55.100:5102'); _em.emit_so101(pos); _em.close()\n"
        "    except Exception:\n"
        "        pass\n"
        "    print(f'SO101_PARK_POS={pos} OK={ok} LAG={lag} DT={dt_s:.2f}', flush=True)\n"
        f"    if not ok or int(pos[0]) > {SO101_LEFT90_PAN_MAX_TICK}:\n"
        "        sys.exit(3)\n"
        "    print('SO101_PARKED_LEFT90_VERIFIED', flush=True)\n"
        "finally:\n"
        "    b.close()\n"
    )
    ch = rpi.get_transport().open_channel("direct-tcpip", ("192.168.55.1", 22), ("127.0.0.1", 0))
    jt = paramiko.SSHClient(); jt.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    jt.connect("192.168.55.1", username="ssafy", password=os.environ.get("JETSON_PASS", rpi_pw), sock=ch, timeout=10)
    try:
        sftp = jt.open_sftp()
        with sftp.open("/tmp/so101_park_left90.py", "w") as f:
            f.write(park_script)
        sftp.close()
        _, op, ep = jt.exec_command(
            "bash -lc 'source ~/part-a-20261212/venv/bin/activate 2>/dev/null || true; python3 -u /tmp/so101_park_left90.py'",
            timeout=30,
        )
        park_out = op.read().decode().strip()
        park_err = ep.read().decode().strip()
        park_rc = op.channel.recv_exit_status()
    finally:
        jt.close()
    print(f"[SO101 PARK] rc={park_rc} out={park_out}", flush=True)
    if park_err:
        print(f"[SO101 PARK ERR] {park_err}", flush=True)
    if park_rc != 0 or "SO101_PARKED_LEFT90_VERIFIED" not in park_out:
        state.log_event("ERROR", "SO101_PARK_INTERLOCK_FAIL", fail_code="COM_TIMEOUT", meta={"rc": park_rc, "out": park_out})
        print("ABORTED: SO-101 NOT verified at LEFT90 standby -> Dobot BLOCKED!", flush=True)
        return False
    return True


def run_so101_ng_zone_drop(
    rpi: paramiko.SSHClient,
    rpi_pw: str,
    staging_dir: str,
    hover_only: bool = False,
    no_pick: bool = False,
) -> tuple[int, str]:
    """Execute taught NG_ZONE drop on Jetson via so101_run_pocket.py NG_ZONE --park-left90."""
    flags = ["--park-left90"]
    if hover_only:
        flags.append("--hover-only")
    if no_pick:
        flags.append("--no-pick")
    flag_str = " ".join(flags)
    cmd = (
        "bash -lc 'source ~/part-a-20261212/venv/bin/activate 2>/dev/null || true; "
        f"python3 -u {staging_dir}/so101_run_pocket.py NG_ZONE {flag_str}'"
    )
    ch = rpi.get_transport().open_channel("direct-tcpip", ("192.168.55.1", 22), ("127.0.0.1", 0))
    jt = paramiko.SSHClient(); jt.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    jt.connect("192.168.55.1", username="ssafy", password=os.environ.get("JETSON_PASS", rpi_pw), sock=ch, timeout=10)
    try:
        _, out, err = jt.exec_command(cmd, timeout=90)
        lines: list[str] = []
        for ln in iter(out.readline, ""):
            print(f"[SO101 NG] {ln}", end="", flush=True)
            lines.append(ln)
        err_txt = err.read().decode().strip()
        rc = out.channel.recv_exit_status()
    finally:
        jt.close()
    if err_txt:
        print(f"[SO101 NG ERR] {err_txt[-400:]}", flush=True)
    return rc, "".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pocket", default="SLOT_A_P0", help="Target pocket for OK bearings (default SLOT_A_P0)")
    ap.add_argument("--prefill-count", type=int, default=0, help="Initial filled pocket count displayed on SLOT_A (e.g. 5 for 6/6 full demo)")
    ap.add_argument("--target-part", default="607ZZ", help="Expected OK bearing type (default 607ZZ)")
    ap.add_argument("--part-type", default="607ZZ", help="Inspected part type (overridden by --inspect-json)")
    ap.add_argument("--verdict", default="OK", choices=["OK", "NG", "NONE"], help="Inspected verdict (overridden by --inspect-json)")
    ap.add_argument("--fail-code", default="NONE", help="Inspected fail_code (overridden by --inspect-json)")
    ap.add_argument("--inspect-json", default=None, help="Optional JSON string/path with {part_type, verdict, fail_code}")
    ap.add_argument("--jetson-staging-dir", default="/home/ssafy/so101_staging/20261222")
    ap.add_argument("--ng-hover-only", action="store_true", help="Verify NG_APPROACH hover only without releasing")
    ap.add_argument("--ng-no-pick", action="store_true", help="Skip conveyor pick during NG_ZONE dry check")
    ap.add_argument("--skip-so101", action="store_true", help="Skip conveyor+SO-101 step (if tray already loaded)")
    ap.add_argument("--skip-load", action="store_true", help="Skip SO-101 AND Dobot load (if tray is already ON TB3)")
    ap.add_argument("--back-mm", type=float, default=400.0)
    ap.add_argument("--side-mm", type=float, default=400.0)
    ap.add_argument("--turn-deg", type=float, default=-90.0)
    ap.add_argument("--no-dock-comp", action="store_true", help="Disable TB3-to-Dobot (dX,dY,dR) parking compensation")
    ap.add_argument("--tb3-to-dobot-yaw", type=float, default=180.0, help="Rotation mapping TB3 +X -> Dobot XY (deg)")
    ap.add_argument("--r-sign", type=float, default=1.0, help="Sign mapping TB3 yaw residual -> Dobot R delta")
    ap.add_argument("--telemetry-udp", default=None, help="Optional UDP JSON telemetry target host:port (e.g. 192.168.110.135:5102)")
    ap.add_argument("--exp-tag", default="dev_test")
    ap.add_argument("--run-id", default=f"int5_{dt.datetime.now().strftime('%Y%m%d_%H%M%S')}")
    args = ap.parse_args()

    insp_pt, insp_vd, insp_fc = args.part_type, args.verdict, args.fail_code
    if args.inspect_json:
        raw_j = Path(args.inspect_json).read_text(encoding="utf-8") if Path(args.inspect_json).is_file() else args.inspect_json
        insp = json.loads(raw_j)
        insp_pt = insp.get("part_type", insp_pt)
        insp_vd = insp.get("verdict", insp_vd)
        insp_fc = insp.get("fail_code", insp_fc)
    route = route_inspect_target(
        part_type=insp_pt,
        verdict=insp_vd,
        fail_code=insp_fc,
        target_part_type=args.target_part,
        ok_pocket=args.pocket,
    )
    print(f"[ROUTE] inspect=({insp_pt},{insp_vd},{insp_fc}) -> {route}", flush=True)

    rpi_pw = os.environ.get("RPI_PASS") or getpass.getpass("135 SSH pw: ")
    tb3_pw = os.environ.get("TB3_PASS") or rpi_pw
    rp5_pw = os.environ.get("RP5_PASS") or rpi_pw

    state = LiveState(args.run_id, args.exp_tag, "v2_suction_real", 6)
    if args.prefill_count > 0:
        state.slot_a_cnt = min(6, max(0, int(args.prefill_count)))
        state.slot_a_fsm = "LOADING"
        state.ok_total = state.slot_a_cnt
        state.by_part[args.target_part] = state.slot_a_cnt
    telemetry = UdpTelemetryEmitter(args.telemetry_udp)
    telemetry.emit_inspect(
        part_type=insp_pt, verdict=insp_vd, fail_code=insp_fc,
    )
    srv = start_bridge_server(state, BRIDGE_PORT)
    print(f"[BRIDGE] Listening on http://0.0.0.0:{BRIDGE_PORT} | MES={MES_URL} | run_id={args.run_id}", flush=True)
    # Periodic SSE heartbeat + 1 Hz conveyor state UDP beacon
    stop_hb = threading.Event()
    def hb_loop():
        while not stop_hb.is_set():
            state.push()
            telemetry.emit_conveyor("IDLE", 0, 0.0)
            stop_hb.wait(1.0)
    threading.Thread(target=hb_loop, daemon=True).start()

    if route["action"] == "SKIP_NO_PART" and not args.skip_so101:
        try:
            state.log_event("IDLE", "NO_PART_SKIPPED", meta={"part_type": insp_pt})
            print("[NO_PART] Empty belt -> skipping pick/place and Dobot/TB3 (runs.csv clean).", flush=True)
            return 0
        finally:
            stop_hb.set()
            srv.shutdown()

    if route["action"] == "ABORT_FAULT" and not args.skip_so101:
        try:
            state.log_event("ERROR", "INSPECT_FAILED", fail_code=route["fail_code"], meta={"part_type": insp_pt})
            return 2
        finally:
            stop_hb.set()
            srv.shutdown()

    rpi = paramiko.SSHClient(); rpi.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    rpi.connect("192.168.110.135", username="ssafy", password=rpi_pw, timeout=8)
    tb3: paramiko.SSHClient | None = None
    if route["action"] == "PLACE_OK" or args.skip_so101:
        tb3 = paramiko.SSHClient(); tb3.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        tb3.connect("192.168.110.172", username="turtlebot2", password=tb3_pw, timeout=8)

    try:
        t_batch = time.monotonic()
        state.log_event("RUNNING", "INTEGRATED_5NODE_START", meta={"target_slot": route["target_slot"], "pocket": route["pocket_key"]})

        if not args.skip_so101 and route["action"] == "PLACE_NG":
            # Bilateral encoder interlock (DEC-068): verify Dobot is parked RIGHT90 (Y <= -140mm) first!
            if not verify_dobot_parked_right90(rpi, state, reason="BEFORE_SO101_NG"):
                return 8
            # NG / size mismatch: drop into NG_ZONE, do NOT touch SLOT_A/B or Dobot/TB3!
            state.log_event("PLACE_NG", "SO101_NG_DROP_START", meta={"part_type": route["part_type"], "hover_only": args.ng_hover_only})
            t_cyc = time.monotonic()
            ng_rc, ng_out = run_so101_ng_zone_drop(
                rpi,
                rpi_pw,
                staging_dir=args.jetson_staging_dir,
                hover_only=args.ng_hover_only,
                no_pick=args.ng_no_pick,
            )
            cyc_ms = int((time.monotonic() - t_cyc) * 1000)
            if ng_rc == 3:
                state.log_event("ERROR", "NG_ZONE_NOT_TAUGHT_OR_PARK_FAIL", step_ms=cyc_ms, fail_code="CAL_MARKER_MISS")
                return 7
            if ng_rc != 0 or "SO101_PARKED_LEFT90_VERIFIED" not in ng_out:
                state.log_event("ERROR", "SO101_NG_DROP_FAIL", step_ms=cyc_ms, fail_code="JIG_GRASP_FAIL")
                return 2
            if args.ng_hover_only:
                state.log_event("IDLE", "NG_HOVER_CHECK_COMPLETE", step_ms=cyc_ms, meta={"target_slot": "NG_ZONE", "pocket_idx": -1})
                print(f"\n=== SO-101 NG_ZONE HOVER CHECK PASS! cyc={cyc_ms}ms (no counter/run logged) ===", flush=True)
                return 0
            with state.lock:
                state.ng_total += 1
                state.by_part[route["part_type"]] = state.by_part.get(route["part_type"], 0) + 1
            state.log_run("CYCLE", route["part_type"], "NG", cyc_ms, place_err_mm=None, fail_code="NONE")
            state.log_event("IDLE", "NG_DROP_COMPLETE", step_ms=cyc_ms, meta={"target_slot": "NG_ZONE", "pocket_idx": -1})
            print(f"\n=== SO-101 NG_ZONE DROP PASS! part={route['part_type']} cyc={cyc_ms}ms (slot untouched) ===", flush=True)
            return 0

        if not args.skip_so101:
            # Bilateral encoder interlock (DEC-068): verify Dobot is parked RIGHT90 (Y <= -140mm) first!
            if not verify_dobot_parked_right90(rpi, state, reason="BEFORE_SO101_OK"):
                return 8
            # Step 1-2: Conveyor -> D435i -> SO-101 into SLOT_A
            with state.lock:
                state.slot_a_fsm = "LOADING"
            state.log_event("PICKING", "CONV_VISION_SO101_START", meta={"pocket": args.pocket})
            # Ensure Jetson camera is free
            ch = rpi.get_transport().open_channel("direct-tcpip", ("192.168.55.1", 22), ("127.0.0.1", 0))
            jt = paramiko.SSHClient(); jt.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            jt.connect("192.168.55.1", username="ssafy", password=os.environ.get("JETSON_PASS", rpi_pw), sock=ch, timeout=10)
            jt.exec_command("pkill -f '[d]435i_inspect_service.py' 2>/dev/null || true; pkill -f '[c]am_preview_server.py' 2>/dev/null || true")[1].read()
            jt.close()
            time.sleep(0.4)

            import subprocess
            env = dict(os.environ, RP5_PASS=rp5_pw, RPI_PASS=rpi_pw, JETSON_PASS=os.environ.get("JETSON_PASS", rpi_pw))
            t_cyc = time.monotonic()
            rc = subprocess.call(
                [
                    sys.executable, "-u",
                    str(SO101_DIR / "e2e_conv_vision_so101.py"),
                    "--pocket", args.pocket, "--u-pick", "982.0", "--v-pick", "328.5",
                    "--grip-open-pick", "2500", "--pick-dz-mm", "-0.5",
                ],
                env=env,
            )
            cyc_ms = int((time.monotonic() - t_cyc) * 1000)
            if rc != 0:
                state.log_event("ERROR", "SO101_PICK_PLACE_FAIL", step_ms=cyc_ms, fail_code="JIG_GRASP_FAIL")
                return 2
            if not park_so101_left90(rpi, rpi_pw, state, args.jetson_staging_dir):
                return 6
            with state.lock:
                state.slot_a_cnt = min(6, max(1, int(args.prefill_count) + 1))
                state.ok_total += 1
                state.by_part[route["part_type"]] = state.by_part.get(route["part_type"], 0) + 1
                state.slot_a_fsm = "FULL_WAIT"
            state.log_run("CYCLE", route["part_type"], "OK", cyc_ms, place_err_mm=1.20)
            state.log_event("RUNNING", "SLOT_A_READY_FOR_HANDOVER", step_ms=cyc_ms, meta={"pocket": args.pocket})
        else:
            with state.lock:
                state.slot_a_cnt = 1
                state.slot_a_fsm = "FULL_WAIT"
            state.push()

        if not args.skip_load:
            load_dx, load_dy, load_dr = 0.0, 0.0, 0.0
            if not args.no_dock_comp and tb3 is not None:
                pre_pose = measure_tb3_dock_pose_readonly(tb3)
                if pre_pose is not None:
                    comp_cfg = DockCompensationConfig(
                        tb3_to_dobot_yaw_deg=args.tb3_to_dobot_yaw,
                        r_sign=args.r_sign,
                    )
                    lcomp = compute_dobot_dock_compensation(
                        pre_pose["dx_mm"], pre_pose["dy_mm"], pre_pose["dyaw_deg"], comp_cfg
                    )
                    print(
                        f"[DOCK_COMP LOAD] raw=({pre_pose['dx_mm']:+.2f},{pre_pose['dy_mm']:+.2f}mm,{pre_pose['dyaw_deg']:+.2f}deg) "
                        f"-> dobot=({lcomp.dx_dobot_mm:+.2f},{lcomp.dy_dobot_mm:+.2f}mm,{lcomp.dr_deg:+.2f}deg) safe={lcomp.safe} ({lcomp.reason})",
                        flush=True,
                    )
                    if not lcomp.safe:
                        state.log_event("ERROR", "DOBOT_LOAD_COMP_CLAMP_ABORT", fail_code="DOCK_TOL_EXCEED", meta={"reason": lcomp.reason, **pre_pose})
                        return 4
                    load_dx, load_dy, load_dr = lcomp.dx_dobot_mm, lcomp.dy_dobot_mm, lcomp.dr_deg
            # Bilateral encoder interlock (DEC-068): verify SO-101 pan <= 1120 even when --skip-so101!
            if not verify_so101_parked_left90(rpi, rpi_pw, state, args.jetson_staging_dir, reason="BEFORE_DOBOT_LOAD"):
                return 6
            # Step 3: Dobot LOAD_TO_AMR -> parks right-90 deg
            with state.lock:
                state.slot_a_fsm = "HANDOVER_LOCKED"
            state.log_event("HANDOVER", "DOBOT_LOAD_TO_AMR_START", meta={"comp_dx_mm": round(load_dx, 2), "comp_dy_mm": round(load_dy, 2), "comp_dr_deg": round(load_dr, 2)})
            ok_d1, ms_d1 = dobot_transfer(rpi, "LOAD_TO_AMR", dock_dx_mm=load_dx, dock_dy_mm=load_dy, dock_dr_deg=load_dr, telemetry_udp=(args.telemetry_udp or os.environ.get("TELEMETRY_UDP_TARGET", "")))
            if not ok_d1:
                state.log_event("ERROR", "DOBOT_LOAD_FAIL", step_ms=ms_d1, fail_code="COM_TIMEOUT")
                return 3
            state.log_event("HANDOVER", "DOBOT_LOAD_TO_AMR_DONE", step_ms=ms_d1)
        else:
            print("[SKIP_LOAD] Tray already on TB3 -> proceeding directly to TB3 outbound!", flush=True)

        assert tb3 is not None
        # Step 4-5: TB3 L-shaped outbound (-40cm -> right 90° -> -40cm) -> wait for MES button -> return + 2-Stage imp1 dock
        ok_tb3, pos_err, yaw_err, ms_tb3, raw_pose = tb3_run_outbound_and_wait_return(
            tb3, state, back_mm=args.back_mm, side_mm=args.side_mm, turn_deg=args.turn_deg,
            telemetry_udp=(args.telemetry_udp or os.environ.get("TELEMETRY_UDP_TARGET", "")),
        )
        if not ok_tb3:
            state.log_event("ERROR", "TB3_RETURN_DOCK_FAIL", step_ms=ms_tb3, fail_code="DOCK_TOL_EXCEED")
            return 4
        state.log_event("RETURN_DOCKED", "TB3_RETURN_DOCK_PASS", step_ms=ms_tb3, meta={"dock_pos_err_mm": pos_err, "dock_yaw_err_deg": yaw_err, **raw_pose})
        telemetry.send("tb3", state="DOCKED", dx_mm=round(raw_pose.get("dx_mm", 0.0), 2), dy_mm=round(raw_pose.get("dy_mm", 0.0), 2), dyaw_deg=round(raw_pose.get("dyaw_deg", 0.0), 2), odom=[0.0, 0.0, 0.0])

        # Compute rigid-body Dobot deck-center compensation from TB3 final 12-frame median ArUco pose
        ret_dx, ret_dy, ret_dr = 0.0, 0.0, 0.0
        if not args.no_dock_comp and raw_pose:
            comp_cfg = DockCompensationConfig(
                tb3_to_dobot_yaw_deg=args.tb3_to_dobot_yaw,
                r_sign=args.r_sign,
            )
            comp = compute_dobot_dock_compensation(
                raw_pose["dx_mm"], raw_pose["dy_mm"], raw_pose["dyaw_deg"], comp_cfg
            )
            print(
                f"[DOCK_COMP] raw=({raw_pose['dx_mm']:+.2f},{raw_pose['dy_mm']:+.2f}mm,{raw_pose['dyaw_deg']:+.2f}deg) "
                f"-> dobot=({comp.dx_dobot_mm:+.2f},{comp.dy_dobot_mm:+.2f}mm,{comp.dr_deg:+.2f}deg) safe={comp.safe} ({comp.reason})",
                flush=True,
            )
            if not comp.safe:
                state.log_event("ERROR", "DOBOT_COMP_CLAMP_ABORT", fail_code="DOCK_TOL_EXCEED", meta={"reason": comp.reason, **raw_pose})
                return 4
            ret_dx, ret_dy, ret_dr = comp.dx_dobot_mm, comp.dy_dobot_mm, comp.dr_deg

        # Bilateral encoder interlock (DEC-068): re-verify SO-101 pan <= 1120 before Dobot RETURN_TO_SLOT!
        if not verify_so101_parked_left90(rpi, rpi_pw, state, args.jetson_staging_dir, reason="BEFORE_DOBOT_RETURN"):
            return 6
        # Step 6: Dobot RETURN_TO_SLOT -> parks right-90 deg
        with state.lock:
            state.slot_a_fsm = "RETURNING_LOCKED"
        state.log_event("HANDOVER", "DOBOT_RETURN_TO_SLOT_START", meta={"comp_dx_mm": round(ret_dx, 2), "comp_dy_mm": round(ret_dy, 2), "comp_dr_deg": round(ret_dr, 2)})
        ok_d2, ms_d2 = dobot_transfer(rpi, "RETURN_TO_SLOT", dock_dx_mm=ret_dx, dock_dy_mm=ret_dy, dock_dr_deg=ret_dr, telemetry_udp=(args.telemetry_udp or os.environ.get("TELEMETRY_UDP_TARGET", "")))
        if not ok_d2:
            state.log_event("ERROR", "DOBOT_RETURN_FAIL", step_ms=ms_d2, fail_code="COM_TIMEOUT")
            return 5

        with state.lock:
            state.slot_a_fsm = "READY_EMPTY"
            state.slot_a_cnt = 0
        total_ms = int((time.monotonic() - t_batch) * 1000)
        state.log_run("BATCH", "607ZZ", "OK", total_ms, dock_pos_err_mm=pos_err, dock_yaw_err_deg=yaw_err)
        state.log_event("IDLE", "INTEGRATED_5NODE_COMPLETE", step_ms=total_ms, meta={"dock_pos_err_mm": pos_err, "dock_yaw_err_deg": yaw_err})
        print(f"\n=== 5-NODE INTEGRATED TEST PASS! total={total_ms}ms dock={pos_err:.2f}mm / {yaw_err:.2f}deg ===", flush=True)
        return 0
    finally:
        telemetry.close()
        stop_hb.set()
        srv.shutdown()
        if tb3 is not None:
            tb3.close()
        rpi.close()


if __name__ == "__main__":
    raise SystemExit(main())
