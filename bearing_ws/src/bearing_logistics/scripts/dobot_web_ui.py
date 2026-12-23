#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Interactive Web UI for Dobot Magician homing, slot jump, micro-jog, and teaching.

Runs inside bearing_rpi_master (with /dev/dobot and pydobotplus) and serves HTTP on
127.0.0.1:8090 (tunneled to the laptop browser via run_dobot_web_tunnel.py).

Features:
  - Home() + Default Standby (right 90 deg, DEC-068)
  - Safe Jump (lift +45mm -> move XY -> descend) to SLOT_A / SLOT_B / TB3_DOCK (hover or seat)
  - Micro-jog ±X / ±Y / ±Z (0.5 / 1 / 2 / 5 / 10 / 20 mm) + W/S/A/D/R/F keyboard shortcuts
  - Suction ON / OFF toggle
  - 1-click Save current pose to SLOT_A / SLOT_B / TB3_DOCK (auto-saves dobot_teach.yaml)
  - Emergency STOP (suction OFF + clear queue)
"""

from __future__ import annotations

import argparse
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

import yaml

MIN_LOCAL_Z_MM = -85.0
MAX_LOCAL_Z_MM = 155.0
MIN_REACH_MM = 85.0
MAX_REACH_MM = 315.0
SAFE_CLEAR_Z_MM = 45.0
HOVER_OFFSET_MM = 30.0
DEFAULT_TABLE_H = 180.0


def load_teach(path: Path) -> dict[str, Any]:
    data: dict[str, Any] = {
        "coord_frame": "world_abs_mm",
        "table_height_abs_mm": DEFAULT_TABLE_H,
        "slots_mm": {
            "SLOT_A": [137.01, -50.01, 129.93],
            "SLOT_B": [137.01, 49.99, 128.93],
        },
        "tb3_dock_mm": [4.01, 200.99, 175.93],
    }
    if path.exists():
        raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        if isinstance(raw, dict):
            if "table_height_abs_mm" in raw:
                data["table_height_abs_mm"] = float(raw["table_height_abs_mm"])
            slots = raw.get("slots_mm") or {}
            for k in ("SLOT_A", "SLOT_B"):
                v = slots.get(k)
                if isinstance(v, list) and len(v) == 3:
                    data["slots_mm"][k] = [float(x) for x in v]
            v = raw.get("tb3_dock_mm")
            if isinstance(v, list) and len(v) == 3:
                data["tb3_dock_mm"] = [float(x) for x in v]
    return data


def save_teach(path: Path, data: dict[str, Any]) -> None:
    payload = {
        "coord_frame": "world_abs_mm",
        "table_height_abs_mm": round(float(data["table_height_abs_mm"]), 2),
        "slots_mm": {
            k: [round(float(v), 2) for v in data["slots_mm"][k]]
            for k in ("SLOT_A", "SLOT_B")
        },
        "tb3_dock_mm": [round(float(v), 2) for v in data["tb3_dock_mm"]],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".yaml.tmp")
    tmp.write_text(
        yaml.safe_dump(payload, sort_keys=False, default_flow_style=False).replace("\r\n", "\n"),
        encoding="utf-8",
        newline="\n",
    )
    os.replace(tmp, path)


class DobotController:
    def __init__(self, port: str, vel_pct: float, acc_pct: float, teach_path: Path) -> None:
        from pydobotplus import Dobot  # type: ignore

        self.lock = threading.Lock()
        self.teach_path = teach_path
        self.teach = load_teach(teach_path)
        self.suck_on = False
        self.last_msg = "연결 완료! [홈(Home)] 후 이동하세요."

        self.dev = Dobot(port=port)
        self.dev.speed(velocity=vel_pct, acceleration=acc_pct)
        self.dev.clear_alarms()
        self.dev._set_queued_cmd_start_exec()

    def _wait(self, idx: int, timeout_s: float = 18.0) -> bool:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            try:
                if int(self.dev._get_queued_cmd_current_index()) >= idx:
                    return True
            except Exception:
                pass
            time.sleep(0.03)
        return False

    def _pose_unsafe(self) -> dict[str, Any]:
        p = self.dev.get_pose()
        pos, j = p.position, p.joints
        th = float(self.teach["table_height_abs_mm"])
        x, y, z, r = float(pos.x), float(pos.y), float(pos.z), float(pos.r)
        return {
            "x": round(x, 2),
            "y": round(y, 2),
            "z": round(z, 2),
            "r": round(r, 2),
            "world_z": round(z + th, 2),
            "reach": round(math.hypot(x, y), 2),
            "j1": round(float(j.j1), 2),
            "j2": round(float(j.j2), 2),
            "j3": round(float(j.j3), 2),
            "j4": round(float(j.j4), 2),
        }

    def _check_limits(self, x: float, y: float, z: float) -> str | None:
        reach = math.hypot(x, y)
        if z < MIN_LOCAL_Z_MM or z > MAX_LOCAL_Z_MM:
            return f"Z 범위 초과 ({z:.1f}mm, 허용 {MIN_LOCAL_Z_MM}~{MAX_LOCAL_Z_MM})"
        if reach < MIN_REACH_MM or reach > MAX_REACH_MM:
            return f"반경 범위 초과 ({reach:.1f}mm, 허용 {MIN_REACH_MM}~{MAX_REACH_MM})"
        return None

    def _move_to_unsafe(self, x: float, y: float, z: float, r: float, mode: int = 2) -> None:
        # Match verified dobot_jog_teach.py API: dev.move_to(x, y, z, r, wait=False) + wait_queue
        del mode
        idx = int(self.dev.move_to(x, y, z, r, wait=False))
        self._wait(idx, timeout_s=20.0)

    def status(self) -> dict[str, Any]:
        with self.lock:
            pose = self._pose_unsafe()
            th = float(self.teach["table_height_abs_mm"])
            pts = {}
            for k in ("SLOT_A", "SLOT_B"):
                w = self.teach["slots_mm"][k]
                pts[k] = {"x": round(w[0], 2), "y": round(w[1], 2), "local_z": round(w[2] - th, 2), "world_z": round(w[2], 2)}
            w = self.teach["tb3_dock_mm"]
            pts["TB3_DOCK"] = {"x": round(w[0], 2), "y": round(w[1], 2), "local_z": round(w[2] - th, 2), "world_z": round(w[2], 2)}
            return {
                "pose": pose,
                "suck_on": self.suck_on,
                "table_h": th,
                "points": pts,
                "msg": self.last_msg,
                "teach_path": str(self.teach_path),
            }

    def home(self) -> dict[str, Any]:
        with self.lock:
            self.dev.clear_alarms()
            idx = int(self.dev.home())
            ok = self._wait(idx, timeout_s=60.0)
            self.last_msg = "홈(Home) 완료!" if ok else "홈 대기 시간 초과 (현재 위치 확인)"
        return self.status()

    def jog(self, dx: float, dy: float, dz: float, dr: float = 0.0) -> dict[str, Any]:
        with self.lock:
            cur = self._pose_unsafe()
            tx, ty, tz, tr = cur["x"] + dx, cur["y"] + dy, cur["z"] + dz, max(-90.0, min(90.0, cur["r"] + dr))
            err = self._check_limits(tx, ty, tz)
            if err:
                self.last_msg = f"차단: {err}"
                return self.status()
            self._move_to_unsafe(tx, ty, tz, tr, mode=2)
            self.last_msg = f"이동 ({dx:+.1f}, {dy:+.1f}, {dz:+.1f})mm 완료"
        return self.status()

    def goto_point(self, name: str, hover: bool = True) -> dict[str, Any]:
        with self.lock:
            th = float(self.teach["table_height_abs_mm"])
            if name in ("SLOT_A", "SLOT_B"):
                w = self.teach["slots_mm"][name]
            elif name == "TB3_DOCK":
                w = self.teach["tb3_dock_mm"]
            else:
                self.last_msg = f"알 수 없는 포인트: {name}"
                return self.status()
            tx, ty, seat_z = float(w[0]), float(w[1]), float(w[2]) - th
            tz = seat_z + (HOVER_OFFSET_MM if hover else 0.0)
            err = self._check_limits(tx, ty, tz)
            if err:
                self.last_msg = f"차단: {err}"
                return self.status()

            cur = self._pose_unsafe()
            cruise_z = min(MAX_LOCAL_Z_MM - 5.0, max(cur["z"], tz, seat_z) + SAFE_CLEAR_Z_MM)
            # Safe lift -> XY move -> descend
            self._move_to_unsafe(cur["x"], cur["y"], cruise_z, cur["r"], mode=2)
            self._move_to_unsafe(tx, ty, cruise_z, 0.0, mode=1)
            self._move_to_unsafe(tx, ty, tz, 0.0, mode=2)
            tag = "호버(+30mm)" if hover else "안착 높이"
            self.last_msg = f"{name} {tag} 이동 완료 ({tx:.2f}, {ty:.2f}, Z={tz:.2f})"
        return self.status()

    def goto_standby_right90(self) -> dict[str, Any]:
        """Default standby facing right 90 deg (DEC-068) at safe height."""
        with self.lock:
            cur = self._pose_unsafe()
            cruise_z = min(MAX_LOCAL_Z_MM - 5.0, max(cur["z"], 60.0))
            self._move_to_unsafe(cur["x"], cur["y"], cruise_z, cur["r"], mode=2)
            # Front is +X (y=0); right 90 deg is -Y (verify physical sign on desk!)
            self._move_to_unsafe(0.0, -180.0, cruise_z, 0.0, mode=1)
            self.last_msg = "대기(오른쪽 90°, X=0, Y=-180) 이동 완료"
        return self.status()

    def save_point(self, name: str) -> dict[str, Any]:
        with self.lock:
            cur = self._pose_unsafe()
            th = float(self.teach["table_height_abs_mm"])
            w = [round(cur["x"], 2), round(cur["y"], 2), round(cur["z"] + th, 2)]
            if name in ("SLOT_A", "SLOT_B"):
                self.teach["slots_mm"][name] = w
            elif name == "TB3_DOCK":
                self.teach["tb3_dock_mm"] = w
            else:
                self.last_msg = f"알 수 없는 포인트: {name}"
                return self.status()
            save_teach(self.teach_path, self.teach)
            self.last_msg = f"저장 완료! {name} -> local=({w[0]:.2f}, {w[1]:.2f}, {cur['z']:.2f}) | world_Z={w[2]:.2f}"
        return self.status()

    def toggle_suction(self, on: bool | None = None) -> dict[str, Any]:
        with self.lock:
            target = (not self.suck_on) if on is None else bool(on)
            idx = int(self.dev.suck(target))
            self._wait(idx, timeout_s=3.0)
            self.suck_on = target
            self.last_msg = f"흡착 {'ON' if target else 'OFF'}"
        return self.status()

    def stop(self) -> dict[str, Any]:
        with self.lock:
            try:
                self.dev.suck(False)
                self.suck_on = False
                self.dev._set_queued_cmd_stop_exec()
                self.dev._set_queued_cmd_clear()
                self.dev._set_queued_cmd_start_exec()
            except Exception:
                pass
            self.last_msg = "비상 정지 · 흡착 OFF"
        return self.status()

    def close(self) -> None:
        try:
            self.dev.suck(False)
            self.dev.close()
        except Exception:
            pass


HTML = """<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<title>Dobot 3-포인트 캘리브레이션 UI</title>
<style>
  body { font-family: system-ui, sans-serif; background:#0f141c; color:#e6edf3; margin:0; padding:18px; }
  h1 { font-size:18px; margin:0 0 12px; }
  .grid { display:grid; grid-template-columns: 1.1fr 1fr; gap:14px; max-width:1100px; }
  .card { background:#18202c; border:1px solid #2c384a; border-radius:10px; padding:14px; }
  .pose { font-family: ui-monospace, monospace; font-size:15px; background:#0c1118; padding:10px; border-radius:8px; line-height:1.6; }
  .msg { margin-top:10px; padding:9px 12px; border-radius:8px; background:#1f2d3d; color:#7ee787; font-size:13px; }
  .row { display:flex; flex-wrap:wrap; gap:8px; margin-top:10px; align-items:center; }
  button { background:#273447; color:#e6edf3; border:1px solid #3c4f69; border-radius:8px; padding:9px 13px; cursor:pointer; font-size:13px; font-weight:600; }
  button:hover { background:#33455e; }
  button.primary { background:#1f6feb; border-color:#388bfd; }
  button.save { background:#238636; border-color:#2ea043; }
  button.warn { background:#9e6a03; border-color:#d29922; }
  button.danger { background:#da3633; border-color:#f85149; }
  button.step.active { background:#8957e5; border-color:#a371f7; }
  .jog { display:grid; grid-template-columns:repeat(4, 1fr); gap:8px; margin-top:10px; }
  table { width:100%; border-collapse:collapse; font-family:ui-monospace, monospace; font-size:12.5px; margin-top:8px; }
  th, td { border-bottom:1px solid #2b3545; padding:6px 4px; text-align:left; }
  .hint { font-size:12px; color:#8b949e; margin-top:8px; }
</style>
</head>
<body>
<h1>Dobot Magician 캘리브레이션 & 미세조정 UI (SLOT_A · SLOT_B · TB3_DOCK)</h1>
<div class="grid">
  <div class="card">
    <div class="pose" id="pose">연결 중...</div>
    <div class="row">
      <button class="primary" onclick="act('/api/home')">홈(Home)</button>
      <button onclick="act('/api/standby')">대기(우90°)</button>
      <button class="warn" id="btnSuck" onclick="act('/api/suction')">흡착 ON/OFF</button>
      <button class="danger" onclick="act('/api/stop')">비상 정지</button>
      <button onclick="refresh()">새로고침</button>
    </div>

    <div class="row" style="margin-top:14px;">
      <strong>안전 이동 (상승→수평→하강):</strong>
    </div>
    <div class="row">
      <button onclick="act('/api/goto?name=SLOT_A&hover=1')">SLOT_A 호버(+30)</button>
      <button onclick="act('/api/goto?name=SLOT_A&hover=0')">SLOT_A 안착</button>
      <button onclick="act('/api/goto?name=SLOT_B&hover=1')">SLOT_B 호버(+30)</button>
      <button onclick="act('/api/goto?name=SLOT_B&hover=0')">SLOT_B 안착</button>
      <button onclick="act('/api/goto?name=TB3_DOCK&hover=1')">TB3_DOCK 호버(+30)</button>
      <button onclick="act('/api/goto?name=TB3_DOCK&hover=0')">TB3_DOCK 안착</button>
    </div>

    <div class="row" style="margin-top:14px;">
      <strong>현재 좌표로 저장 (총 3개):</strong>
      <button class="save" onclick="savePt('SLOT_A')">SLOT_A 저장</button>
      <button class="save" onclick="savePt('SLOT_B')">SLOT_B 저장</button>
      <button class="save" onclick="savePt('TB3_DOCK')">TB3_DOCK 저장</button>
    </div>
    <div class="msg" id="msg">-</div>
  </div>

  <div class="card">
    <strong>미세 조정 스텝 (mm):</strong>
    <div class="row" id="steps"></div>
    <div class="jog">
      <div></div>
      <button onclick="jog(1,0,0)">+X (W)</button>
      <div></div>
      <button onclick="jog(0,0,1)">+Z (R)</button>
      <button onclick="jog(0,1,0)">+Y (A)</button>
      <button onclick="jog(-1,0,0)">-X (S)</button>
      <button onclick="jog(0,-1,0)">-Y (D)</button>
      <button onclick="jog(0,0,-1)">-Z (F)</button>
    </div>
    <div class="hint">단축키: W/S(±X) · A/D(±Y) · R/F(±Z) · V(흡착 토글) · Space(새로고침)</div>

    <h3 style="font-size:14px; margin:16px 0 6px;">저장된 3개 좌표 (local 기준 / world_Z)</h3>
    <table>
      <thead><tr><th>포인트</th><th>X</th><th>Y</th><th>local_Z</th><th>world_Z</th></tr></thead>
      <tbody id="pts"></tbody>
    </table>
  </div>
</div>
<script>
let step = 2.0;
const steps = [0.5, 1, 2, 5, 10, 20];
function renderSteps(){
  document.getElementById('steps').innerHTML = steps.map(s =>
    `<button class="step ${s===step?'active':''}" onclick="step=${s};renderSteps()">${s}mm</button>`
  ).join('');
}
function paint(d){
  const p = d.pose;
  document.getElementById('pose').innerHTML =
    `local XYZ : (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) mm | R=${p.r.toFixed(1)}°<br>` +
    `world_Z   : ${p.world_z.toFixed(2)} mm | reach=${p.reach.toFixed(1)} mm<br>` +
    `joints    : J1=${p.j1}° J2=${p.j2}° J3=${p.j3}° J4=${p.j4}° | 흡착: ${d.suck_on?'ON':'OFF'}`;
  document.getElementById('btnSuck').textContent = d.suck_on ? '흡착 ON (클릭=OFF)' : '흡착 OFF (클릭=ON)';
  document.getElementById('msg').textContent = d.msg;
  document.getElementById('pts').innerHTML = ['SLOT_A','SLOT_B','TB3_DOCK'].map(k => {
    const v = d.points[k];
    return `<tr><td>${k}</td><td>${v.x.toFixed(2)}</td><td>${v.y.toFixed(2)}</td><td>${v.local_z.toFixed(2)}</td><td>${v.world_z.toFixed(2)}</td></tr>`;
  }).join('');
}
let busy = false;
async function act(url){
  if (busy && !url.includes('/stop')) return;
  busy = true;
  document.getElementById('msg').textContent = '동작 중...';
  try {
    const r = await fetch(url);
    paint(await r.json());
  } catch (e) {
    document.getElementById('msg').textContent = '통신 오류: ' + e;
  } finally { busy = false; }
}
function jog(sx, sy, sz){
  act(`/api/jog?dx=${sx*step}&dy=${sy*step}&dz=${sz*step}`);
}
function savePt(name){
  if (confirm(`${name}을(를) 현재 좌표로 저장할까요?`)) act(`/api/save?name=${name}`);
}
async function refresh(){
  try { paint(await (await fetch('/api/status')).json()); } catch(e){}
}
document.addEventListener('keydown', e => {
  if (e.target.tagName === 'INPUT') return;
  const k = e.key.toLowerCase();
  if (k==='w') jog(1,0,0);
  else if (k==='s') jog(-1,0,0);
  else if (k==='a') jog(0,1,0);
  else if (k==='d') jog(0,-1,0);
  else if (k==='r') jog(0,0,1);
  else if (k==='f') jog(0,0,-1);
  else if (k==='v') act('/api/suction');
  else if (k===' ') { e.preventDefault(); refresh(); }
});
renderSteps();
refresh();
</script>
</body>
</html>
"""


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/dobot")
    ap.add_argument("--http-port", type=int, default=8090)
    ap.add_argument("--vel-pct", type=float, default=25.0)
    ap.add_argument("--acc-pct", type=float, default=25.0)
    ap.add_argument("--teach-file", default="/ws/bearing_ws/src/bearing_logistics/config/dobot_teach.yaml")
    args = ap.parse_args()

    ctrl = DobotController(args.port, args.vel_pct, args.acc_pct, Path(args.teach_file))

    class Handler(BaseHTTPRequestHandler):
        def _send_json(self, obj: dict[str, Any], code: int = 200) -> None:
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:  # noqa: N802
            u = urlparse(self.path)
            q = parse_qs(u.query)
            try:
                if u.path == "/":
                    body = HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif u.path == "/api/status":
                    self._send_json(ctrl.status())
                elif u.path == "/api/home":
                    self._send_json(ctrl.home())
                elif u.path == "/api/standby":
                    self._send_json(ctrl.goto_standby_right90())
                elif u.path == "/api/jog":
                    self._send_json(ctrl.jog(float(q.get("dx", ["0"])[0]), float(q.get("dy", ["0"])[0]), float(q.get("dz", ["0"])[0])))
                elif u.path == "/api/goto":
                    self._send_json(ctrl.goto_point(q.get("name", [""])[0], hover=q.get("hover", ["1"])[0] == "1"))
                elif u.path == "/api/save":
                    self._send_json(ctrl.save_point(q.get("name", [""])[0]))
                elif u.path == "/api/suction":
                    self._send_json(ctrl.toggle_suction())
                elif u.path == "/api/stop":
                    self._send_json(ctrl.stop())
                else:
                    self.send_response(404)
                    self.end_headers()
            except Exception as exc:
                self._send_json({"pose": {"x": 0, "y": 0, "z": 0, "r": 0, "world_z": 0, "reach": 0, "j1": 0, "j2": 0, "j3": 0, "j4": 0}, "suck_on": False, "points": {"SLOT_A": {"x":0,"y":0,"local_z":0,"world_z":0}, "SLOT_B": {"x":0,"y":0,"local_z":0,"world_z":0}, "TB3_DOCK": {"x":0,"y":0,"local_z":0,"world_z":0}}, "msg": f"오류: {exc}"}, code=500)

        def log_message(self, format: str, *args: Any) -> None:
            return

    srv = ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    print(f"DOBOT_WEB_READY http://127.0.0.1:{args.http_port}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ctrl.close()
        srv.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
