#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Lightweight live dual-camera alignment & exposure UI (stdlib http.server + OpenCV).

Serves http://127.0.0.1:8088 with:
  - /               : dark HTML UI (D435i RGB + Innomaker 720p side-by-side + crosshair/grid + sliders)
  - /stream/d435i   : live MJPEG stream (locked manual exposure/WB from camera_config.json)
  - /stream/overhead: live MJPEG stream (global cell view)
  - /api/stats      : live brightness / glare % (sat250) / current EXP, GAIN, WB
  - /api/set        : adjust D435i exposure / gain / wb / overlay live
"""

from __future__ import annotations

import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CFG_PATH = os.path.join(HERE, "camera_config.json")


class CameraWorker:
    def __init__(self, name: str, cfg: dict) -> None:
        self.name = name
        self.cfg = dict(cfg)
        self.lock = threading.Lock()
        self.jpeg: bytes | None = None
        self.raw_jpeg: bytes | None = None
        self.stats: dict = {"mean": 0.0, "sat250": 0.0, "fps": 0.0}
        self.show_grid = True
        self._pending_sets: list[tuple[int, float]] = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def queue_set(self, prop: int, value: float) -> None:
        with self.lock:
            self._pending_sets.append((prop, float(value)))

    def _draw_overlay(self, img: np.ndarray) -> np.ndarray:
        h, w = img.shape[:2]
        out = img.copy()
        if self.show_grid:
            # Rule-of-thirds / alignment grid
            for fx in (0.25, 0.5, 0.75):
                x = int(w * fx)
                col = (0, 255, 180) if fx == 0.5 else (110, 140, 140)
                cv2.line(out, (x, 0), (x, h), col, 1)
            for fy in (0.25, 0.5, 0.75):
                y = int(h * fy)
                col = (0, 255, 180) if fy == 0.5 else (110, 140, 140)
                cv2.line(out, (0, y), (w, y), col, 1)
            # Outer 5% safe margin box
            mx, my = int(w * 0.05), int(h * 0.05)
            cv2.rectangle(out, (mx, my), (w - mx, h - my), (80, 180, 255), 1)
            # Center reticle
            cv2.circle(out, (w // 2, h // 2), 18, (0, 255, 180), 1)
            cv2.putText(out, f"{self.name} {w}x{h}", (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 180), 2)
        return out

    def _run(self) -> None:
        dev = os.path.realpath(self.cfg["device_path"])
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            print(f"[{self.name}] ERROR opening {dev}", flush=True)
            return
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.cfg["width"]))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.cfg["height"]))
        cap.set(cv2.CAP_PROP_FPS, int(self.cfg["fps"]))
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, int(self.cfg.get("auto_exposure", 3)))
        if "exposure" in self.cfg:
            cap.set(cv2.CAP_PROP_EXPOSURE, int(self.cfg["exposure"]))
        if "gain" in self.cfg:
            cap.set(cv2.CAP_PROP_GAIN, int(self.cfg["gain"]))
        if "auto_wb" in self.cfg:
            cap.set(cv2.CAP_PROP_AUTO_WB, int(self.cfg["auto_wb"]))
        if self.cfg.get("auto_wb") == 0 and "wb_temperature" in self.cfg:
            cap.set(cv2.CAP_PROP_WB_TEMPERATURE, int(self.cfg["wb_temperature"]))
        print(f"[{self.name}] OPEN {dev}", flush=True)

        t_prev = time.monotonic()
        fps_ema = 0.0
        try:
            while not self._stop.is_set():
                with self.lock:
                    sets = list(self._pending_sets)
                    self._pending_sets.clear()
                for prop, val in sets:
                    cap.set(prop, val)
                ok, fr = cap.read()
                if not ok or fr is None:
                    time.sleep(0.05)
                    continue
                now = time.monotonic()
                dt = max(1e-3, now - t_prev)
                t_prev = now
                fps_ema = 0.85 * fps_ema + 0.15 * (1.0 / dt)
                gray = cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY)
                sat250 = float((gray >= 250).mean() * 100.0)
                ok_raw, raw_buf = cv2.imencode(".jpg", fr, [int(cv2.IMWRITE_JPEG_QUALITY), 96])
                vis = self._draw_overlay(fr)
                ok_jpg, buf = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if ok_jpg:
                    with self.lock:
                        self.jpeg = buf.tobytes()
                        if ok_raw:
                            self.raw_jpeg = raw_buf.tobytes()
                        self.stats = {
                            "mean": round(float(gray.mean()), 1),
                            "sat250": round(sat250, 2),
                            "fps": round(fps_ema, 1),
                            "ae": int(cap.get(cv2.CAP_PROP_AUTO_EXPOSURE)),
                            "exp": int(cap.get(cv2.CAP_PROP_EXPOSURE)),
                            "gain": int(cap.get(cv2.CAP_PROP_GAIN)),
                            "awb": int(cap.get(cv2.CAP_PROP_AUTO_WB)),
                            "wb": int(cap.get(cv2.CAP_PROP_WB_TEMPERATURE)),
                        }
        finally:
            cap.release()
            print(f"[{self.name}] CLOSED", flush=True)

    def stop(self) -> None:
        self._stop.set()


HTML_PAGE = """<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<title>D435i & Overhead 카메라 정렬 뷰어</title>
<style>
  body { margin: 0; font-family: system-ui, sans-serif; background: #11151c; color: #e6edf3; }
  header { padding: 12px 18px; background: #181f2a; border-bottom: 1px solid #2b3445; display: flex; justify-content: space-between; align-items: center; }
  h1 { font-size: 16px; margin: 0; }
  .badge { font-size: 12px; color: #7ee787; }
  .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; padding: 12px; }
  .card { background: #181f2a; border: 1px solid #2b3445; border-radius: 10px; overflow: hidden; }
  .card-head { padding: 8px 12px; font-size: 13px; display: flex; justify-content: space-between; border-bottom: 1px solid #2b3445; }
  img { width: 100%; display: block; background: #000; }
  .controls { padding: 10px 14px; margin: 0 12px 12px; background: #181f2a; border: 1px solid #2b3445; border-radius: 10px; display: flex; flex-wrap: wrap; gap: 18px; align-items: center; font-size: 13px; }
  label { display: flex; align-items: center; gap: 8px; }
  input[type=range] { width: 150px; }
  button { background: #238636; color: #fff; border: 0; padding: 6px 12px; border-radius: 6px; cursor: pointer; font-weight: 600; }
  button.sec { background: #30363d; }
  code { color: #79c0ff; }
</style>
</head>
<body>
<header>
  <h1>📷 SO-101 · 컨베이어 카메라 정렬 & 글레어 점검 뷰어</h1>
  <div class="badge" id="status">실시간 연결 중...</div>
</header>
<div class="grid">
  <div class="card">
    <div class="card-head">
      <b>D435i RGB (컨베이어 수직 · /dev/video6)</b>
      <span id="stat-d435i">-</span>
    </div>
    <img src="/stream/d435i" alt="D435i RGB">
  </div>
  <div class="card">
    <div class="card-head">
      <b>Innomaker 720p (셀 전체 탑뷰 · /dev/video0)</b>
      <span id="stat-overhead">-</span>
    </div>
    <img src="/stream/overhead" alt="Overhead">
  </div>
</div>
<div class="controls">
  <label>D435i 노출 (EXP): <input id="exp" type="range" min="20" max="400" value="100" oninput="setCam('exp', this.value)"><code id="exp-v">100</code></label>
  <label>게인 (GAIN): <input id="gain" type="range" min="0" max="128" value="64" oninput="setCam('gain', this.value)"><code id="gain-v">64</code></label>
  <label>화이트밸런스 (K): <input id="wb" type="range" min="2800" max="6500" step="100" value="4600" oninput="setCam('wb', this.value)"><code id="wb-v">4600</code></label>
  <button class="sec" onclick="toggleGrid()">격자 ON/OFF</button>
  <button onclick="saveCfg()">현재 D435i 설정 저장</button>
  <span id="save-msg"></span>
</div>
<script>
async function setCam(k, v) {
  document.getElementById(k + '-v').textContent = v;
  await fetch(`/api/set?${k}=${v}`);
}
let gridOn = true;
async function toggleGrid() {
  gridOn = !gridOn;
  await fetch(`/api/set?grid=${gridOn ? 1 : 0}`);
}
async function saveCfg() {
  const r = await fetch('/api/save');
  const d = await r.json();
  document.getElementById('save-msg').textContent = d.msg;
}
async function poll() {
  try {
    const r = await fetch('/api/stats');
    const d = await r.json();
    const a = d.d435i_rgb, b = d.overhead_innomaker;
    document.getElementById('stat-d435i').textContent = `밝기=${a.mean} | 글레어=${a.sat250}% | EXP=${a.exp} GAIN=${a.gain} WB=${a.wb}K | ${a.fps}fps`;
    document.getElementById('stat-overhead').textContent = `밝기=${b.mean} | 글레어=${b.sat250}% | ${b.fps}fps`;
    document.getElementById('status').textContent = `LIVE · D435i ${a.fps}fps / Overhead ${b.fps}fps`;
  } catch (e) {
    document.getElementById('status').textContent = '연결 재시도 중...';
  }
}
setInterval(poll, 700);
poll();
</script>
</body>
</html>
"""


def main() -> int:
    cfg = json.load(open(CFG_PATH, encoding="utf-8"))
    cams = {
        "d435i_rgb": CameraWorker("d435i_rgb", cfg["d435i_rgb"]),
        "overhead_innomaker": CameraWorker("overhead_innomaker", cfg["overhead_innomaker"]),
    }

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):  # noqa: A002
            return

        def _stream(self, cam: CameraWorker) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while True:
                    with cam.lock:
                        jpg = cam.jpeg
                    if jpg is not None:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                    time.sleep(0.06)
            except (BrokenPipeError, ConnectionResetError):
                return

        def do_GET(self) -> None:  # noqa: N802
            u = urlparse(self.path)
            if u.path == "/":
                body = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif u.path == "/stream/d435i":
                self._stream(cams["d435i_rgb"])
            elif u.path == "/snap/d435i":
                with cams["d435i_rgb"].lock:
                    raw = cams["d435i_rgb"].raw_jpeg
                if raw is None:
                    self.send_response(503)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(raw)
            elif u.path == "/stream/overhead":
                self._stream(cams["overhead_innomaker"])
            elif u.path == "/snap/overhead":
                with cams["overhead_innomaker"].lock:
                    raw = cams["overhead_innomaker"].raw_jpeg
                if raw is None:
                    self.send_response(503)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(raw)
            elif u.path == "/api/stats":
                data = {k: dict(v.stats) for k, v in cams.items()}
                body = json.dumps(data).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
            elif u.path == "/api/set":
                q = parse_qs(u.query)
                c = cams["d435i_rgb"]
                if "exp" in q:
                    c.queue_set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
                    c.queue_set(cv2.CAP_PROP_EXPOSURE, int(q["exp"][0]))
                if "gain" in q:
                    c.queue_set(cv2.CAP_PROP_GAIN, int(q["gain"][0]))
                if "wb" in q:
                    c.queue_set(cv2.CAP_PROP_AUTO_WB, 0)
                    c.queue_set(cv2.CAP_PROP_WB_TEMPERATURE, int(q["wb"][0]))
                if "grid" in q:
                    on = q["grid"][0] == "1"
                    for cam in cams.values():
                        cam.show_grid = on
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(b'{"ok":true}')
            elif u.path == "/api/save":
                st = cams["d435i_rgb"].stats
                cfg["d435i_rgb"]["auto_exposure"] = 1
                cfg["d435i_rgb"]["exposure"] = int(st.get("exp", 100))
                cfg["d435i_rgb"]["gain"] = int(st.get("gain", 64))
                cfg["d435i_rgb"]["auto_wb"] = 0
                cfg["d435i_rgb"]["wb_temperature"] = int(st.get("wb", 4600))
                with open(CFG_PATH, "w", encoding="utf-8") as f:
                    json.dump(cfg, f, indent=2, ensure_ascii=False)
                    f.write("\n")
                msg = f"저장 완료 (EXP={cfg['d435i_rgb']['exposure']}, GAIN={cfg['d435i_rgb']['gain']}, WB={cfg['d435i_rgb']['wb_temperature']}K)"
                body = json.dumps({"ok": True, "msg": msg}).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_response(404)
                self.end_headers()

    srv = ThreadingHTTPServer(("127.0.0.1", 8088), Handler)
    print("CAM_PREVIEW_LISTENING http://127.0.0.1:8088", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for cam in cams.values():
            cam.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
