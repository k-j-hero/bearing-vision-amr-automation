"""Pure-Python OT HTTP <-> ROS 2 bridge helpers and non-blocking TelemetryPusher (F-B07a/b)."""

from __future__ import annotations

import hmac
import json
import os
import threading
import urllib.error
import urllib.request
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Dict, Optional
from urllib.parse import urlparse


def is_clock_valid() -> bool:
    """Reject unsynced Raspberry Pi clocks (epoch 1970) before reporting healthy."""
    return datetime.now().year >= 2026


def compute_shipper_backlog_bytes(log_root: str | Path, cursor_path: str | Path) -> int:
    """Compute total unshipped bytes across runs.csv and events.jsonl under log_root."""
    root = Path(log_root)
    if not root.exists():
        return 0
    cursors: Dict[str, Dict[str, Any]] = {}
    cursor_file = Path(cursor_path)
    if cursor_file.is_file():
        try:
            loaded = json.loads(cursor_file.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                cursors = loaded
        except (OSError, ValueError):
            cursors = {}

    backlog = 0
    for pattern in ("runs.csv", "events.jsonl"):
        for file_path in root.rglob(pattern):
            try:
                stat = file_path.stat()
            except OSError:
                continue
            rel = str(file_path.relative_to(root))
            cur = cursors.get(rel)
            if isinstance(cur, dict) and cur.get("inode") == int(stat.st_ino):
                offset = int(cur.get("byte_offset", 0))
                if 0 <= offset <= int(stat.st_size):
                    backlog += int(stat.st_size) - offset
                    continue
            backlog += int(stat.st_size)
    return backlog


def parse_host_port(url: str, default_host: str = "0.0.0.0", default_port: int = 8081) -> tuple[str, int]:
    """Extract (host, port) from a URL such as http://192.168.50.30:8081."""
    parsed = urlparse(url)
    host = parsed.hostname or default_host
    port = parsed.port or default_port
    return host, int(port)


class TelemetryPusher:
    """Single-slot coalescing background pusher so MES outages never block OT callbacks (F-B07b)."""

    def __init__(
        self,
        mes_api_url: str,
        ot_token: str = "",
        timeout_s: float = 1.0,
        post_fn: Optional[Callable[[str, Dict[str, Any], float, str], None]] = None,
    ) -> None:
        self._endpoint = f"{mes_api_url.rstrip('/')}/api/telemetry/state"
        self._ot_token = ot_token
        self._timeout_s = float(timeout_s)
        self._post_fn = post_fn or self._default_post
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._pending: Optional[Dict[str, Any]] = None
        self.sent_count = 0
        self.dropped_count = 0
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    @staticmethod
    def _default_post(url: str, payload: Dict[str, Any], timeout_s: float, ot_token: str) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        headers = {"Content-Type": "application/json"}
        if ot_token:
            headers["X-OT-Token"] = ot_token
        req = urllib.request.Request(url, data=body, headers=headers, method="POST")
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            resp.read()

    def submit(self, snapshot: Dict[str, Any]) -> None:
        """Overwrite any unsent older snapshot and wake worker immediately (non-blocking)."""
        with self._lock:
            self._pending = dict(snapshot)
        self._wake.set()

    def _worker(self) -> None:
        while not self._stop.is_set():
            self._wake.wait(timeout=0.5)
            self._wake.clear()
            while not self._stop.is_set():
                with self._lock:
                    payload = self._pending
                    self._pending = None
                if payload is None:
                    break
                try:
                    self._post_fn(self._endpoint, payload, self._timeout_s, self._ot_token)
                    self.sent_count += 1
                except (urllib.error.URLError, TimeoutError, OSError, ValueError):
                    self.dropped_count += 1

    def stop(self, timeout_s: float = 1.5) -> None:
        self._stop.set()
        self._wake.set()
        self._thread.join(timeout=timeout_s)


class MesBridgeServer:
    """Lightweight stdlib HTTP server implementing BRG-01 (/bridge/work-order), BRG-02, BRG-03."""

    def __init__(
        self,
        host: str,
        port: int,
        on_work_order: Callable[[Dict[str, Any]], Dict[str, Any]],
        on_command: Callable[[Dict[str, Any]], Dict[str, Any]],
        on_health: Callable[[], Dict[str, Any]],
        ot_token: str = "",
    ) -> None:
        self._on_work_order = on_work_order
        self._on_command = on_command
        self._on_health = on_health
        self._ot_token = ot_token
        bridge = self

        class _Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                del format, args

            def _send_json(self, status: int, body: Dict[str, Any]) -> None:
                raw = json.dumps(body, ensure_ascii=False).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def _authorized(self) -> bool:
                if not bridge._ot_token:
                    return True
                token = self.headers.get("X-OT-Token", "")
                return hmac.compare_digest(token, bridge._ot_token)

            def _read_json(self) -> Optional[Dict[str, Any]]:
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                except ValueError:
                    return None
                if length <= 0 or length > 65536:
                    return None
                raw = self.rfile.read(length)
                try:
                    data = json.loads(raw.decode("utf-8"))
                except (UnicodeDecodeError, json.JSONDecodeError):
                    return None
                return data if isinstance(data, dict) else None

            def do_GET(self) -> None:  # noqa: N802
                if self.path.split("?", 1)[0] != "/bridge/health":
                    self._send_json(404, {"detail": "Not found"})
                    return
                try:
                    self._send_json(200, bridge._on_health())
                except Exception as exc:
                    self._send_json(500, {"detail": str(exc)})

            def do_POST(self) -> None:  # noqa: N802
                if not self._authorized():
                    self._send_json(401, {"detail": "Invalid X-OT-Token"})
                    return
                path = self.path.split("?", 1)[0]
                if path not in ("/bridge/work-order", "/bridge/command"):
                    self._send_json(404, {"detail": "Not found"})
                    return
                payload = self._read_json()
                if payload is None:
                    self._send_json(400, {"detail": "Invalid JSON body"})
                    return
                try:
                    if path == "/bridge/work-order":
                        required = ("target_part_type", "tray_capacity", "exp_tag", "jig_ver", "run_id")
                        if any(k not in payload for k in required):
                            self._send_json(400, {"detail": "Missing work-order field"})
                            return
                        result = bridge._on_work_order(payload)
                    else:
                        if not payload.get("command"):
                            self._send_json(400, {"detail": "Missing command"})
                            return
                        result = bridge._on_command(payload)
                    self._send_json(200, result)
                except TimeoutError as exc:
                    self._send_json(504, {"accepted": False, "message": str(exc)})
                except Exception as exc:
                    self._send_json(500, {"accepted": False, "message": str(exc)})

        self._httpd = ThreadingHTTPServer((host, port), _Handler)
        self._httpd.daemon_threads = True
        self._thread: Optional[threading.Thread] = None

    @property
    def port(self) -> int:
        return int(self._httpd.server_address[1])

    def start(self) -> None:
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()
        if self._thread is not None:
            self._thread.join(timeout=1.5)


def env_ot_token(explicit: str = "") -> str:
    return explicit or os.environ.get("OT_BRIDGE_TOKEN", "")


class ActiveOrderPoller:
    """Backup poller for API-04 (/api/work-orders/active) when OT restarts after MES (F-B07a)."""

    def __init__(
        self,
        mes_api_url: str,
        on_work_order: Callable[[Dict[str, Any]], Dict[str, Any]],
        ot_token: str = "",
        interval_s: float = 5.0,
        timeout_s: float = 1.5,
        fetch_fn: Optional[Callable[[str, float, str], Optional[Dict[str, Any]]]] = None,
    ) -> None:
        self._endpoint = f"{mes_api_url.rstrip('/')}/api/work-orders/active"
        self._on_work_order = on_work_order
        self._ot_token = ot_token
        self._interval_s = float(interval_s)
        self._timeout_s = float(timeout_s)
        self._fetch_fn = fetch_fn or self._default_fetch
        self._lock = threading.Lock()
        self._last_run_id: Optional[str] = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    @staticmethod
    def _default_fetch(url: str, timeout_s: float, ot_token: str) -> Optional[Dict[str, Any]]:
        headers = {"X-OT-Token": ot_token} if ot_token else {}
        req = urllib.request.Request(url, headers=headers, method="GET")
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                if resp.status != 200:
                    return None
                data = json.loads(resp.read().decode("utf-8"))
                return data if isinstance(data, dict) else None
        except (urllib.error.URLError, TimeoutError, OSError, ValueError):
            return None

    def mark_applied(self, run_id: str) -> None:
        with self._lock:
            self._last_run_id = run_id

    def poll_once(self) -> bool:
        order = self._fetch_fn(self._endpoint, self._timeout_s, self._ot_token)
        if not order or not order.get("run_id"):
            return False
        run_id = str(order["run_id"])
        with self._lock:
            if run_id == self._last_run_id:
                return False
        try:
            res = self._on_work_order(order)
            if res.get("accepted"):
                self.mark_applied(run_id)
                return True
        except Exception:
            pass
        return False

    def start(self) -> None:
        if self._thread is not None:
            return

        def _loop() -> None:
            while not self._stop.wait(timeout=self._interval_s):
                self.poll_once()

        self._thread = threading.Thread(target=_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)

