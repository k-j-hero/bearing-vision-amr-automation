"""Unit tests for OT HTTP <-> ROS 2 bridge, TelemetryPusher, and shipper backlog."""

from __future__ import annotations

import json
import threading
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any, Dict, List

from bearing_logistics_py.log_shipper import LogShipper, ShipResult
from bearing_logistics_py.mes_bridge import (
    ActiveOrderPoller,
    MesBridgeServer,
    TelemetryPusher,
    compute_shipper_backlog_bytes,
    parse_host_port,
)


def _http_json(method: str, url: str, payload: Dict[str, Any] | None = None, token: str = "") -> tuple[int, Dict[str, Any]]:
    data = None if payload is None else json.dumps(payload).encode("utf-8")
    headers: Dict[str, str] = {}
    if data is not None:
        headers["Content-Type"] = "application/json"
    if token:
        headers["X-OT-Token"] = token
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=2.0) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        return err.code, json.loads(err.read().decode("utf-8"))


def test_mes_bridge_server_endpoints_and_token_auth() -> None:
    seen_wo: List[Dict[str, Any]] = []
    seen_cmd: List[Dict[str, Any]] = []

    def _on_wo(payload: Dict[str, Any]) -> Dict[str, Any]:
        if payload["run_id"] == "timeout_me":
            raise TimeoutError("/mes/set_work_order timed out")
        seen_wo.append(payload)
        return {"accepted": True, "message": "applied"}

    def _on_cmd(payload: Dict[str, Any]) -> Dict[str, Any]:
        seen_cmd.append(payload)
        return {
            "accepted": True,
            "current_cell_state": "IDLE",
            "current_amr_state": "WAIT_TRAY",
            "message": "started",
        }

    def _on_health() -> Dict[str, Any]:
        return {
            "ros_master_alive": True,
            "clock_valid": True,
            "shipper_backlog_bytes": 42,
            "cell_state": "IDLE",
        }

    srv = MesBridgeServer("127.0.0.1", 0, _on_wo, _on_cmd, _on_health, ot_token="ot-secret")
    srv.start()
    base = f"http://127.0.0.1:{srv.port}"
    try:
        st, body = _http_json("GET", f"{base}/bridge/health")
        assert st == 200
        assert body == {
            "ros_master_alive": True,
            "clock_valid": True,
            "shipper_backlog_bytes": 42,
            "cell_state": "IDLE",
        }

        wo_payload = {
            "target_part_type": "608ZZ",
            "tray_capacity": 6,
            "exp_tag": "dev_test",
            "jig_ver": "v0_raw",
            "run_id": "20261217_mock_01",
        }
        st, _ = _http_json("POST", f"{base}/bridge/work-order", wo_payload, token="wrong")
        assert st == 401

        st, _ = _http_json("POST", f"{base}/bridge/work-order", {"run_id": "x"}, token="ot-secret")
        assert st == 400

        st, body = _http_json("POST", f"{base}/bridge/work-order", wo_payload, token="ot-secret")
        assert st == 200
        assert body == {"accepted": True, "message": "applied"}
        assert seen_wo == [wo_payload]

        st, body = _http_json(
            "POST",
            f"{base}/bridge/work-order",
            {**wo_payload, "run_id": "timeout_me"},
            token="ot-secret",
        )
        assert st == 504
        assert body["accepted"] is False

        st, body = _http_json(
            "POST",
            f"{base}/bridge/command",
            {"command": "START", "target_fsm": "ALL", "operator_note": "ui"},
            token="ot-secret",
        )
        assert st == 200
        assert body["accepted"] is True
        assert seen_cmd[0]["command"] == "START"
    finally:
        srv.stop()


def test_telemetry_pusher_non_blocking_and_drops_on_failure() -> None:
    gate = threading.Event()
    received: List[int] = []

    def _post(url: str, payload: Dict[str, Any], timeout_s: float, token: str) -> None:
        del url, timeout_s, token
        if payload.get("fail"):
            raise OSError("MES unreachable")
        received.append(int(payload["seq"]))
        gate.set()

    pusher = TelemetryPusher("http://127.0.0.1:8000", ot_token="t", timeout_s=0.5, post_fn=_post)
    try:
        pusher.submit({"seq": 1, "fail": True})
        deadline = threading.Event()
        while pusher.dropped_count < 1:
            deadline.wait(0.01)
        assert pusher.dropped_count == 1
        assert pusher.sent_count == 0

        pusher.submit({"seq": 2, "fail": False})
        assert gate.wait(timeout=2.0)
        assert received == [2]
        assert pusher.sent_count == 1
    finally:
        pusher.stop()


def test_compute_shipper_backlog_and_parse_host_port(tmp_path: Path) -> None:
    assert parse_host_port("http://192.168.50.30:8081") == ("192.168.50.30", 8081)

    log_dir = tmp_path / "logs" / "dev"
    log_dir.mkdir(parents=True)
    csv_path = log_dir / "runs.csv"
    csv_path.write_text(
        "run_id,exp_tag,jig_ver,mode,record_type,part_type,verdict,total_ms,handover_wait_ms,recovery_ms,place_err_mm,dock_pos_err_mm,dock_yaw_err_deg,fail_code,timestamp\n"
        "r1,dev_test,v0_raw,mock,CYCLE,608ZZ,OK,30,0,0,1.200,,,NONE,2026-12-17T16:00:00+09:00\n",
        encoding="utf-8",
    )
    cursor_path = log_dir / ".shipper_cursor.json"
    dlq_path = log_dir / ".shipper_dlq.log"

    initial_backlog = compute_shipper_backlog_bytes(log_dir, cursor_path)
    assert initial_backlog == csv_path.stat().st_size

    class _AcceptAll:
        def post_batch(self, endpoint: str, payload: Dict[str, Any], timeout_s: float) -> ShipResult:
            del endpoint, timeout_s
            return ShipResult(accepted=True, inserted=len(payload["rows"]))

    shipper = LogShipper(log_dir, cursor_path, dlq_path, transport=_AcceptAll())
    stats = shipper.poll_once()
    assert stats == {"shipped": 1, "dlq": 0, "failed": 0}
    assert compute_shipper_backlog_bytes(log_dir, cursor_path) == 0


def test_active_order_poller_deduplicates_and_survives_outage() -> None:
    applied: List[str] = []
    orders: List[Dict[str, Any] | None] = [
        None,
        {"run_id": "r_100", "target_part_type": "608ZZ", "tray_capacity": 6, "exp_tag": "dev_test", "jig_ver": "v0_raw"},
        {"run_id": "r_100", "target_part_type": "608ZZ", "tray_capacity": 6, "exp_tag": "dev_test", "jig_ver": "v0_raw"},
    ]

    def _fetch(url: str, timeout_s: float, token: str):
        del url, timeout_s, token
        return orders.pop(0) if orders else None

    def _apply(order: Dict[str, Any]) -> Dict[str, Any]:
        applied.append(order["run_id"])
        return {"accepted": True, "message": "ok"}

    poller = ActiveOrderPoller("http://127.0.0.1:8000", on_work_order=_apply, fetch_fn=_fetch)
    assert poller.poll_once() is False
    assert poller.poll_once() is True
    assert poller.poll_once() is False
    assert applied == ["r_100"]
