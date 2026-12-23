"""Unit tests for MES backend (TelemetryHub, Ingest validation, Agent fallback, Bridge relay)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import httpx
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from app.agent import RECOVERY_SOP
from app.analytics import _delta_pct
from app.config import Settings
from app.db import Database
from app.main import create_app
from app.telemetry import TelemetryHub


class _DownDatabase(Database):
    """Simulates stopped PostgreSQL container without waiting on network sockets."""

    def __init__(self) -> None:
        self._ping_ok = False

    async def ping(self) -> bool:
        return False

    async def init_schema(self) -> None:
        return None

    async def dispose(self) -> None:
        return None

    def session(self):  # type: ignore[override]
        raise ConnectionRefusedError("PostgreSQL is down")

    def read_only_session(self):  # type: ignore[override]
        raise ConnectionRefusedError("PostgreSQL is down")


@pytest.mark.asyncio
async def test_telemetry_and_health_survive_postgres_outage() -> None:
    """IT/OT isolation: API-08/09a/01 must keep working when PostgreSQL is stopped."""
    async def _bridge_handler(request: httpx.Request) -> httpx.Response:
        if request.url.path == "/bridge/health":
            return httpx.Response(200, json={"ros_master_alive": True, "clock_valid": True, "cell_state": "IDLE"})
        if request.url.path == "/bridge/command":
            return httpx.Response(200, json={"accepted": True, "current_cell_state": "IDLE", "current_amr_state": "WAIT_TRAY", "message": "ok"})
        return httpx.Response(404)

    transport = httpx.MockTransport(_bridge_handler)
    async with httpx.AsyncClient(transport=transport) as cli:
        cfg = Settings(ot_bridge_token="tok", gms_api_key="")
        app = create_app(settings=cfg, db=_DownDatabase(), telemetry=TelemetryHub(), http_client=cli)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as api:
            # Unauthorized telemetry rejected
            r = await api.post("/api/telemetry/state", json={"cell_state": "IDLE"})
            assert r.status_code == 401

            # Authorized telemetry accepted even with DB down
            snap = {
                "timestamp": "2026-12-17T16:00:00+09:00",
                "run_id": "r_offline",
                "cell_state": "PLACE_OK",
                "amr_state": "WAIT_TRAY",
                "last_fail_code": "NONE",
                "fail_event_seq": 0,
            }
            r = await api.post("/api/telemetry/state", json=snap, headers={"X-OT-Token": "tok"})
            assert r.status_code == 202

            cur = await api.get("/api/status/current")
            assert cur.status_code == 200
            body = cur.json()
            assert body["ot_online"] is True
            assert body["snapshot"]["cell_state"] == "PLACE_OK"

            health = await api.get("/api/health")
            assert health.status_code == 200
            assert health.json()["db_connected"] is False
            assert health.json()["ot_bridge_online"] is True

            # Operator command still reaches OT bridge
            cmd_res = await api.post("/api/operator-cmd", json={"command": "START", "target_fsm": "ALL"})
            assert cmd_res.status_code == 200
            assert cmd_res.json()["accepted"] is True

            # DB-backed query returns 503 cleanly instead of crashing
            runs_res = await api.get("/api/runs")
            assert runs_res.status_code == 503


@pytest.mark.asyncio
async def test_telemetry_hub_edge_triggers_alert_only_on_seq_increment() -> None:
    hub = TelemetryHub()
    frames = []

    async def _collect() -> None:
        async for chunk in hub.stream(heartbeat_s=0.5):
            frames.append(chunk)
            if len(frames) >= 4:
                break

    import asyncio

    task = asyncio.create_task(_collect())
    await asyncio.sleep(0.02)
    hub.publish_snapshot({"cell_state": "ERROR", "last_fail_code": "VIS_GLARE_FAIL", "fail_event_seq": 1, "run_id": "r1"})
    # Duplicate sequence must NOT emit another alert_fail_code
    hub.publish_snapshot({"cell_state": "ERROR", "last_fail_code": "VIS_GLARE_FAIL", "fail_event_seq": 1, "run_id": "r1"})
    await asyncio.wait_for(task, timeout=2.0)

    alert_frames = [f for f in frames if "event: alert_fail_code" in f]
    assert len(alert_frames) == 1
    assert "VIS_GLARE_FAIL" in alert_frames[0]


@pytest.mark.asyncio
async def test_ingest_batch_size_limit_and_poison_line_rejection() -> None:
    app = create_app(settings=Settings(), db=_DownDatabase(), telemetry=TelemetryHub())
    async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as api:
        too_many_runs = {"rows": [{} for _ in range(201)]}
        r = await api.post("/api/ingest/runs", json=too_many_runs)
        assert r.status_code == 413

        too_many_events = {"items": [{} for _ in range(501)]}
        r = await api.post("/api/ingest/events", json=too_many_events)
        assert r.status_code == 413

        # Pure poison rows without valid rows return 200 with rejected[] (zero DB write attempted)
        poison_only = {"rows": [{"row_hash": "short", "fail_code": "BOGUS"}]}
        r = await api.post("/api/ingest/runs", json=poison_only)
        assert r.status_code == 200
        data = r.json()
        assert data["received"] == 1
        assert data["inserted"] == 0
        assert len(data["rejected"]) == 1
        assert data["rejected"][0]["index"] == 0


@pytest.mark.asyncio
async def test_agent_rule_based_fallback_and_rate_limit() -> None:
    cfg = Settings(gms_api_key="", agent_rate_limit_per_min=8)
    app = create_app(settings=cfg, db=_DownDatabase(), telemetry=TelemetryHub())
    async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as api:
        for fc in RECOVERY_SOP:
            r = await api.post("/api/agent/diagnose", json={"run_id": "r1", "fail_code": fc})
            assert r.status_code == 200
            data = r.json()
            assert data["fallback"] is True
            assert len(data["summary_lines"]) == 3
            assert data["latency_ms"] < 5000

        q = await api.post("/api/agent/query", json={"question": "도킹 오차 보여줘"})
        assert q.status_code == 200
        assert q.json()["fallback"] is True

        rep = await api.post("/api/agent/report", json={"baseline_exp_tag": "baseline_sim", "target_exp_tag": "imp1"})
        assert rep.status_code == 200
        assert rep.json()["fallback"] is True

        # Next call exceeds rate_limit_per_min=8 -> 429
        r_limit = await api.post("/api/agent/query", json={"question": "rate limit check"})
        assert r_limit.status_code == 429


def test_delta_pct_zero_and_none_safety() -> None:
    assert _delta_pct(None, 10.0) is None
    assert _delta_pct(10.0, None) is None
    assert _delta_pct(0.0, 5.0) is None
    assert _delta_pct(100.0, 80.0) == -20.0


@pytest.mark.asyncio
async def test_gemini_single_shot_and_react_query_headers() -> None:
    from app.agent import MonitoringAgent

    seen_headers = []
    call_count = [0]

    async def _gemini_handler(request: httpx.Request) -> httpx.Response:
        seen_headers.append(request.headers.get("x-goog-api-key"))
        call_count[0] += 1
        body = request.read().decode("utf-8")
        # Single-Shot endpoints pass responseMimeType=application/json and omit functionDeclarations
        if "responseMimeType" in body:
            if "attention_scores" in body:
                payload_txt = (
                    '{"brief_lines":["[NORMAL] 비전·도킹 정상","2-Slot 대기 0%"],'
                    '"top_priority_zone":"비전 · 조명 (D435i)","next_imp_proposals":["v1_diffuser 유지"]}'
                )
            else:
                payload_txt = (
                    '{"summary_lines":["원인: D435i 난반사 초과.","영향: 적재 일시 대기.","조치: 디퓨저 점검 후 CONFIRM_RECOVERY."],'
                    '"timeline_bullets":["INSPECT_HOLD -> ERROR (VIS_GLARE_FAIL)"],'
                    '"past_case_hint":null}'
                )
            return httpx.Response(
                200,
                json={
                    "usageMetadata": {"promptTokenCount": 140, "candidatesTokenCount": 45},
                    "candidates": [{"content": {"parts": [{"text": payload_txt}]}}],
                },
            )
        if call_count[0] == 3:
            return httpx.Response(
                200,
                json={
                    "usageMetadata": {"promptTokenCount": 120, "candidatesTokenCount": 25},
                    "candidates": [
                        {
                            "content": {
                                "parts": [
                                    {"functionCall": {"name": "get_recovery_sop", "args": {"fail_code": "VIS_GLARE_FAIL"}}}
                                ]
                            }
                        }
                    ],
                },
            )
        return httpx.Response(
            200,
            json={
                "usageMetadata": {"promptTokenCount": 180, "candidatesTokenCount": 40},
                "candidates": [{"content": {"parts": [{"text": "도킹 평균 1.2mm입니다."}]}}],
            },
        )

    transport = httpx.MockTransport(_gemini_handler)
    cfg = Settings(
        gms_api_key="test-gms-secret",
        llm_model_track_a="gemini-2.5-flash-lite",
        llm_model_track_b="gemini-2.5-flash",
    )
    hub = TelemetryHub()
    hub.publish_snapshot({"cell_state": "INSPECT", "amr_state": "IDLE", "last_fail_code": "NONE"})
    hub.publish_snapshot({"cell_state": "ERROR", "amr_state": "IDLE", "last_fail_code": "VIS_GLARE_FAIL"})

    agent = MonitoringAgent(_DownDatabase(), cfg, gemini_transport=transport)
    diag = await agent.diagnose(run_id="r1", fail_code="VIS_GLARE_FAIL", ring_snapshots=hub.recent_snapshots(10))
    hb = await agent.health_brief(exp_tag="dev_test", live_snapshot=hub.recent_snapshots(1)[-1])
    q = await agent.query(question="도킹 오차 알려줘")

    assert seen_headers == ["test-gms-secret"] * 4
    assert diag["fallback"] is False
    assert diag["model_used"] == "gemini-2.5-flash-lite"
    assert len(diag["summary_lines"]) == 3
    assert len(diag["timeline_bullets"]) >= 1
    assert len(diag["time_capsule"]["steps"]) == 2
    assert diag["token_usage"] == {"prompt": 140, "completion": 45}
    assert hb["fallback"] is False
    assert hb["top_priority_zone"] == "비전 · 조명 (D435i)"
    assert q["fallback"] is False
    assert "get_recovery_sop" in q["tools_used"]


@pytest.mark.asyncio
async def test_resolution_validation_and_operator_cmd_db_down() -> None:
    from app.models import ResolutionCreateRequest
    from pydantic import ValidationError

    with pytest.raises(ValidationError):
        ResolutionCreateRequest(run_id="r_bad", fail_code="UNKNOWN_CODE", action_category="OTHER", operator_note="bad")

    ok_req = ResolutionCreateRequest(
        run_id="r_res_01",
        fail_code="VIS_GLARE_FAIL",
        action_category="DIFFUSER_ADJUST",
        operator_note="링조명 디퓨저 각도 보정",
        sop_update_needed=True,
        sop_draft="반사 심한 608ZZ는 15도 기울임",
    )
    assert ok_req.sop_update_needed is True

    seen_bridge_payloads = []

    async def _bridge_handler(request: httpx.Request) -> httpx.Response:
        seen_bridge_payloads.append(json.loads(request.read().decode("utf-8")))
        return httpx.Response(200, json={"accepted": True, "message": "recovered"})

    async with httpx.AsyncClient(transport=httpx.MockTransport(_bridge_handler)) as mock_bridge:
        app = create_app(
            settings=Settings(gms_api_key=""),
            db=_DownDatabase(),
            telemetry=TelemetryHub(),
            http_client=mock_bridge,
        )
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as api:
            r = await api.post("/api/resolutions", json=ok_req.model_dump())
            assert r.status_code == 503

            cmd_res = await api.post(
                "/api/operator-cmd",
                json={
                    "command": "CONFIRM_RECOVERY",
                    "target_fsm": "ALL",
                    "operator_note": "디퓨저 각도 보정",
                    "fail_code": "VIS_GLARE_FAIL",
                    "action_category": "DIFFUSER_ADJUST",
                    "sop_update_needed": True,
                },
            )
            assert cmd_res.status_code == 200
            assert cmd_res.json()["accepted"] is True
            # Ensure RPi OT bridge strictly receives frozen 3-field payload only
            assert seen_bridge_payloads == [
                {"command": "CONFIRM_RECOVERY", "target_fsm": "ALL", "operator_note": "디퓨저 각도 보정"}
            ]


@pytest.mark.asyncio
async def test_health_brief_and_diagnose_slot_interlock_context() -> None:
    hub = TelemetryHub()
    hub.publish_snapshot(
        {
            "cell_state": "ERROR",
            "amr_state": "MOVING_NEXT",
            "estop_latched": False,
            "interrupted_slots": [{"slot": "SLOT_B", "fsm": "ON_AMR"}],
        }
    )
    cfg = Settings(gms_api_key="")
    app = create_app(settings=cfg, db=_DownDatabase(), telemetry=hub)
    async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as api:
        diag = await api.post("/api/agent/diagnose", json={"run_id": "r_slot", "fail_code": "COM_TIMEOUT"})
        assert diag.status_code == 200
        d = diag.json()
        assert d["fallback"] is True
        assert "RESUME_RETURN" in "\n".join(d["summary_lines"])
        assert d["interrupted_slots"] == [{"slot": "SLOT_B", "fsm": "ON_AMR"}]

        hb = await api.post("/api/agent/health-brief", json={"exp_tag": "dev_test", "recent_batches": 10})
        assert hb.status_code == 200
        b = hb.json()
        assert b["severity"] == "UNKNOWN"
        assert b["fallback"] is True
        assert len(b["brief_lines"]) >= 2


def test_run_ingest_row_enforces_cycle_batch_nulls() -> None:
    from app.models import RunIngestRow
    from pydantic import ValidationError

    base = {
        "source_line_hash": "a" * 32,
        "run_id": "r_null_check",
        "exp_tag": "dev_test",
        "jig_ver": "v2_suction_real",
        "mode": "real",
        "part_type": "607ZZ",
        "verdict": "OK",
        "total_ms": 1000,
        "recovery_ms": 0,
        "fail_code": "NONE",
        "recorded_at": "2026-12-22T19:00:00+09:00",
    }

    # Valid CYCLE and BATCH rows
    RunIngestRow(**base, record_type="CYCLE", handover_wait_ms=0, place_err_mm=1.2)
    RunIngestRow(**base, record_type="BATCH", dock_pos_err_mm=1.64, dock_yaw_err_deg=0.83)

    # Invalid inapplicable numeric values must be rejected
    with pytest.raises(ValidationError):
        RunIngestRow(**base, record_type="CYCLE", dock_pos_err_mm=0.0)
    with pytest.raises(ValidationError):
        RunIngestRow(**base, record_type="CYCLE", dock_yaw_err_deg=0.0)
    with pytest.raises(ValidationError):
        RunIngestRow(**base, record_type="BATCH", handover_wait_ms=0)
    with pytest.raises(ValidationError):
        RunIngestRow(**base, record_type="BATCH", place_err_mm=0.0)


def test_event_ingest_row_accepts_normal_event() -> None:
    from app.models import EventIngestRow

    ev = EventIngestRow(
        source_line_hash="b" * 32,
        recorded_at="2026-12-22T19:00:00+09:00",
        run_id="r_ev_check",
        exp_tag="dev_test",
        jig_ver="v2_suction_real",
        mode="real",
        state="IDLE",
        event="NG_DROP_COMPLETE",
        step_ms=120,
        fail_code="NONE",
        meta={"target_slot": "NG_ZONE", "pocket_idx": -1},
    )
    assert ev.event == "NG_DROP_COMPLETE"


