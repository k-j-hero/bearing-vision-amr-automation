"""Live PostgreSQL 16 integration tests (runs when TEST_DATABASE_URL is configured)."""

from __future__ import annotations

import os
import sys
from pathlib import Path

import httpx
import pytest
from sqlalchemy import text

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from app.config import Settings
from app.db import Database
from app.main import create_app
from app.telemetry import TelemetryHub

TEST_DB_URL = os.environ.get("TEST_DATABASE_URL", "")
pytestmark = pytest.mark.skipif(not TEST_DB_URL, reason="TEST_DATABASE_URL not configured")


@pytest.mark.asyncio
async def test_live_postgres_idempotent_ingest_compare_and_work_orders() -> None:
    db = Database(TEST_DB_URL)
    await db.init_schema()
    async with db.session() as sess:
        await sess.execute(text("TRUNCATE TABLE work_orders, runs, events RESTART IDENTITY CASCADE"))

    async def _bridge(request: httpx.Request) -> httpx.Response:
        if request.url.path == "/bridge/work-order":
            return httpx.Response(200, json={"accepted": True, "message": "applied"})
        return httpx.Response(200, json={"ros_master_alive": True})

    try:
        async with httpx.AsyncClient(transport=httpx.MockTransport(_bridge)) as cli:
            cfg = Settings(database_url=TEST_DB_URL, gms_api_key="")
            app = create_app(settings=cfg, db=db, telemetry=TelemetryHub(), http_client=cli)
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as api:
                # Work orders lifecycle
                r_wo = await api.post(
                    "/api/work-orders",
                    json={
                        "run_id": "20261217_sim_01",
                        "target_part_type": "608ZZ",
                        "tray_capacity": 6,
                        "exp_tag": "baseline_sim",
                        "jig_ver": "v0_raw",
                    },
                )
                assert r_wo.status_code == 201
                assert r_wo.json()["bridge_synced"] is True

                # Duplicate run_id -> 409
                r_dup = await api.post(
                    "/api/work-orders",
                    json={"run_id": "20261217_sim_01", "exp_tag": "baseline_sim", "jig_ver": "v0_raw"},
                )
                assert r_dup.status_code == 409

                # Ingest runs (accepts both log_shipper 'rows'/'row_hash' + poison row isolation)
                run_batch = {
                    "rows": [
                        {
                            "row_hash": "a" * 64,
                            "run_id": "20261217_sim_01",
                            "exp_tag": "baseline_sim",
                            "jig_ver": "v0_raw",
                            "mode": "sim",
                            "record_type": "CYCLE",
                            "part_type": "608ZZ",
                            "verdict": "OK",
                            "total_ms": 1000,
                            "handover_wait_ms": 0,
                            "recovery_ms": 0,
                            "place_err_mm": 1.2,
                            "dock_pos_err_mm": None,
                            "dock_yaw_err_deg": None,
                            "fail_code": "NONE",
                            "recorded_at": "2026-12-17T16:00:00+09:00",
                        },
                        {
                            "row_hash": "b" * 64,
                            "run_id": "20261217_sim_01",
                            "exp_tag": "baseline_sim",
                            "jig_ver": "v0_raw",
                            "mode": "sim",
                            "record_type": "BATCH",
                            "part_type": "608ZZ",
                            "verdict": "OK",
                            "total_ms": 5000,
                            "handover_wait_ms": None,
                            "recovery_ms": 0,
                            "place_err_mm": None,
                            "dock_pos_err_mm": 4.0,
                            "dock_yaw_err_deg": 0.8,
                            "fail_code": "NONE",
                            "recorded_at": "2026-12-17T16:00:10+09:00",
                        },
                        {"row_hash": "c" * 64, "fail_code": "INVALID_CODE"},
                    ]
                }
                r1 = await api.post("/api/ingest/runs", json=run_batch)
                assert r1.status_code == 200
                assert r1.json()["inserted"] == 2
                assert len(r1.json()["rejected"]) == 1

                # Re-ingest same batch -> idempotent skip
                r2 = await api.post("/api/ingest/runs", json=run_batch)
                assert r2.status_code == 200
                assert r2.json()["inserted"] == 0
                assert r2.json()["skipped"] == 2

                # Ingest target cohort + compare KPIs
                r_tgt = await api.post(
                    "/api/ingest/runs",
                    json={
                        "items": [
                            {
                                "source_line_hash": "d" * 64,
                                "run_id": "20261217_sim_02",
                                "exp_tag": "imp1_tray",
                                "jig_ver": "v1_tray",
                                "mode": "sim",
                                "record_type": "CYCLE",
                                "part_type": "608ZZ",
                                "verdict": "OK",
                                "total_ms": 800,
                                "handover_wait_ms": 0,
                                "recovery_ms": 0,
                                "place_err_mm": 0.9,
                                "dock_pos_err_mm": None,
                                "dock_yaw_err_deg": None,
                                "fail_code": "NONE",
                                "recorded_at": "2026-12-17T16:05:00+09:00",
                            }
                        ]
                    },
                )
                assert r_tgt.status_code == 200 and r_tgt.json()["inserted"] == 1

                cmp_res = await api.get(
                    "/api/analytics/compare",
                    params={"baseline_exp_tag": "baseline_sim", "target_exp_tag": "imp1_tray"},
                )
                assert cmp_res.status_code == 200
                cmp_body = cmp_res.json()
                assert cmp_body["baseline"]["cycle_total_ms"]["avg"] == 1000.0
                assert cmp_body["target"]["cycle_total_ms"]["avg"] == 800.0
                assert cmp_body["delta_pct"]["cycle_total_ms_avg_pct"] == -20.0
                assert cmp_body["delta_pct"]["dock_pos_err_mm_avg_pct"] is None

                csv_res = await api.get("/api/runs/export", params={"exp_tag": "baseline_sim"})
                assert csv_res.status_code == 200
                lines = csv_res.text.strip().splitlines()
                assert len(lines) == 3

                ev_res = await api.post(
                    "/api/ingest/events",
                    json={
                        "rows": [
                            {
                                "event_hash": "e" * 64,
                                "recorded_at": "2026-12-17T16:00:01+09:00",
                                "run_id": "20261217_sim_01",
                                "exp_tag": "baseline_sim",
                                "jig_ver": "v0_raw",
                                "mode": "sim",
                                "state": "PLACE_OK",
                                "event": "CYCLE_COMPLETE",
                                "step_ms": 1000,
                                "fail_code": "NONE",
                                "meta": {"slot": "SLOT_A"},
                            }
                        ]
                    },
                )
                assert ev_res.status_code == 200 and ev_res.json()["inserted"] == 1
    finally:
        await db.dispose()


class _ToggleableDatabase(Database):
    """Wraps real PG16 Database to test Store-and-Forward resilience during DB outage."""

    def __init__(self, url: str) -> None:
        super().__init__(url)
        self.outage = False

    def session(self):  # type: ignore[override]
        if self.outage:
            raise ConnectionRefusedError("Simulated PostgreSQL outage")
        return super().session()

    def read_only_session(self):  # type: ignore[override]
        if self.outage:
            raise ConnectionRefusedError("Simulated PostgreSQL outage")
        return super().read_only_session()


@pytest.mark.asyncio
async def test_5_fail_codes_agent_diagnose_and_recovery_ingest() -> None:
    """Gate 3 F-C09b: Verify all 5 operational fail_codes ingest, alert, and diagnose cleanly."""
    db = Database(TEST_DB_URL)
    await db.init_schema()
    async with db.session() as sess:
        await sess.execute(text("TRUNCATE TABLE work_orders, runs, events RESTART IDENTITY CASCADE"))

    faults = [
        ("VIS_GLARE_FAIL", "INSPECT", "VISION_GLARE_GATE"),
        ("JIG_GRASP_FAIL", "PICK", "PICK_PLACE_FAILED"),
        ("CAL_MARKER_MISS", "INSPECT", "VISION_CAL_MISS"),
        ("DOCK_TOL_EXCEED", "RETURN_DOCK_ERROR", "FAULT_RETURN_DOCK_ERROR"),
        ("COM_TIMEOUT", "ERROR", "GLOBAL_ESTOP"),
    ]
    hub = TelemetryHub()
    try:
        cfg = Settings(database_url=TEST_DB_URL, gms_api_key="", agent_rate_limit_per_min=60)
        app = create_app(settings=cfg, db=db, telemetry=hub)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as api:
            run_items = []
            event_items = []
            for idx, (fc, st, ev_name) in enumerate(faults):
                rid = f"20261217_fault_{idx}"
                run_items.append(
                    {
                        "source_line_hash": f"f{idx}" + "0" * 62,
                        "run_id": rid,
                        "exp_tag": "fault_suite",
                        "jig_ver": "v0_raw",
                        "mode": "sim",
                        "record_type": "CYCLE" if idx < 3 else "BATCH",
                        "part_type": "608ZZ",
                        "verdict": "NG",
                        "total_ms": 1500 + idx * 100,
                        "handover_wait_ms": 0 if idx < 3 else None,
                        "recovery_ms": 400 + idx * 50,
                        "place_err_mm": None,
                        "dock_pos_err_mm": 12.5 if idx == 3 else None,
                        "dock_yaw_err_deg": 4.2 if idx == 3 else None,
                        "fail_code": fc,
                        "recorded_at": f"2026-12-17T17:0{idx}:10+09:00",
                    }
                )
                event_items.append(
                    {
                        "source_line_hash": f"e{idx}" + "1" * 62,
                        "recorded_at": f"2026-12-17T17:0{idx}:05+09:00",
                        "run_id": rid,
                        "exp_tag": "fault_suite",
                        "jig_ver": "v0_raw",
                        "mode": "sim",
                        "state": st,
                        "event": ev_name,
                        "step_ms": 300,
                        "fail_code": fc,
                        "meta": {"injected": True},
                    }
                )

            assert (await api.post("/api/ingest/runs", json={"items": run_items})).json()["inserted"] == 5
            assert (await api.post("/api/ingest/events", json={"items": event_items})).json()["inserted"] == 5

            cmp_res = (await api.get("/api/analytics/compare", params={"baseline_exp_tag": "fault_suite"})).json()
            assert cmp_res["baseline"]["recovery_ms"]["recovery_n"] == 5
            for fc, _, _ in faults:
                assert cmp_res["baseline"]["fail_code_dist"][fc] == 1

            for idx, (fc, st, ev_name) in enumerate(faults):
                rid = f"20261217_fault_{idx}"
                diag = await api.post("/api/agent/diagnose", json={"run_id": rid, "fail_code": fc})
                assert diag.status_code == 200
                body = diag.json()
                assert body["fail_code"] == fc
                assert len(body["summary_lines"]) == 3
                assert st in body["summary_lines"][0] and ev_name in body["summary_lines"][0]
    finally:
        await db.dispose()


@pytest.mark.asyncio
async def test_shipper_db_outage_zero_loss_zero_duplicate(tmp_path: Path) -> None:
    """Gate 3 IT-03/F-C09b: Real EdgeLogger + LogShipper survives DB outage with 0 loss and 0 duplicates."""
    import asyncio
    from datetime import datetime
    from zoneinfo import ZoneInfo

    logistics_root = Path(__file__).resolve().parents[3] / "bearing_ws" / "src" / "bearing_logistics"
    sys.path.insert(0, str(logistics_root))
    from bearing_logistics_py.edge_logger import EdgeLogger
    from bearing_logistics_py.log_shipper import LogShipper, ShipResult

    db = _ToggleableDatabase(TEST_DB_URL)
    await db.init_schema()
    async with db.session() as sess:
        await sess.execute(text("TRUNCATE TABLE work_orders, runs, events RESTART IDENTITY CASCADE"))

    kst = ZoneInfo("Asia/Seoul")
    tick = [0]

    def _now() -> datetime:
        tick[0] += 1
        return datetime(2026, 12, 17, 18, 0, tick[0], tzinfo=kst)

    log_root = tmp_path / "logs" / "dev"
    logger = EdgeLogger(log_dir=log_root, run_id="20261217_outage_01", mode="sim", now_fn=_now)
    cursor_path = tmp_path / "cursor.json"
    dlq_path = tmp_path / "dlq.jsonl"
    loop = asyncio.get_running_loop()

    try:
        cfg = Settings(database_url=TEST_DB_URL, gms_api_key="")
        app = create_app(settings=cfg, db=db, telemetry=TelemetryHub())
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as api:

            class _BridgeTransport:
                def post_batch(self, endpoint: str, payload: dict, timeout_s: float) -> ShipResult:
                    fut = asyncio.run_coroutine_threadsafe(api.post(endpoint, json=payload, timeout=timeout_s), loop)
                    resp = fut.result(timeout=5.0)
                    if resp.status_code >= 400:
                        return ShipResult(accepted=False, error=f"HTTP {resp.status_code}")
                    data = resp.json()
                    return ShipResult(
                        accepted=True,
                        inserted=int(data.get("inserted", 0)),
                        skipped=int(data.get("skipped", 0)),
                        rejected=tuple(data.get("rejected", ())),
                    )

            shipper = LogShipper(log_root, cursor_path, dlq_path, transport=_BridgeTransport())

            # Phase 1: DB up -> ship 2 runs + 2 events
            logger.log_cycle("608ZZ", "OK", 1100, 0, 0, 1.1, "NONE")
            logger.log_batch("608ZZ", "OK", 4200, 3.2, 0.7, 0, "NONE")
            logger.log_event("PLACE_OK", "CYCLE_COMPLETE", 1100, "NONE", {"slot": "SLOT_A"})
            logger.log_event("WAIT_TRAY", "BATCH_COMPLETE", 4200, "NONE", {"slot": "SLOT_A"})
            await asyncio.to_thread(shipper.poll_once)

            async with db.read_only_session() as sess:
                assert (await sess.execute(text("SELECT COUNT(*) FROM runs"))).scalar_one() == 2
                assert (await sess.execute(text("SELECT COUNT(*) FROM events"))).scalar_one() == 2

            # Phase 2: DB outage -> OT logs 3 more runs + 3 more events; shipper holds backlog safely
            db.outage = True
            logger.log_cycle("608ZZ", "OK", 1050, 0, 0, 0.9, "NONE")
            logger.log_cycle("606ZZ", "NG", 1400, 200, 350, None, "VIS_GLARE_FAIL")
            logger.log_batch("608ZZ", "OK", 4100, 2.9, 0.5, 0, "NONE")
            logger.log_event("ERROR", "VISION_GLARE_GATE", 250, "VIS_GLARE_FAIL", {"glare": 0.24})
            logger.log_event("IDLE", "RECOVERY_DONE", 350, "NONE", {"recovery_ms": 350})
            logger.log_event("WAIT_TRAY", "BATCH_COMPLETE", 4100, "NONE", {"slot": "SLOT_B"})
            await asyncio.to_thread(shipper.poll_once)
            assert shipper.current_backoff_s() > 0.0

            # Phase 3: DB recovers -> flush backlog -> exact 5 runs, 5 events (0 loss!)
            db.outage = False
            await asyncio.to_thread(shipper.poll_once)
            assert shipper.current_backoff_s() == 0.0

            async with db.read_only_session() as sess:
                assert (await sess.execute(text("SELECT COUNT(*) FROM runs"))).scalar_one() == 5
                assert (await sess.execute(text("SELECT COUNT(*) FROM events"))).scalar_one() == 5

            # Phase 4: Simulate lost cursor / full replay -> ON CONFLICT keeps exact counts (0 duplicates!)
            cursor_path.unlink()
            replay_shipper = LogShipper(log_root, cursor_path, dlq_path, transport=_BridgeTransport())
            await asyncio.to_thread(replay_shipper.poll_once)

            async with db.read_only_session() as sess:
                assert (await sess.execute(text("SELECT COUNT(*) FROM runs"))).scalar_one() == 5
                assert (await sess.execute(text("SELECT COUNT(*) FROM events"))).scalar_one() == 5
    finally:
        await db.dispose()
