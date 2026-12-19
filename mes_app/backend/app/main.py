"""FastAPI Single Server for Lightweight MES (IT Level 3, pure Python, no rclpy)."""

from __future__ import annotations

import hmac
import json
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Dict, Optional

import httpx
from fastapi import FastAPI, Header, HTTPException, Query, Request, Response
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import ValidationError
from sqlalchemy import text
from sqlalchemy.exc import IntegrityError

from .agent import MonitoringAgent, RateLimitExceeded
from .analytics import compare_metrics, export_runs_csv, list_experiments, query_events, query_runs
from .config import Settings
from .db import Database
from .models import (
    AgentQueryRequest,
    AgentReportRequest,
    DiagnoseRequest,
    EventIngestRow,
    HealthBriefRequest,
    OperatorCommandRequest,
    ResolutionCreateRequest,
    RunIngestRow,
    WorkOrderCreate,
    WorkOrderStatusPatch,
    extract_ingest_rows,
    normalize_hash_key,
)
from .telemetry import TelemetryHub


def _verify_ot_token(settings: Settings, x_ot_token: Optional[str]) -> None:
    if not settings.ot_bridge_token:
        return
    if not x_ot_token or not hmac.compare_digest(x_ot_token, settings.ot_bridge_token):
        raise HTTPException(status_code=401, detail="Invalid X-OT-Token")


def create_app(
    settings: Optional[Settings] = None,
    db: Optional[Database] = None,
    telemetry: Optional[TelemetryHub] = None,
    http_client: Optional[httpx.AsyncClient] = None,
) -> FastAPI:
    cfg = settings or Settings()
    database = db or Database(cfg.database_url)
    hub = telemetry or TelemetryHub()
    owns_client = http_client is None
    bridge_http = http_client or httpx.AsyncClient()
    agent = MonitoringAgent(database, cfg)

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        try:
            if await database.ping():
                await database.init_schema()
        except Exception:
            # Keep API-08/09/09a live even if PostgreSQL starts later (IT/OT isolation).
            pass
        yield
        if owns_client:
            await bridge_http.aclose()
        if db is None:
            await database.dispose()

    app = FastAPI(title="Bearing Vision AMR MES", version="0.1.0", lifespan=lifespan)
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_methods=["*"],
        allow_headers=["*"],
    )

    # ------------------------------------------------------------------
    # API-01: Health Check
    # ------------------------------------------------------------------
    @app.get("/api/health")
    async def get_health() -> Dict[str, Any]:
        db_ok = await database.ping()
        ot_bridge_online = False
        bridge_health: Optional[Dict[str, Any]] = None
        try:
            headers = {"X-OT-Token": cfg.ot_bridge_token} if cfg.ot_bridge_token else {}
            resp = await bridge_http.get(
                f"{cfg.rpi_bridge_url.rstrip('/')}/bridge/health",
                headers=headers,
                timeout=0.8,
            )
            if resp.status_code == 200:
                bridge_health = resp.json()
                ot_bridge_online = bool(bridge_health.get("ros_master_alive", False))
        except Exception:
            ot_bridge_online = False

        return {
            "status": "ok",
            "db_connected": db_ok,
            "ot_bridge_online": ot_bridge_online or hub.ot_online,
            "ot_last_telemetry_age_ms": hub.last_telemetry_age_ms,
            "bridge_health": bridge_health,
            "gms_configured": bool(cfg.gms_api_key),
            "models": {
                "track_a": cfg.llm_model_track_a,
                "track_b": cfg.llm_model_track_b,
            },
        }

    # ------------------------------------------------------------------
    # API-02 ~ API-05: Work Orders + Operator Bridge Relay
    # ------------------------------------------------------------------
    @app.post("/api/work-orders", status_code=201)
    async def create_work_order(body: WorkOrderCreate) -> Dict[str, Any]:
        try:
            async with database.session() as sess:
                await sess.execute(
                    text("UPDATE work_orders SET status = 'COMPLETED' WHERE status = 'ACTIVE'")
                )
                row = (
                    await sess.execute(
                        text(
                            """
                            INSERT INTO work_orders (run_id, target_part_type, tray_capacity, exp_tag, jig_ver, status)
                            VALUES (:run_id, :part, :cap, :exp_tag, :jig_ver, 'ACTIVE')
                            RETURNING id, run_id, target_part_type, tray_capacity, exp_tag, jig_ver, status, created_at
                            """
                        ),
                        {
                            "run_id": body.run_id,
                            "part": body.target_part_type,
                            "cap": body.tray_capacity,
                            "exp_tag": body.exp_tag,
                            "jig_ver": body.jig_ver,
                        },
                    )
                ).mappings().one()
        except IntegrityError:
            raise HTTPException(status_code=409, detail=f"Duplicate run_id: {body.run_id}")
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

        bridge_synced = False
        bridge_message = "OT bridge unreachable; order queued for RPi active-order poll"
        try:
            headers = {"X-OT-Token": cfg.ot_bridge_token} if cfg.ot_bridge_token else {}
            resp = await bridge_http.post(
                f"{cfg.rpi_bridge_url.rstrip('/')}/bridge/work-order",
                json=body.model_dump(),
                headers=headers,
                timeout=3.0,
            )
            data = resp.json()
            bridge_synced = bool(data.get("accepted", False))
            bridge_message = str(data.get("message", ""))
        except Exception as exc:
            bridge_message = f"OT bridge error: {exc}"

        item = dict(row)
        item["created_at"] = item["created_at"].isoformat(timespec="milliseconds")
        item["bridge_synced"] = bridge_synced
        item["bridge_message"] = bridge_message
        return item

    @app.get("/api/work-orders")
    async def list_work_orders(
        status: Optional[str] = None,
        limit: int = Query(default=20, ge=1, le=200),
        offset: int = Query(default=0, ge=0),
    ) -> Dict[str, Any]:
        try:
            async with database.read_only_session() as sess:
                where = "WHERE status = :status" if status else ""
                params: Dict[str, Any] = {"limit": limit, "offset": offset}
                if status:
                    params["status"] = status
                rows = (
                    await sess.execute(
                        text(
                            f"""
                            SELECT id, run_id, target_part_type, tray_capacity, exp_tag, jig_ver, status, created_at
                            FROM work_orders
                            {where}
                            ORDER BY id DESC
                            LIMIT :limit OFFSET :offset
                            """
                        ),
                        params,
                    )
                ).mappings().all()
                items = [
                    {**dict(r), "created_at": r["created_at"].isoformat(timespec="milliseconds")}
                    for r in rows
                ]
                return {"items": items}
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    @app.get("/api/work-orders/active")
    async def get_active_work_order() -> Dict[str, Any]:
        try:
            async with database.read_only_session() as sess:
                row = (
                    await sess.execute(
                        text(
                            """
                            SELECT id, run_id, target_part_type, tray_capacity, exp_tag, jig_ver, status, created_at
                            FROM work_orders
                            WHERE status = 'ACTIVE'
                            ORDER BY id DESC
                            LIMIT 1
                            """
                        )
                    )
                ).mappings().first()
                if row is None:
                    raise HTTPException(status_code=404, detail="No active work order")
                return {**dict(row), "created_at": row["created_at"].isoformat(timespec="milliseconds")}
        except HTTPException:
            raise
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    @app.get("/api/work-orders/{run_id}")
    async def get_work_order(run_id: str) -> Dict[str, Any]:
        try:
            async with database.read_only_session() as sess:
                row = (
                    await sess.execute(
                        text(
                            """
                            SELECT id, run_id, target_part_type, tray_capacity, exp_tag, jig_ver, status, created_at
                            FROM work_orders
                            WHERE run_id = :run_id
                            """
                        ),
                        {"run_id": run_id},
                    )
                ).mappings().first()
                if row is None:
                    raise HTTPException(status_code=404, detail="Work order not found")
                return {**dict(row), "created_at": row["created_at"].isoformat(timespec="milliseconds")}
        except HTTPException:
            raise
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    @app.patch("/api/work-orders/{run_id}/status")
    async def patch_work_order_status(run_id: str, body: WorkOrderStatusPatch) -> Dict[str, Any]:
        try:
            async with database.session() as sess:
                cur = (
                    await sess.execute(
                        text("SELECT status FROM work_orders WHERE run_id = :run_id"),
                        {"run_id": run_id},
                    )
                ).scalar_one_or_none()
                if cur is None:
                    raise HTTPException(status_code=404, detail="Work order not found")
                if cur != "ACTIVE":
                    raise HTTPException(status_code=409, detail=f"Cannot transition from status={cur}")
                row = (
                    await sess.execute(
                        text(
                            """
                            UPDATE work_orders SET status = :status
                            WHERE run_id = :run_id
                            RETURNING id, run_id, target_part_type, tray_capacity, exp_tag, jig_ver, status, created_at
                            """
                        ),
                        {"run_id": run_id, "status": body.status},
                    )
                ).mappings().one()
                return {**dict(row), "created_at": row["created_at"].isoformat(timespec="milliseconds")}
        except HTTPException:
            raise
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    @app.post("/api/operator-cmd")
    async def relay_operator_command(body: OperatorCommandRequest) -> Dict[str, Any]:
        snap = hub.current_status().get("snapshot") or {}
        cmd_upper = body.command.upper().strip()
        resolved_fc = body.fail_code or str(snap.get("last_fail_code") or "NONE")
        if resolved_fc == "NONE" and cmd_upper in ("RESET_SLOT", "RESUME_RETURN"):
            resolved_fc = "COM_TIMEOUT"
        try:
            headers = {"X-OT-Token": cfg.ot_bridge_token} if cfg.ot_bridge_token else {}
            resp = await bridge_http.post(
                f"{cfg.rpi_bridge_url.rstrip('/')}/bridge/command",
                json={
                    "command": body.command,
                    "target_fsm": body.target_fsm,
                    "operator_note": body.operator_note,
                },
                headers=headers,
                timeout=3.0,
            )
            if resp.status_code >= 400:
                raise HTTPException(status_code=resp.status_code, detail=resp.text)
            res_json = resp.json()
        except HTTPException:
            raise
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"OT bridge unreachable: {exc}")

        if (
            res_json.get("accepted")
            and cmd_upper in ("CONFIRM_RECOVERY", "RESET_SLOT", "RESUME_RETURN")
            and (
                body.action_category
                or body.root_cause
                or (body.operator_note and body.operator_note not in ("inline recover", "MES UI recover"))
            )
        ):
            try:
                async with database.session() as sess:
                    await sess.execute(
                        text(
                            """
                            INSERT INTO incident_resolutions (
                                run_id, fail_code, action_category, root_cause,
                                operator_note, sop_update_needed, sop_draft, recovery_ms
                            ) VALUES (
                                :run_id, :fail_code, :action_category, :root_cause,
                                :operator_note, :sop_update_needed, :sop_draft, 0
                            )
                            """
                        ),
                        {
                            "run_id": str(snap.get("run_id") or "manual_ops"),
                            "fail_code": resolved_fc if resolved_fc in ("NONE", "VIS_GLARE_FAIL", "JIG_GRASP_FAIL", "CAL_MARKER_MISS", "DOCK_TOL_EXCEED", "COM_TIMEOUT") else "COM_TIMEOUT",
                            "action_category": body.action_category or "OTHER",
                            "root_cause": body.root_cause,
                            "operator_note": body.operator_note,
                            "sop_update_needed": bool(body.sop_update_needed),
                            "sop_draft": body.sop_draft,
                        },
                    )
            except Exception:
                pass
        return res_json

    # ------------------------------------------------------------------
    # API-06 & API-07: Idempotent Store-and-Forward Ingest (with DLQ rejected[])
    # ------------------------------------------------------------------
    @app.post("/api/ingest/runs")
    async def ingest_runs(
        request: Request,
        x_ot_token: Optional[str] = Header(default=None),
    ) -> Dict[str, Any]:
        _verify_ot_token(cfg, x_ot_token)
        try:
            raw_body = await request.json()
            raw_rows = extract_ingest_rows(raw_body)
        except Exception as exc:
            raise HTTPException(status_code=422, detail=str(exc))

        if len(raw_rows) > 200:
            raise HTTPException(status_code=413, detail="Batch size exceeds limit (200)")

        valid_rows: list[RunIngestRow] = []
        rejected: list[Dict[str, Any]] = []
        for idx, item in enumerate(raw_rows):
            try:
                if not isinstance(item, dict):
                    raise ValueError("Row must be a JSON object")
                valid_rows.append(RunIngestRow.model_validate(normalize_hash_key(item, "row_hash")))
            except (ValidationError, ValueError) as exc:
                rejected.append({"index": idx, "reason": str(exc)})

        inserted = 0
        skipped = 0
        if valid_rows:
            try:
                async with database.session() as sess:
                    stmt = text(
                        """
                        INSERT INTO runs (
                            source_line_hash, run_id, exp_tag, jig_ver, mode,
                            record_type, part_type, verdict, total_ms, handover_wait_ms,
                            recovery_ms, place_err_mm, dock_pos_err_mm, dock_yaw_err_deg,
                            fail_code, recorded_at
                        )
                        VALUES (
                            :source_line_hash, :run_id, :exp_tag, :jig_ver, :mode,
                            :record_type, :part_type, :verdict, :total_ms, :handover_wait_ms,
                            :recovery_ms, :place_err_mm, :dock_pos_err_mm, :dock_yaw_err_deg,
                            :fail_code, :recorded_at
                        )
                        ON CONFLICT (source_line_hash) DO NOTHING
                        """
                    )
                    for row in valid_rows:
                        res = await sess.execute(stmt, row.model_dump())
                        if res.rowcount and res.rowcount > 0:
                            inserted += 1
                        else:
                            skipped += 1
            except Exception as exc:
                raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

        if inserted > 0:
            hub.publish_db_updated("runs", inserted)

        return {
            "received": len(raw_rows),
            "inserted": inserted,
            "skipped": skipped,
            "rejected": rejected,
        }

    @app.post("/api/ingest/events")
    async def ingest_events(
        request: Request,
        x_ot_token: Optional[str] = Header(default=None),
    ) -> Dict[str, Any]:
        _verify_ot_token(cfg, x_ot_token)
        try:
            raw_body = await request.json()
            raw_rows = extract_ingest_rows(raw_body)
        except Exception as exc:
            raise HTTPException(status_code=422, detail=str(exc))

        if len(raw_rows) > 500:
            raise HTTPException(status_code=413, detail="Batch size exceeds limit (500)")

        valid_rows: list[EventIngestRow] = []
        rejected: list[Dict[str, Any]] = []
        for idx, item in enumerate(raw_rows):
            try:
                if not isinstance(item, dict):
                    raise ValueError("Event must be a JSON object")
                valid_rows.append(EventIngestRow.model_validate(normalize_hash_key(item, "event_hash")))
            except (ValidationError, ValueError) as exc:
                rejected.append({"index": idx, "reason": str(exc)})

        inserted = 0
        skipped = 0
        if valid_rows:
            try:
                async with database.session() as sess:
                    stmt = text(
                        """
                        INSERT INTO events (
                            source_line_hash, recorded_at, run_id, exp_tag, jig_ver,
                            mode, state, event, step_ms, fail_code, meta
                        )
                        VALUES (
                            :source_line_hash, :recorded_at, :run_id, :exp_tag, :jig_ver,
                            :mode, :state, :event, :step_ms, :fail_code, CAST(:meta_json AS JSONB)
                        )
                        ON CONFLICT (source_line_hash, recorded_at) DO NOTHING
                        """
                    )
                    for row in valid_rows:
                        params = row.model_dump()
                        params["meta_json"] = json.dumps(params.pop("meta"), ensure_ascii=False)
                        res = await sess.execute(stmt, params)
                        if res.rowcount and res.rowcount > 0:
                            inserted += 1
                        else:
                            skipped += 1
            except Exception as exc:
                raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

        if inserted > 0:
            hub.publish_db_updated("events", inserted)

        return {
            "received": len(raw_rows),
            "inserted": inserted,
            "skipped": skipped,
            "rejected": rejected,
        }

    # ------------------------------------------------------------------
    # API-08, API-09, API-09a: Live Telemetry Push + SSE Stream (DB-Independent!)
    # ------------------------------------------------------------------
    @app.post("/api/telemetry/state", status_code=202)
    async def post_telemetry_state(
        snapshot: Dict[str, Any],
        x_ot_token: Optional[str] = Header(default=None),
    ) -> Dict[str, Any]:
        _verify_ot_token(cfg, x_ot_token)
        hub.publish_snapshot(snapshot)
        return {"accepted": True}

    @app.get("/api/status/current")
    async def get_current_status() -> Dict[str, Any]:
        return hub.current_status()

    @app.get("/api/status/stream")
    async def stream_status() -> StreamingResponse:
        return StreamingResponse(
            hub.stream(),
            media_type="text/event-stream",
            headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
        )

    # ------------------------------------------------------------------
    # API-10 ~ API-12: Runs, Events, KPI Compare, Export
    # ------------------------------------------------------------------
    @app.get("/api/runs")
    async def get_runs(
        exp_tag: Optional[str] = None,
        jig_ver: Optional[str] = None,
        record_type: Optional[str] = None,
        fail_code: Optional[str] = None,
        run_id: Optional[str] = None,
        include_dev: bool = False,
        sort_by: str = "recorded_at_desc",
        limit: int = Query(default=50, ge=1, le=500),
        offset: int = Query(default=0, ge=0),
    ) -> Dict[str, Any]:
        try:
            async with database.read_only_session() as sess:
                items = await query_runs(
                    sess,
                    exp_tag=exp_tag,
                    jig_ver=jig_ver,
                    record_type=record_type,
                    fail_code=fail_code,
                    run_id=run_id,
                    include_dev=include_dev,
                    sort_by=sort_by,
                    limit=limit,
                    offset=offset,
                )
                return {"items": items}
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    @app.get("/api/runs/export")
    async def get_runs_export(
        exp_tag: Optional[str] = None,
        jig_ver: Optional[str] = None,
        run_id: Optional[str] = None,
    ) -> Response:
        try:
            async with database.read_only_session() as sess:
                csv_text = await export_runs_csv(sess, exp_tag=exp_tag, jig_ver=jig_ver, run_id=run_id)
                return Response(
                    content=csv_text,
                    media_type="text/csv; charset=utf-8",
                    headers={"Content-Disposition": 'attachment; filename="runs.csv"'},
                )
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    @app.get("/api/events")
    async def get_events(
        run_id: Optional[str] = None,
        fail_code: Optional[str] = None,
        state: Optional[str] = None,
        fail_code_only: bool = False,
        limit: int = Query(default=50, ge=1, le=500),
        offset: int = Query(default=0, ge=0),
    ) -> Dict[str, Any]:
        try:
            async with database.read_only_session() as sess:
                items = await query_events(
                    sess,
                    run_id=run_id,
                    fail_code=fail_code,
                    state=state,
                    fail_code_only=fail_code_only,
                    limit=limit,
                    offset=offset,
                )
                return {"items": items}
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    @app.get("/api/analytics/experiments")
    async def get_experiments() -> Dict[str, Any]:
        try:
            async with database.read_only_session() as sess:
                return {"items": await list_experiments(sess)}
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    @app.get("/api/analytics/compare")
    async def get_analytics_compare(
        baseline_exp_tag: str,
        baseline_jig_ver: Optional[str] = None,
        target_exp_tag: Optional[str] = None,
        target_jig_ver: Optional[str] = None,
        mode: Optional[str] = None,
    ) -> Dict[str, Any]:
        try:
            async with database.read_only_session() as sess:
                return await compare_metrics(
                    sess,
                    baseline_exp_tag=baseline_exp_tag,
                    baseline_jig_ver=baseline_jig_ver,
                    target_exp_tag=target_exp_tag,
                    target_jig_ver=target_jig_ver,
                    mode=mode,
                )
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    @app.post("/api/resolutions", status_code=201)
    async def create_resolution(body: ResolutionCreateRequest) -> Dict[str, Any]:
        try:
            async with database.session() as sess:
                row = (
                    await sess.execute(
                        text(
                            """
                            INSERT INTO incident_resolutions (
                                run_id, fail_code, action_category, root_cause,
                                operator_note, sop_update_needed, sop_draft, recovery_ms
                            ) VALUES (
                                :run_id, :fail_code, :action_category, :root_cause,
                                :operator_note, :sop_update_needed, :sop_draft, :recovery_ms
                            )
                            RETURNING id, run_id, fail_code, action_category, root_cause,
                                      operator_note, sop_update_needed, sop_draft, recovery_ms, created_at
                            """
                        ),
                        body.model_dump(),
                    )
                ).mappings().one()
                item = dict(row)
                item["created_at"] = item["created_at"].isoformat(timespec="milliseconds")
                return item
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    @app.get("/api/resolutions")
    async def list_resolutions(
        fail_code: Optional[str] = None,
        sop_only: bool = False,
        limit: int = Query(default=30, ge=1, le=200),
    ) -> Dict[str, Any]:
        clauses = []
        params: Dict[str, Any] = {"limit": limit}
        if fail_code:
            clauses.append("fail_code = :fail_code")
            params["fail_code"] = fail_code
        if sop_only:
            clauses.append("sop_update_needed = TRUE")
        where_sql = ("WHERE " + " AND ".join(clauses)) if clauses else ""
        try:
            async with database.read_only_session() as sess:
                rows = (
                    await sess.execute(
                        text(
                            f"""
                            SELECT id, run_id, fail_code, action_category, root_cause,
                                   operator_note, sop_update_needed, sop_draft, recovery_ms, created_at
                            FROM incident_resolutions
                            {where_sql}
                            ORDER BY created_at DESC, id DESC
                            LIMIT :limit
                            """
                        ),
                        params,
                    )
                ).mappings().all()
                items = []
                for r in rows:
                    d = dict(r)
                    d["created_at"] = d["created_at"].isoformat(timespec="milliseconds")
                    items.append(d)
                return {"items": items}
        except Exception as exc:
            raise HTTPException(status_code=503, detail=f"Database unavailable: {exc}")

    # ------------------------------------------------------------------
    # API-13 ~ API-15 + Health Brief: Read-Only AI Agent Endpoints
    # ------------------------------------------------------------------
    @app.post("/api/agent/diagnose")
    async def post_agent_diagnose(body: DiagnoseRequest) -> Dict[str, Any]:
        try:
            return await agent.diagnose(
                body.run_id,
                body.fail_code,
                body.window_events,
                live_snapshot=hub.current_status().get("snapshot"),
                ring_snapshots=hub.recent_snapshots(15),
            )
        except RateLimitExceeded as exc:
            raise HTTPException(status_code=429, detail=str(exc))

    @app.post("/api/agent/query")
    async def post_agent_query(body: AgentQueryRequest) -> Dict[str, Any]:
        try:
            return await agent.query(body.question, body.run_id)
        except RateLimitExceeded as exc:
            raise HTTPException(status_code=429, detail=str(exc))

    @app.post("/api/agent/report")
    async def post_agent_report(body: AgentReportRequest) -> Dict[str, Any]:
        try:
            return await agent.report(
                baseline_exp_tag=body.baseline_exp_tag,
                baseline_jig_ver=body.baseline_jig_ver,
                target_exp_tag=body.target_exp_tag,
                target_jig_ver=body.target_jig_ver,
            )
        except RateLimitExceeded as exc:
            raise HTTPException(status_code=429, detail=str(exc))

    @app.post("/api/agent/health-brief")
    async def post_agent_health_brief(body: HealthBriefRequest) -> Dict[str, Any]:
        try:
            return await agent.health_brief(
                exp_tag=body.exp_tag,
                recent_batches=body.recent_batches,
                live_snapshot=hub.current_status().get("snapshot"),
            )
        except RateLimitExceeded as exc:
            raise HTTPException(status_code=429, detail=str(exc))

    # Serve Vue dist/ if built (single-server production MVP)
    dist_dir = Path(cfg.frontend_dist_dir)
    if dist_dir.is_dir():
        assets_dir = dist_dir / "assets"
        if assets_dir.is_dir():
            app.mount("/assets", StaticFiles(directory=str(assets_dir)), name="assets")

        @app.get("/{full_path:path}")
        async def serve_spa(full_path: str):
            target = dist_dir / full_path
            if full_path and target.is_file():
                return FileResponse(target)
            index = dist_dir / "index.html"
            if index.is_file():
                return FileResponse(index)
            raise HTTPException(status_code=404, detail="Frontend not built")

    return app


app = create_app()
