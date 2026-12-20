#!/usr/bin/env python3
"""Seed realistic bearing-cell scenarios into PostgreSQL + optional live MES telemetry.

Scenarios align with docs/00~03 & config.yaml tolerances:
  1. demo_baseline (v0_raw): Recurring VIS_GLARE_FAIL (2x), SLOT_A pocket_idx=3 place drift,
     DOCK_TOL_EXCEED (11.4mm > 10.0mm), and 2-Slot handover wait (3,850ms).
  2. demo_imp1 (v1_chamfer): Diffuser + chamfer guide + tuned docking (0 faults, 0ms wait,
     place_err ~0.72mm, dock_pos ~2.45mm, correct 606ZZ separation to NG_ZONE).
  3. demo_bottleneck (v1_chamfer): Gradual docking drift approaching 10mm tolerance (2.6->9.6mm)
     plus repeated WAIT_AVAILABLE_SLOT delays under continuous dropoff dwell.
  4. Living KB (incident_resolutions): Operator root-cause & action notes + SOP revision drafts.

Usage:
  ~/.venvs/bearing-mes/bin/python scripts/seed_agent_scenarios.py --reset
  ~/.venvs/bearing-mes/bin/python scripts/seed_agent_scenarios.py --inject-live glare
  ~/.venvs/bearing-mes/bin/python scripts/seed_agent_scenarios.py --clean-only
"""

from __future__ import annotations

import argparse
import asyncio
import hashlib
import json
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import httpx
from sqlalchemy import text

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from app.config import Settings
from app.db import Database

KST = timezone(timedelta(hours=9))
DEMO_EXP_TAGS = ("demo_baseline", "demo_imp1", "demo_bottleneck")


def _hash(tag: str) -> str:
    return hashlib.sha256(tag.encode("utf-8")).hexdigest()[:32]


def _run_row(
    key: str,
    run_id: str,
    exp_tag: str,
    jig_ver: str,
    record_type: str,
    part_type: str,
    verdict: str,
    total_ms: int,
    recorded_at: datetime,
    *,
    mode: str = "sim",
    handover_wait_ms: Optional[int] = None,
    recovery_ms: int = 0,
    place_err_mm: Optional[float] = None,
    dock_pos_err_mm: Optional[float] = None,
    dock_yaw_err_deg: Optional[float] = None,
    fail_code: str = "NONE",
) -> Dict[str, Any]:
    return {
        "h": _hash(f"run:{key}"),
        "run_id": run_id,
        "exp_tag": exp_tag,
        "jig_ver": jig_ver,
        "mode": mode,
        "record_type": record_type,
        "part_type": part_type,
        "verdict": verdict,
        "total_ms": total_ms,
        "hw": handover_wait_ms,
        "rec": recovery_ms,
        "place": place_err_mm,
        "dpos": dock_pos_err_mm,
        "dyaw": dock_yaw_err_deg,
        "fc": fail_code,
        "ts": recorded_at,
    }


def _event_row(
    key: str,
    run_id: str,
    exp_tag: str,
    jig_ver: str,
    state: str,
    event: str,
    step_ms: int,
    recorded_at: datetime,
    *,
    mode: str = "sim",
    fail_code: str = "NONE",
    meta: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    return {
        "h": _hash(f"ev:{key}"),
        "ts": recorded_at,
        "run_id": run_id,
        "exp_tag": exp_tag,
        "jig_ver": jig_ver,
        "mode": mode,
        "state": state,
        "event": event,
        "step_ms": step_ms,
        "fc": fail_code,
        "meta_json": json.dumps(meta or {}, ensure_ascii=False),
    }


def build_scenario_dataset(anchor_now: Optional[datetime] = None) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]], List[Dict[str, Any]], List[Dict[str, Any]]]:
    """Construct deterministic work_orders, runs, events, and incident_resolutions rows."""
    base_ts = (anchor_now or datetime.now(KST)).replace(microsecond=0) - timedelta(hours=3)
    work_orders = [
        ("20261219_demo_base_01", "608ZZ", 6, "demo_baseline", "v0_raw", "COMPLETED", base_ts),
        ("20261219_demo_imp1_01", "608ZZ", 6, "demo_imp1", "v1_chamfer", "COMPLETED", base_ts + timedelta(minutes=65)),
        ("20261219_demo_bn_01", "608ZZ", 6, "demo_bottleneck", "v1_chamfer", "COMPLETED", base_ts + timedelta(minutes=125)),
    ]

    runs: List[Dict[str, Any]] = []
    events: List[Dict[str, Any]] = []

    # ------------------------------------------------------------------
    # Scenario 1: demo_baseline (v0_raw)
    # 2x 6-pocket batches + 606ZZ mismatch + NG defect + 2x VIS_GLARE_FAIL + 1x DOCK_TOL_EXCEED
    # ------------------------------------------------------------------
    t = base_ts
    rid_b1 = "20261219_demo_base_01"
    rid_b2 = "20261219_demo_base_02"
    base_pockets_a = [
        ("608ZZ", "OK", 3420, 0, 1.55, 0.14, 0, "NONE"),
        ("608ZZ", "OK", 3390, 0, 1.72, 0.16, 1, "NONE"),
        ("606ZZ", "NG", 3610, 0, 1.60, 0.11, -1, "NONE"),  # mismatched small bearing -> NG_ZONE
        ("608ZZ", "OK", 3480, 0, 1.88, 0.18, 2, "NONE"),
        ("608ZZ", "OK", 3890, 0, 2.95, 0.17, 3, "NONE"),  # pocket 3 fixture wear hotspot
    ]
    for idx, (pt, vd, ms, hw, pe, glare, pkt, fc) in enumerate(base_pockets_a):
        ts_i = t + timedelta(seconds=idx * 8)
        slot = "NG_ZONE" if pkt == -1 else "SLOT_A"
        runs.append(_run_row(f"b1_c{idx}", rid_b1, "demo_baseline", "v0_raw", "CYCLE", pt, vd, ms, ts_i, handover_wait_ms=hw, place_err_mm=pe, fail_code=fc))
        events.append(_event_row(f"b1_c{idx}_ins", rid_b1, "demo_baseline", "v0_raw", "INSPECT", "VISION_INSPECT", 145, ts_i - timedelta(seconds=2), meta={"part_type": pt, "verdict": vd, "glare_pixel_ratio": glare}))
        events.append(_event_row(f"b1_c{idx}_cyc", rid_b1, "demo_baseline", "v0_raw", "PLACE", "CYCLE_COMPLETE", ms, ts_i, meta={"target_slot": slot, "pocket_idx": pkt, "place_err_mm": pe}))

    # VIS_GLARE_FAIL #1 + operator recovery (4,200ms) before finishing pocket 4 & 5
    ts_g1 = t + timedelta(seconds=48)
    runs.append(_run_row("b1_glare1", rid_b1, "demo_baseline", "v0_raw", "CYCLE", "608ZZ", "NG", 4120, ts_g1, handover_wait_ms=0, recovery_ms=4200, place_err_mm=None, fail_code="VIS_GLARE_FAIL"))
    events.extend([
        _event_row("b1_g1_conv", rid_b1, "demo_baseline", "v0_raw", "FEED", "CONVEYOR_STEP_DONE", 780, ts_g1 - timedelta(seconds=3), meta={"reg1": 3}),
        _event_row("b1_g1_err", rid_b1, "demo_baseline", "v0_raw", "ERROR", "FAULT_VIS_GLARE_FAIL", 160, ts_g1 - timedelta(seconds=1), fail_code="VIS_GLARE_FAIL", meta={"glare_pixel_ratio": 0.41, "slot": "SLOT_A"}),
        _event_row("b1_g1_rec1", rid_b1, "demo_baseline", "v0_raw", "RECOVERING", "RECOVERY_START", 0, ts_g1 + timedelta(seconds=2), fail_code="VIS_GLARE_FAIL", meta={"resolved_fail_code": "VIS_GLARE_FAIL"}),
        _event_row("b1_g1_rec2", rid_b1, "demo_baseline", "v0_raw", "IDLE", "RECOVERY_DONE", 4200, ts_g1 + timedelta(seconds=4), meta={"resolved_fail_code": "VIS_GLARE_FAIL"}),
    ])

    for pkt, pe, ms in ((4, 1.84, 3450), (5, 1.91, 3520)):
        ts_p = t + timedelta(seconds=56 + pkt * 6)
        ev_name = "TRAY_FULL" if pkt == 5 else "CYCLE_COMPLETE"
        runs.append(_run_row(f"b1_c_tail_{pkt}", rid_b1, "demo_baseline", "v0_raw", "CYCLE", "608ZZ", "OK", ms, ts_p, handover_wait_ms=0, place_err_mm=pe))
        events.append(_event_row(f"b1_c_tail_{pkt}_ev", rid_b1, "demo_baseline", "v0_raw", "PLACE", ev_name, ms, ts_p, meta={"target_slot": "SLOT_A", "pocket_idx": pkt, "place_err_mm": pe}))

    # Batch 1 & Batch 2 with rising dock drift + SLOT_B cycles + handover wait + VIS_GLARE_FAIL #2 + DOCK_TOL_EXCEED
    runs.append(_run_row("b1_batch1", rid_b1, "demo_baseline", "v0_raw", "BATCH", "608ZZ", "OK", 16800, t + timedelta(seconds=110), dock_pos_err_mm=6.80, dock_yaw_err_deg=1.85))
    events.append(_event_row("b1_batch1_dock", rid_b1, "demo_baseline", "v0_raw", "DOCKED", "BATCH_COMPLETE", 16800, t + timedelta(seconds=110), meta={"target_slot": "SLOT_A", "dock_pos_err_mm": 6.80, "dock_yaw_err_deg": 1.85}))

    t2 = base_ts + timedelta(minutes=12)
    for pkt in range(6):
        ts_p = t2 + timedelta(seconds=pkt * 7)
        hw = 1850 if pkt == 4 else (2000 if pkt == 5 else 0)
        pe = 2.88 if pkt == 3 else round(1.65 + pkt * 0.08, 2)
        ev_name = "TRAY_FULL" if pkt == 5 else "CYCLE_COMPLETE"
        if hw > 0:
            events.append(_event_row(f"b2_wait_{pkt}", rid_b2, "demo_baseline", "v0_raw", "WAIT_AVAILABLE_SLOT", "SLOT_WAIT_TIMEOUT", hw, ts_p - timedelta(seconds=1), meta={"slot_a": "ON_AMR", "slot_b": "LOADING"}))
        runs.append(_run_row(f"b2_c{pkt}", rid_b2, "demo_baseline", "v0_raw", "CYCLE", "608ZZ", "OK", 3490 + hw, ts_p, handover_wait_ms=hw, place_err_mm=pe))
        events.append(_event_row(f"b2_c{pkt}_ins", rid_b2, "demo_baseline", "v0_raw", "INSPECT", "VISION_INSPECT", 140, ts_p - timedelta(milliseconds=1500), meta={"part_type": "608ZZ", "verdict": "OK", "glare_pixel_ratio": 0.19}))
        events.append(_event_row(f"b2_c{pkt}_ev", rid_b2, "demo_baseline", "v0_raw", "PLACE", ev_name, 3490, ts_p, meta={"target_slot": "SLOT_B", "pocket_idx": pkt, "place_err_mm": pe}))

    # VIS_GLARE_FAIL #2 (recurrence!) & DOCK_TOL_EXCEED (11.40mm)
    ts_g2 = t2 + timedelta(seconds=48)
    runs.append(_run_row("b2_glare2", rid_b2, "demo_baseline", "v0_raw", "CYCLE", "608ZZ", "NG", 4050, ts_g2, handover_wait_ms=0, recovery_ms=2900, fail_code="VIS_GLARE_FAIL"))
    events.append(_event_row("b2_g2_err", rid_b2, "demo_baseline", "v0_raw", "ERROR", "FAULT_VIS_GLARE_FAIL", 170, ts_g2, fail_code="VIS_GLARE_FAIL", meta={"glare_pixel_ratio": 0.36, "slot": "SLOT_B"}))

    runs.append(_run_row("b2_batch2", rid_b2, "demo_baseline", "v0_raw", "BATCH", "608ZZ", "OK", 17900, t2 + timedelta(seconds=72), dock_pos_err_mm=7.65, dock_yaw_err_deg=2.20))
    runs.append(_run_row("b2_batch3", rid_b2, "demo_baseline", "v0_raw", "BATCH", "608ZZ", "OK", 18400, t2 + timedelta(seconds=95), dock_pos_err_mm=8.55, dock_yaw_err_deg=2.55))
    ts_dk_err = t2 + timedelta(seconds=122)
    runs.append(_run_row("b2_batch4_err", rid_b2, "demo_baseline", "v0_raw", "BATCH", "608ZZ", "NG", 22100, ts_dk_err, recovery_ms=4100, dock_pos_err_mm=11.40, dock_yaw_err_deg=3.45, fail_code="DOCK_TOL_EXCEED"))
    events.extend([
        _event_row("b2_dk_err", rid_b2, "demo_baseline", "v0_raw", "ERROR", "FAULT_DOCK_TOL_EXCEED", 6200, ts_dk_err - timedelta(seconds=3), fail_code="DOCK_TOL_EXCEED", meta={"target_slot": "SLOT_B", "dock_pos_err_mm": 11.40, "dock_yaw_err_deg": 3.45, "retries": 3}),
        _event_row("b2_dk_rec", rid_b2, "demo_baseline", "v0_raw", "IDLE", "RECOVERY_DONE", 4100, ts_dk_err, meta={"resolved_fail_code": "DOCK_TOL_EXCEED"}),
    ])

    # ------------------------------------------------------------------
    # Scenario 2: demo_imp1 (v1_chamfer)
    # 12 OK cycles across SLOT_A / SLOT_B + 1x 606ZZ separation + 2 clean batches
    # ------------------------------------------------------------------
    ti = base_ts + timedelta(minutes=65)
    rid_i1 = "20261219_demo_imp1_01"
    rid_i2 = "20261219_demo_imp1_02"
    for idx in range(13):
        rid = rid_i1 if idx < 7 else rid_i2
        ts_i = ti + timedelta(seconds=idx * 6)
        if idx == 2:
            # Mismatched 606ZZ cleanly routed to NG_ZONE (-1) without impacting tray
            runs.append(_run_row(f"i_c{idx}", rid, "demo_imp1", "v1_chamfer", "CYCLE", "606ZZ", "NG", 2790, ts_i, handover_wait_ms=0, place_err_mm=0.68))
            events.append(_event_row(f"i_c{idx}_ins", rid, "demo_imp1", "v1_chamfer", "INSPECT", "VISION_INSPECT", 110, ts_i - timedelta(seconds=1), meta={"part_type": "606ZZ", "verdict": "NG", "glare_pixel_ratio": 0.06}))
            events.append(_event_row(f"i_c{idx}_ev", rid, "demo_imp1", "v1_chamfer", "PLACE", "CYCLE_COMPLETE", 2790, ts_i, meta={"target_slot": "NG_ZONE", "pocket_idx": -1, "place_err_mm": 0.68}))
            continue
        adj = idx - (1 if idx > 2 else 0)
        slot = "SLOT_A" if adj < 6 else "SLOT_B"
        pkt = adj % 6
        pe = round(0.64 + (pkt % 3) * 0.08, 2)
        ms = 2620 + (pkt * 35)
        ev_name = "TRAY_FULL" if pkt == 5 else "CYCLE_COMPLETE"
        runs.append(_run_row(f"i_c{idx}", rid, "demo_imp1", "v1_chamfer", "CYCLE", "608ZZ", "OK", ms, ts_i, handover_wait_ms=0, place_err_mm=pe))
        events.append(_event_row(f"i_c{idx}_ins", rid, "demo_imp1", "v1_chamfer", "INSPECT", "VISION_INSPECT", 105, ts_i - timedelta(seconds=1), meta={"part_type": "608ZZ", "verdict": "OK", "glare_pixel_ratio": 0.05}))
        events.append(_event_row(f"i_c{idx}_ev", rid, "demo_imp1", "v1_chamfer", "PLACE", ev_name, ms, ts_i, meta={"target_slot": slot, "pocket_idx": pkt, "place_err_mm": pe}))

    runs.append(_run_row("i_batch1", rid_i1, "demo_imp1", "v1_chamfer", "BATCH", "608ZZ", "OK", 12450, ti + timedelta(seconds=90), dock_pos_err_mm=2.35, dock_yaw_err_deg=0.62))
    runs.append(_run_row("i_batch2", rid_i2, "demo_imp1", "v1_chamfer", "BATCH", "608ZZ", "OK", 12180, ti + timedelta(seconds=130), dock_pos_err_mm=2.55, dock_yaw_err_deg=0.68))
    events.append(_event_row("i_b2_ev", rid_i2, "demo_imp1", "v1_chamfer", "DOCKED", "BATCH_COMPLETE", 12180, ti + timedelta(seconds=130), meta={"target_slot": "SLOT_B", "dock_pos_err_mm": 2.55, "dock_yaw_err_deg": 0.68}))

    # ------------------------------------------------------------------
    # Scenario 3: demo_bottleneck (v1_chamfer)
    # Proactive Predictive Maintenance test: Dock drift 2.6 -> 9.6mm + 2-Slot waits
    # ------------------------------------------------------------------
    tb = base_ts + timedelta(minutes=125)
    rid_bn = "20261219_demo_bn_01"
    for i, hw in enumerate((1320, 1480, 1510, 1690, 0, 0)):
        ts_c = tb + timedelta(seconds=i * 7)
        runs.append(_run_row(f"bn_c{i}", rid_bn, "demo_bottleneck", "v1_chamfer", "CYCLE", "608ZZ", "OK", 2750 + hw, ts_c, handover_wait_ms=hw, place_err_mm=0.88))
        events.append(_event_row(f"bn_c{i}_ins", rid_bn, "demo_bottleneck", "v1_chamfer", "INSPECT", "VISION_INSPECT", 112, ts_c - timedelta(seconds=1), meta={"part_type": "608ZZ", "verdict": "OK", "glare_pixel_ratio": 0.08}))
    for i, dpos in enumerate((2.6, 3.4, 4.9, 6.8, 8.1, 9.6)):
        ts_b = tb + timedelta(seconds=60 + i * 25)
        runs.append(_run_row(f"bn_b{i}", rid_bn, "demo_bottleneck", "v1_chamfer", "BATCH", "608ZZ", "OK", 13100 + i * 420, ts_b, dock_pos_err_mm=dpos, dock_yaw_err_deg=round(0.7 + i * 0.35, 2)))

    # ------------------------------------------------------------------
    # Scenario 4: Living KB (incident_resolutions)
    # ------------------------------------------------------------------
    resolutions = [
        (
            "20261219_demo_base_01", "VIS_GLARE_FAIL", "DIFFUSER_ADJUST",
            "유광 608ZZ 외륜 상면 링조명 직반사로 glare_pixel_ratio 0.41 초과",
            "상단 링조명 확산판 15도 기울임 및 D435i 노출 -1 step 조정 후 CONFIRM_RECOVERY 완료",
            True, "유광 608ZZ 투입 전 D435i glare_threshold=0.25 준수 여부 및 확산판 15도 고정 점검", 4200,
        ),
        (
            "20261219_demo_base_02", "DOCK_TOL_EXCEED", "DOCK_ALIGN",
            "도킹존 측면 ArUco 마커 하단 그림자 및 v0_raw 가이드 직각 충돌로 11.4mm 이탈",
            "측면 ArUco 마커 표면 재청소 및 도킹 가이드 챔퍼(v1_chamfer) 볼트 재체결 후 복귀",
            True, "배치 시작 전 마커 표면 오염 점검 및 dock_max_retries=3 · v1_chamfer 체결 확인", 4100,
        ),
        (
            "20261219_demo_hist_01", "JIG_GRASP_FAIL", "JIG_CLEAN",
            "SO-101 핑거팁 유분 및 SLOT_A 3번 포켓 Z 편차(2.95mm) 누적",
            "핑거팁 알코올 세척 후 SLOT_A 3번 포켓 Z 오프셋 +0.8mm 보정",
            False, "", 5100,
        ),
        (
            "20261219_demo_hist_02", "CAL_MARKER_MISS", "MARKER_RECAL",
            "작업대 우측 상단 고정 ArUco 마커를 빈 트레이 덮개가 일시 차폐",
            "마커 주변 적치물 이격 후 상단 D435i 기준 마커 캘리브레이션 재검증 완료",
            False, "", 3800,
        ),
        (
            "20261219_demo_hist_03", "COM_TIMEOUT", "NET_RESET",
            "컨베이어 RP5 Modbus :5020 LAN 케이블 헐거움으로 E-Stop · SLOT_B ON_AMR 정지",
            "LAN 커넥터 재결합 → CLEAR_ESTOP → START → SLOT_B RESUME_RETURN으로 이중 적재 없이 회수",
            True, "COM_TIMEOUT 복구 시 interrupted_slots(ON_AMR) 확인 후 RESET_SLOT 대신 RESUME_RETURN 우선 수행", 8400,
        ),
    ]
    return work_orders, runs, events, resolutions


async def seed_postgres(reset: bool = False, clean_only: bool = False) -> Dict[str, int]:
    settings = Settings()
    db = Database(settings.database_url)
    await db.init_schema()
    counts = {"deleted": 0, "work_orders": 0, "runs": 0, "events": 0, "incident_resolutions": 0}

    try:
        async with db.session() as sess:
            if reset or clean_only:
                d1 = await sess.execute(text("DELETE FROM events WHERE exp_tag = ANY(:tags) OR run_id LIKE '20261219_demo_%'"), {"tags": list(DEMO_EXP_TAGS)})
                d2 = await sess.execute(text("DELETE FROM runs WHERE exp_tag = ANY(:tags) OR run_id LIKE '20261219_demo_%'"), {"tags": list(DEMO_EXP_TAGS)})
                d3 = await sess.execute(text("DELETE FROM work_orders WHERE exp_tag = ANY(:tags) OR run_id LIKE '20261219_demo_%'"), {"tags": list(DEMO_EXP_TAGS)})
                d4 = await sess.execute(text("DELETE FROM incident_resolutions WHERE run_id LIKE '20261219_demo_%'"))
                counts["deleted"] = sum(int(x.rowcount or 0) for x in (d1, d2, d3, d4))

            if clean_only:
                return counts

            work_orders, runs, events, resolutions = build_scenario_dataset()

            wo_stmt = text(
                """
                INSERT INTO work_orders (run_id, target_part_type, tray_capacity, exp_tag, jig_ver, status, created_at)
                VALUES (:run_id, :pt, :cap, :exp, :jig, :status, :ts)
                ON CONFLICT (run_id) DO NOTHING
                """
            )
            for rid, pt, cap, exp, jig, st, ts in work_orders:
                r = await sess.execute(wo_stmt, {"run_id": rid, "pt": pt, "cap": cap, "exp": exp, "jig": jig, "status": st, "ts": ts})
                counts["work_orders"] += int(r.rowcount or 0)

            run_stmt = text(
                """
                INSERT INTO runs (
                    source_line_hash, run_id, exp_tag, jig_ver, mode, record_type,
                    part_type, verdict, total_ms, handover_wait_ms, recovery_ms,
                    place_err_mm, dock_pos_err_mm, dock_yaw_err_deg, fail_code, recorded_at
                ) VALUES (
                    :h, :run_id, :exp_tag, :jig_ver, :mode, :record_type,
                    :part_type, :verdict, :total_ms, :hw, :rec,
                    :place, :dpos, :dyaw, :fc, :ts
                ) ON CONFLICT (source_line_hash) DO NOTHING
                """
            )
            for row in runs:
                r = await sess.execute(run_stmt, row)
                counts["runs"] += int(r.rowcount or 0)

            ev_stmt = text(
                """
                INSERT INTO events (
                    source_line_hash, recorded_at, run_id, exp_tag, jig_ver,
                    mode, state, event, step_ms, fail_code, meta
                ) VALUES (
                    :h, :ts, :run_id, :exp_tag, :jig_ver,
                    :mode, :state, :event, :step_ms, :fc, CAST(:meta_json AS JSONB)
                ) ON CONFLICT (source_line_hash, recorded_at) DO NOTHING
                """
            )
            for row in events:
                r = await sess.execute(ev_stmt, row)
                counts["events"] += int(r.rowcount or 0)

            existing_res = (
                await sess.execute(text("SELECT COUNT(*) FROM incident_resolutions WHERE run_id LIKE '20261219_demo_%'"))
            ).scalar_one()
            if existing_res == 0:
                res_stmt = text(
                    """
                    INSERT INTO incident_resolutions (
                        run_id, fail_code, action_category, root_cause,
                        operator_note, sop_update_needed, sop_draft, recovery_ms
                    ) VALUES (
                        :rid, :fc, :cat, :cause, :note, :sop_req, :sop_draft, :rec_ms
                    )
                    """
                )
                for rid, fc, cat, cause, note, sop_req, sop_draft, rec_ms in resolutions:
                    r = await sess.execute(
                        res_stmt,
                        {"rid": rid, "fc": fc, "cat": cat, "cause": cause, "note": note, "sop_req": sop_req, "sop_draft": sop_draft, "rec_ms": rec_ms},
                    )
                    counts["incident_resolutions"] += int(r.rowcount or 0)
    finally:
        await db.dispose()
    return counts


async def inject_live_telemetry(scenario: str, mes_url: str) -> None:
    """Push realistic T-30s telemetry sequence into a running MES /api/telemetry/state."""
    settings = Settings()
    headers = {"X-OT-Token": settings.ot_bridge_token} if settings.ot_bridge_token else {}
    now_iso = lambda dt_s: (datetime.now(KST) + timedelta(seconds=dt_s)).isoformat(timespec="milliseconds")

    frames_map: Dict[str, List[Dict[str, Any]]] = {
        "glare": [
            {"run_id": "20261219_demo_base_01", "exp_tag": "demo_baseline", "jig_ver": "v0_raw", "running": True, "paused": False, "estop_latched": False, "cell_state": "FEED", "amr_state": "IDLE", "corridor_locked_by": None, "last_fail_code": "NONE", "fail_event_seq": 100, "timestamp": now_iso(-6)},
            {"run_id": "20261219_demo_base_01", "exp_tag": "demo_baseline", "jig_ver": "v0_raw", "running": True, "paused": False, "estop_latched": False, "cell_state": "INSPECT", "amr_state": "IDLE", "corridor_locked_by": None, "last_fail_code": "NONE", "fail_event_seq": 100, "timestamp": now_iso(-3)},
            {
                "run_id": "20261219_demo_base_01", "exp_tag": "demo_baseline", "jig_ver": "v0_raw",
                "running": False, "paused": True, "estop_latched": False,
                "cell_state": "ERROR", "amr_state": "IDLE", "corridor_locked_by": None,
                "last_fail_code": "VIS_GLARE_FAIL", "fail_event_seq": 101,
                "slots": {"SLOT_A": {"fsm": "LOADING", "count": 4, "capacity": 6}, "SLOT_B": {"fsm": "READY_EMPTY", "count": 0, "capacity": 6}},
                "counters": {"ok_total": 4, "ng_total": 2, "batches_done": 0},
                "interrupted_slots": [],
                "timestamp": now_iso(0),
            },
        ],
        "interlock": [
            {"run_id": "20261219_demo_base_02", "exp_tag": "demo_baseline", "jig_ver": "v0_raw", "running": True, "paused": False, "estop_latched": False, "cell_state": "PLACE", "amr_state": "MOVING_NEXT", "corridor_locked_by": "SO101", "last_fail_code": "NONE", "fail_event_seq": 200, "timestamp": now_iso(-5)},
            {
                "run_id": "20261219_demo_base_02", "exp_tag": "demo_baseline", "jig_ver": "v0_raw",
                "running": False, "paused": True, "estop_latched": False,
                "cell_state": "ERROR", "amr_state": "MOVING_NEXT", "corridor_locked_by": None,
                "last_fail_code": "COM_TIMEOUT", "fail_event_seq": 201,
                "slots": {"SLOT_A": {"fsm": "LOADING", "count": 2, "capacity": 6}, "SLOT_B": {"fsm": "ON_AMR", "count": 6, "capacity": 6}},
                "counters": {"ok_total": 8, "ng_total": 1, "batches_done": 1},
                "interrupted_slots": [{"slot": "SLOT_B", "fsm": "ON_AMR"}],
                "timestamp": now_iso(0),
            },
        ],
        "dock": [
            {"run_id": "20261219_demo_base_02", "exp_tag": "demo_baseline", "jig_ver": "v0_raw", "running": True, "paused": False, "estop_latched": False, "cell_state": "LOADING", "amr_state": "DOCKING", "corridor_locked_by": "DOBOT", "last_fail_code": "NONE", "fail_event_seq": 300, "timestamp": now_iso(-4)},
            {
                "run_id": "20261219_demo_base_02", "exp_tag": "demo_baseline", "jig_ver": "v0_raw",
                "running": False, "paused": True, "estop_latched": False,
                "cell_state": "ERROR", "amr_state": "RETURN_DOCK_ERROR", "corridor_locked_by": None,
                "last_fail_code": "DOCK_TOL_EXCEED", "fail_event_seq": 301,
                "amr_dock": {"dock_pos_err_mm": 11.40, "dock_yaw_err_deg": 3.45},
                "slots": {"SLOT_A": {"fsm": "FULL_WAIT", "count": 6, "capacity": 6}, "SLOT_B": {"fsm": "ON_AMR", "count": 6, "capacity": 6}},
                "interrupted_slots": [{"slot": "SLOT_B", "fsm": "ON_AMR"}],
                "timestamp": now_iso(0),
            },
        ],
        "healthy": [
            {
                "run_id": "20261219_demo_imp1_02", "exp_tag": "demo_imp1", "jig_ver": "v1_chamfer",
                "running": True, "paused": False, "estop_latched": False,
                "cell_state": "PLACE", "amr_state": "IDLE", "corridor_locked_by": "SO101",
                "last_fail_code": "NONE", "fail_event_seq": 400,
                "amr_dock": {"dock_pos_err_mm": 2.45, "dock_yaw_err_deg": 0.65},
                "slots": {"SLOT_A": {"fsm": "READY_EMPTY", "count": 0, "capacity": 6}, "SLOT_B": {"fsm": "LOADING", "count": 4, "capacity": 6}},
                "counters": {"ok_total": 12, "ng_total": 1, "batches_done": 2},
                "interrupted_slots": [],
                "timestamp": now_iso(0),
            },
        ],
    }

    frames = frames_map[scenario]
    async with httpx.AsyncClient(timeout=5.0) as client:
        for i, frame in enumerate(frames):
            resp = await client.post(f"{mes_url.rstrip('/')}/api/telemetry/state", json=frame, headers=headers)
            resp.raise_for_status()
            if i + 1 < len(frames):
                await asyncio.sleep(0.2)
    print(f"Injected {len(frames)} live telemetry frame(s) for scenario='{scenario}' -> {mes_url}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Seed realistic MES Agent scenarios into PostgreSQL & telemetry.")
    parser.add_argument("--reset", action="store_true", help="Delete previous demo_* scenario rows before seeding")
    parser.add_argument("--clean-only", action="store_true", help="Remove demo_* scenario rows and exit")
    parser.add_argument("--inject-live", choices=("glare", "dock", "interlock", "healthy"), help="Also push live telemetry frames to running MES")
    parser.add_argument("--mes-url", default="http://127.0.0.1:8000", help="Running MES backend base URL for --inject-live")
    args = parser.parse_args()

    res = asyncio.run(seed_postgres(reset=args.reset, clean_only=args.clean_only))
    print(json.dumps({"pg_seed_result": res}, ensure_ascii=False))
    if args.inject_live:
        asyncio.run(inject_live_telemetry(args.inject_live, args.mes_url))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
