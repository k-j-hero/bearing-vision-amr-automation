"""Parameterized SQL analytics, separated CYCLE/BATCH KPI comparison, and CSV export."""

from __future__ import annotations

import csv
import io
from datetime import datetime
from typing import Any, Dict, List, Optional, Tuple

from sqlalchemy import text
from sqlalchemy.ext.asyncio import AsyncSession

from .config import RUNS_CSV_COLUMNS


def _round_opt(val: Any, digits: int = 3) -> Optional[float]:
    if val is None:
        return None
    return round(float(val), digits)


def _delta_pct(baseline: Optional[float], target: Optional[float]) -> Optional[float]:
    """Safe percentage change returning None on missing inputs or zero baseline (never divides by 0)."""
    if baseline is None or target is None or baseline == 0:
        return None
    return round(((target - baseline) / abs(baseline)) * 100.0, 2)


def _serialize_dt(val: Any) -> Optional[str]:
    if val is None:
        return None
    if isinstance(val, datetime):
        return val.isoformat(timespec="milliseconds")
    return str(val)


def _build_runs_where(
    exp_tag: Optional[str] = None,
    jig_ver: Optional[str] = None,
    record_type: Optional[str] = None,
    fail_code: Optional[str] = None,
    verdict: Optional[str] = None,
    run_id: Optional[str] = None,
    mode: Optional[str] = None,
    include_dev: bool = True,
) -> Tuple[str, Dict[str, Any]]:
    clauses: List[str] = []
    params: Dict[str, Any] = {}
    if not include_dev and exp_tag != "dev_test":
        clauses.append("exp_tag <> 'dev_test'")
    if exp_tag:
        clauses.append("exp_tag = :exp_tag")
        params["exp_tag"] = exp_tag
    if jig_ver:
        clauses.append("jig_ver = :jig_ver")
        params["jig_ver"] = jig_ver
    if record_type:
        clauses.append("record_type = :record_type")
        params["record_type"] = record_type
    if fail_code:
        clauses.append("fail_code = :fail_code")
        params["fail_code"] = fail_code
    if verdict:
        clauses.append("verdict = :verdict")
        params["verdict"] = verdict
    if run_id:
        clauses.append("run_id = :run_id")
        params["run_id"] = run_id
    if mode:
        clauses.append("mode = :mode")
        params["mode"] = mode
    where_sql = ("WHERE " + " AND ".join(clauses)) if clauses else ""
    return where_sql, params


_RUNS_ORDER_MAP = {
    "recorded_at_desc": "recorded_at DESC, id DESC",
    "dock_pos_err_desc": "dock_pos_err_mm DESC NULLS LAST, recorded_at DESC",
    "place_err_desc": "place_err_mm DESC NULLS LAST, recorded_at DESC",
    "total_ms_desc": "total_ms DESC NULLS LAST, recorded_at DESC",
}


async def query_runs(
    sess: AsyncSession,
    *,
    exp_tag: Optional[str] = None,
    jig_ver: Optional[str] = None,
    record_type: Optional[str] = None,
    fail_code: Optional[str] = None,
    run_id: Optional[str] = None,
    include_dev: bool = False,
    sort_by: str = "recorded_at_desc",
    limit: int = 50,
    offset: int = 0,
) -> List[Dict[str, Any]]:
    where_sql, params = _build_runs_where(
        exp_tag=exp_tag,
        jig_ver=jig_ver,
        record_type=record_type,
        fail_code=fail_code,
        run_id=run_id,
        include_dev=include_dev,
    )
    order_sql = _RUNS_ORDER_MAP.get(sort_by, _RUNS_ORDER_MAP["recorded_at_desc"])
    params["limit"] = limit
    params["offset"] = offset
    sql = text(
        f"""
        SELECT run_id, exp_tag, jig_ver, mode, record_type, part_type, verdict,
               total_ms, handover_wait_ms, recovery_ms, place_err_mm,
               dock_pos_err_mm, dock_yaw_err_deg, fail_code, recorded_at
        FROM runs
        {where_sql}
        ORDER BY {order_sql}
        LIMIT :limit OFFSET :offset
        """
    )
    res = await sess.execute(sql, params)
    rows = []
    for r in res.mappings().all():
        item = dict(r)
        item["recorded_at"] = _serialize_dt(item.get("recorded_at"))
        rows.append(item)
    return rows


async def export_runs_csv(
    sess: AsyncSession,
    *,
    exp_tag: Optional[str] = None,
    jig_ver: Optional[str] = None,
    run_id: Optional[str] = None,
) -> str:
    where_sql, params = _build_runs_where(
        exp_tag=exp_tag,
        jig_ver=jig_ver,
        run_id=run_id,
        include_dev=True,
    )
    sql = text(
        f"""
        SELECT run_id, exp_tag, jig_ver, mode, record_type, part_type, verdict,
               total_ms, handover_wait_ms, recovery_ms, place_err_mm,
               dock_pos_err_mm, dock_yaw_err_deg, fail_code, recorded_at
        FROM runs
        {where_sql}
        ORDER BY recorded_at ASC, id ASC
        """
    )
    res = await sess.execute(sql, params)
    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator="\n")
    writer.writerow(RUNS_CSV_COLUMNS)
    for r in res.mappings().all():
        writer.writerow(
            [
                r["run_id"],
                r["exp_tag"],
                r["jig_ver"],
                r["mode"],
                r["record_type"],
                r["part_type"],
                r["verdict"],
                "" if r["total_ms"] is None else r["total_ms"],
                "" if r["handover_wait_ms"] is None else r["handover_wait_ms"],
                "" if r["recovery_ms"] is None else r["recovery_ms"],
                "" if r["place_err_mm"] is None else f"{r['place_err_mm']:.3f}",
                "" if r["dock_pos_err_mm"] is None else f"{r['dock_pos_err_mm']:.3f}",
                "" if r["dock_yaw_err_deg"] is None else f"{r['dock_yaw_err_deg']:.3f}",
                r["fail_code"],
                _serialize_dt(r["recorded_at"]) or "",
            ]
        )
    return buf.getvalue()


async def query_events(
    sess: AsyncSession,
    *,
    run_id: Optional[str] = None,
    fail_code: Optional[str] = None,
    state: Optional[str] = None,
    fail_code_only: bool = False,
    limit: int = 50,
    offset: int = 0,
) -> List[Dict[str, Any]]:
    clauses: List[str] = []
    params: Dict[str, Any] = {"limit": limit, "offset": offset}
    if run_id:
        clauses.append("run_id = :run_id")
        params["run_id"] = run_id
    if fail_code:
        clauses.append("fail_code = :fail_code")
        params["fail_code"] = fail_code
    elif fail_code_only:
        clauses.append("fail_code <> 'NONE'")
    if state:
        clauses.append("state = :state")
        params["state"] = state
    where_sql = ("WHERE " + " AND ".join(clauses)) if clauses else ""
    sql = text(
        f"""
        SELECT recorded_at, run_id, exp_tag, jig_ver, mode, state, event, step_ms, fail_code, meta
        FROM events
        {where_sql}
        ORDER BY recorded_at DESC, id DESC
        LIMIT :limit OFFSET :offset
        """
    )
    res = await sess.execute(sql, params)
    out = []
    for r in res.mappings().all():
        item = dict(r)
        item["recorded_at"] = _serialize_dt(item.get("recorded_at"))
        out.append(item)
    return out


async def list_experiments(sess: AsyncSession) -> List[Dict[str, Any]]:
    sql = text(
        """
        SELECT exp_tag,
               jig_ver,
               mode,
               COUNT(*) FILTER (WHERE record_type = 'CYCLE') AS cycle_n,
               COUNT(*) FILTER (WHERE record_type = 'BATCH') AS batch_n,
               ARRAY_AGG(DISTINCT run_id ORDER BY run_id) AS run_ids,
               MAX(recorded_at) AS last_recorded_at
        FROM runs
        GROUP BY exp_tag, jig_ver, mode
        ORDER BY MAX(recorded_at) DESC
        """
    )
    res = await sess.execute(sql)
    out = []
    for r in res.mappings().all():
        item = dict(r)
        item["last_recorded_at"] = _serialize_dt(item.get("last_recorded_at"))
        out.append(item)
    return out


async def _cohort_kpis(
    sess: AsyncSession,
    *,
    exp_tag: str,
    jig_ver: Optional[str] = None,
    mode: Optional[str] = None,
) -> Dict[str, Any]:
    where_sql, params = _build_runs_where(exp_tag=exp_tag, jig_ver=jig_ver, mode=mode, include_dev=True)
    agg_sql = text(
        f"""
        SELECT
            COUNT(*) FILTER (WHERE record_type = 'CYCLE') AS cycle_n,
            COUNT(*) FILTER (WHERE record_type = 'BATCH') AS batch_n,
            COUNT(*) FILTER (WHERE record_type = 'CYCLE' AND verdict = 'OK') AS ok_n,
            COUNT(*) FILTER (WHERE record_type = 'CYCLE' AND verdict = 'NG') AS ng_n,

            AVG(total_ms) FILTER (WHERE record_type = 'CYCLE') AS cycle_total_avg,
            STDDEV_SAMP(total_ms) FILTER (WHERE record_type = 'CYCLE') AS cycle_total_std,
            PERCENTILE_CONT(0.95) WITHIN GROUP (ORDER BY total_ms)
                FILTER (WHERE record_type = 'CYCLE') AS cycle_total_p95,

            AVG(total_ms) FILTER (WHERE record_type = 'BATCH') AS batch_total_avg,
            STDDEV_SAMP(total_ms) FILTER (WHERE record_type = 'BATCH') AS batch_total_std,

            AVG(handover_wait_ms) FILTER (WHERE record_type = 'CYCLE') AS wait_all_avg,
            AVG(handover_wait_ms) FILTER (WHERE record_type = 'CYCLE' AND handover_wait_ms > 0) AS wait_nonzero_avg,
            COUNT(*) FILTER (WHERE record_type = 'CYCLE' AND handover_wait_ms > 0) AS wait_events_n,

            AVG(recovery_ms) FILTER (WHERE recovery_ms > 0) AS recovery_avg,
            STDDEV_SAMP(recovery_ms) FILTER (WHERE recovery_ms > 0) AS recovery_std,
            COUNT(*) FILTER (WHERE recovery_ms > 0) AS recovery_n,

            AVG(place_err_mm) FILTER (WHERE record_type = 'CYCLE' AND place_err_mm IS NOT NULL) AS place_avg,
            STDDEV_SAMP(place_err_mm) FILTER (WHERE record_type = 'CYCLE' AND place_err_mm IS NOT NULL) AS place_std,
            PERCENTILE_CONT(0.95) WITHIN GROUP (ORDER BY place_err_mm)
                FILTER (WHERE record_type = 'CYCLE' AND place_err_mm IS NOT NULL) AS place_p95,

            AVG(dock_pos_err_mm) FILTER (WHERE record_type = 'BATCH' AND dock_pos_err_mm IS NOT NULL) AS dock_pos_avg,
            STDDEV_SAMP(dock_pos_err_mm) FILTER (WHERE record_type = 'BATCH' AND dock_pos_err_mm IS NOT NULL) AS dock_pos_std,
            PERCENTILE_CONT(0.95) WITHIN GROUP (ORDER BY dock_pos_err_mm)
                FILTER (WHERE record_type = 'BATCH' AND dock_pos_err_mm IS NOT NULL) AS dock_pos_p95,

            AVG(dock_yaw_err_deg) FILTER (WHERE record_type = 'BATCH' AND dock_yaw_err_deg IS NOT NULL) AS dock_yaw_avg,
            STDDEV_SAMP(dock_yaw_err_deg) FILTER (WHERE record_type = 'BATCH' AND dock_yaw_err_deg IS NOT NULL) AS dock_yaw_std,
            PERCENTILE_CONT(0.95) WITHIN GROUP (ORDER BY dock_yaw_err_deg)
                FILTER (WHERE record_type = 'BATCH' AND dock_yaw_err_deg IS NOT NULL) AS dock_yaw_p95
        FROM runs
        {where_sql}
        """
    )
    row = (await sess.execute(agg_sql, params)).mappings().one()

    fail_sql = text(
        f"""
        SELECT fail_code, COUNT(*) AS cnt
        FROM runs
        {where_sql}
        GROUP BY fail_code
        ORDER BY cnt DESC
        """
    )
    fail_dist = {r["fail_code"]: int(r["cnt"]) for r in (await sess.execute(fail_sql, params)).mappings().all()}

    return {
        "exp_tag": exp_tag,
        "jig_ver": jig_ver,
        "counts": {
            "cycle_n": int(row["cycle_n"] or 0),
            "batch_n": int(row["batch_n"] or 0),
            "ok_n": int(row["ok_n"] or 0),
            "ng_n": int(row["ng_n"] or 0),
        },
        "cycle_total_ms": {
            "avg": _round_opt(row["cycle_total_avg"], 2),
            "std": _round_opt(row["cycle_total_std"], 2),
            "p95": _round_opt(row["cycle_total_p95"], 2),
        },
        "batch_total_ms": {
            "avg": _round_opt(row["batch_total_avg"], 2),
            "std": _round_opt(row["batch_total_std"], 2),
        },
        "handover_wait_ms": {
            "avg_all_cycles": _round_opt(row["wait_all_avg"], 2),
            "avg_when_waited": _round_opt(row["wait_nonzero_avg"], 2),
            "wait_events_n": int(row["wait_events_n"] or 0),
        },
        "recovery_ms": {
            "avg": _round_opt(row["recovery_avg"], 2),
            "std": _round_opt(row["recovery_std"], 2),
            "recovery_n": int(row["recovery_n"] or 0),
        },
        "place_err_mm": {
            "avg": _round_opt(row["place_avg"], 3),
            "std": _round_opt(row["place_std"], 3),
            "p95": _round_opt(row["place_p95"], 3),
        },
        "dock_pos_err_mm": {
            "avg": _round_opt(row["dock_pos_avg"], 3),
            "std": _round_opt(row["dock_pos_std"], 3),
            "p95": _round_opt(row["dock_pos_p95"], 3),
        },
        "dock_yaw_err_deg": {
            "avg": _round_opt(row["dock_yaw_avg"], 3),
            "std": _round_opt(row["dock_yaw_std"], 3),
            "p95": _round_opt(row["dock_yaw_p95"], 3),
        },
        "fail_code_dist": fail_dist,
    }


async def compare_metrics(
    sess: AsyncSession,
    *,
    baseline_exp_tag: str,
    baseline_jig_ver: Optional[str] = None,
    target_exp_tag: Optional[str] = None,
    target_jig_ver: Optional[str] = None,
    mode: Optional[str] = None,
) -> Dict[str, Any]:
    base = await _cohort_kpis(sess, exp_tag=baseline_exp_tag, jig_ver=baseline_jig_ver, mode=mode)
    target = (
        await _cohort_kpis(sess, exp_tag=target_exp_tag, jig_ver=target_jig_ver, mode=mode)
        if target_exp_tag
        else None
    )

    deltas: Dict[str, Optional[float]] = {}
    if target is not None:
        deltas = {
            "cycle_total_ms_avg_pct": _delta_pct(base["cycle_total_ms"]["avg"], target["cycle_total_ms"]["avg"]),
            "batch_total_ms_avg_pct": _delta_pct(base["batch_total_ms"]["avg"], target["batch_total_ms"]["avg"]),
            "handover_wait_ms_avg_pct": _delta_pct(
                base["handover_wait_ms"]["avg_all_cycles"], target["handover_wait_ms"]["avg_all_cycles"]
            ),
            "recovery_ms_avg_pct": _delta_pct(base["recovery_ms"]["avg"], target["recovery_ms"]["avg"]),
            "place_err_mm_avg_pct": _delta_pct(base["place_err_mm"]["avg"], target["place_err_mm"]["avg"]),
            "dock_pos_err_mm_avg_pct": _delta_pct(base["dock_pos_err_mm"]["avg"], target["dock_pos_err_mm"]["avg"]),
            "dock_yaw_err_deg_avg_pct": _delta_pct(base["dock_yaw_err_deg"]["avg"], target["dock_yaw_err_deg"]["avg"]),
        }

    return {"baseline": base, "target": target, "delta_pct": deltas}


async def runs_summary(
    sess: AsyncSession,
    *,
    run_id: Optional[str] = None,
    exp_tag: Optional[str] = None,
    jig_ver: Optional[str] = None,
    record_type: Optional[str] = None,
    fail_code: Optional[str] = None,
    verdict: Optional[str] = None,
    sort_by: str = "recorded_at_desc",
    limit: int = 10,
) -> Dict[str, Any]:
    order_sql = _RUNS_ORDER_MAP.get(sort_by, _RUNS_ORDER_MAP["recorded_at_desc"])
    where_sql, params = _build_runs_where(
        exp_tag=exp_tag,
        jig_ver=jig_ver,
        record_type=record_type,
        fail_code=fail_code,
        verdict=verdict,
        run_id=run_id,
        include_dev=True,
    )
    params["limit"] = max(1, min(20, int(limit)))

    top_sql = text(
        f"""
        SELECT run_id, exp_tag, jig_ver, mode, record_type, part_type, verdict,
               total_ms, handover_wait_ms, recovery_ms, place_err_mm,
               dock_pos_err_mm, dock_yaw_err_deg, fail_code, recorded_at
        FROM runs
        {where_sql}
        ORDER BY {order_sql}
        LIMIT :limit
        """
    )
    top_rows = []
    for r in (await sess.execute(top_sql, params)).mappings().all():
        item = dict(r)
        item["recorded_at"] = _serialize_dt(item.get("recorded_at"))
        top_rows.append(item)

    agg_sql = text(
        f"""
        SELECT COUNT(*) AS total_rows,
               COUNT(*) FILTER (WHERE verdict = 'OK') AS ok_rows,
               COUNT(*) FILTER (WHERE verdict = 'NG') AS ng_rows
        FROM runs
        {where_sql}
        """
    )
    agg = (await sess.execute(agg_sql, params)).mappings().one()
    exps = await list_experiments(sess)
    return {
        "experiments": exps[:15],
        "summary": {
            "total_rows": int(agg["total_rows"] or 0),
            "ok_rows": int(agg["ok_rows"] or 0),
            "ng_rows": int(agg["ng_rows"] or 0),
        },
        "top_rows": top_rows,
    }


async def cell_health_brief(
    sess: AsyncSession,
    *,
    exp_tag: Optional[str] = None,
    recent_batches: int = 12,
    dock_pos_tol_mm: float = 10.0,
    dock_yaw_tol_deg: float = 3.0,
) -> Dict[str, Any]:
    """Read-Only SQL line health, 2-slot bottleneck, docking drift, and recurring-fault summary."""
    where_sql, params = _build_runs_where(exp_tag=exp_tag, include_dev=True)
    cycle_sql = text(
        f"""
        SELECT
            COUNT(*) FILTER (WHERE record_type = 'CYCLE') AS cycle_n,
            COUNT(*) FILTER (WHERE record_type = 'CYCLE' AND verdict = 'OK') AS ok_n,
            COUNT(*) FILTER (WHERE record_type = 'CYCLE' AND verdict = 'NG') AS ng_n,
            COUNT(*) FILTER (WHERE record_type = 'CYCLE' AND handover_wait_ms > 0) AS wait_events_n,
            COALESCE(SUM(handover_wait_ms) FILTER (WHERE record_type = 'CYCLE'), 0) AS wait_total_ms,
            AVG(handover_wait_ms) FILTER (WHERE record_type = 'CYCLE' AND handover_wait_ms > 0) AS wait_nonzero_avg,
            AVG(place_err_mm) FILTER (WHERE record_type = 'CYCLE' AND place_err_mm IS NOT NULL) AS place_avg,
            PERCENTILE_CONT(0.95) WITHIN GROUP (ORDER BY place_err_mm)
                FILTER (WHERE record_type = 'CYCLE' AND place_err_mm IS NOT NULL) AS place_p95,
            COUNT(*) FILTER (WHERE record_type = 'BATCH') AS batch_n,
            COALESCE(SUM(recovery_ms) FILTER (WHERE recovery_ms > 0), 0) AS recovery_total_ms,
            COUNT(*) FILTER (WHERE recovery_ms > 0) AS recovery_n
        FROM runs
        {where_sql}
        """
    )
    row = (await sess.execute(cycle_sql, params)).mappings().one()

    # Recent batch dock errors (oldest->newest slice for drift trend detection)
    b_where, b_params = _build_runs_where(exp_tag=exp_tag, record_type="BATCH", include_dev=True)
    b_params["lim"] = max(2, min(30, int(recent_batches)))
    batch_sql = text(
        f"""
        SELECT run_id, dock_pos_err_mm, dock_yaw_err_deg, total_ms, fail_code, recorded_at
        FROM runs
        {b_where}
        ORDER BY recorded_at DESC, id DESC
        LIMIT :lim
        """
    )
    recent_batch_rows = [dict(r) for r in (await sess.execute(batch_sql, b_params)).mappings().all()]
    pos_vals = [float(r["dock_pos_err_mm"]) for r in reversed(recent_batch_rows) if r.get("dock_pos_err_mm") is not None]
    yaw_vals = [float(r["dock_yaw_err_deg"]) for r in reversed(recent_batch_rows) if r.get("dock_yaw_err_deg") is not None]

    dock_trend_delta_mm: Optional[float] = None
    if len(pos_vals) >= 4:
        mid = len(pos_vals) // 2
        early_avg = sum(pos_vals[:mid]) / mid
        late_avg = sum(pos_vals[mid:]) / (len(pos_vals) - mid)
        dock_trend_delta_mm = round(late_avg - early_avg, 3)

    dock_pos_max = round(max(pos_vals), 3) if pos_vals else None
    dock_pos_avg = round(sum(pos_vals) / len(pos_vals), 3) if pos_vals else None
    dock_yaw_max = round(max(yaw_vals), 3) if yaw_vals else None

    # Recurring faults in runs & events
    fault_sql = text(
        f"""
        SELECT fail_code, COUNT(*) AS cnt
        FROM runs
        {where_sql}
        GROUP BY fail_code
        ORDER BY cnt DESC
        """
    )
    fault_counts = {
        r["fail_code"]: int(r["cnt"])
        for r in (await sess.execute(fault_sql, params)).mappings().all()
        if r["fail_code"] != "NONE"
    }

    cycle_n = int(row["cycle_n"] or 0)
    ok_n = int(row["ok_n"] or 0)
    ng_n = int(row["ng_n"] or 0)
    wait_events_n = int(row["wait_events_n"] or 0)
    wait_ratio_pct = round((wait_events_n / cycle_n) * 100.0, 1) if cycle_n > 0 else 0.0
    yield_pct = round((ok_n / cycle_n) * 100.0, 1) if cycle_n > 0 else None

    warnings: List[str] = []
    severity = "HEALTHY"
    if dock_pos_max is not None and dock_pos_max > dock_pos_tol_mm:
        severity = "CRITICAL"
        warnings.append(f"도킹 위치 오차 최대 {dock_pos_max}mm로 허용치({dock_pos_tol_mm}mm) 초과")
    elif dock_pos_avg is not None and dock_pos_avg >= dock_pos_tol_mm * 0.75:
        severity = "CAUTION"
        warnings.append(f"최근 도킹 평균 오차 {dock_pos_avg}mm로 허용치({dock_pos_tol_mm}mm)의 75% 이상 근접")
    if dock_trend_delta_mm is not None and dock_trend_delta_mm >= 1.5:
        if severity == "HEALTHY":
            severity = "CAUTION"
        warnings.append(f"도킹 오차 상승 추세(+{dock_trend_delta_mm}mm) 감지 — 마커/가이드 점검 권장")
    if dock_yaw_max is not None and dock_yaw_max > dock_yaw_tol_deg:
        severity = "CRITICAL"
        warnings.append(f"도킹 각도 오차 최대 {dock_yaw_max}°로 허용치({dock_yaw_tol_deg}°) 초과")
    if wait_ratio_pct >= 20.0:
        if severity == "HEALTHY":
            severity = "CAUTION"
        warnings.append(f"2-Slot 대기 병목(WAIT_AVAILABLE_SLOT) 비율 {wait_ratio_pct}% — 물류 회수 주기 병목")
    if sum(fault_counts.values()) >= 2:
        if severity == "HEALTHY":
            severity = "CAUTION"
        top_fc, top_cnt = next(iter(fault_counts.items()))
        warnings.append(f"장애 재발 감지: {top_fc} {top_cnt}회 (복구 누적 {int(row['recovery_total_ms'] or 0)}ms)")

    return {
        "exp_tag_filter": exp_tag or "ALL",
        "severity": severity,
        "warnings": warnings,
        "cycle_n": cycle_n,
        "batch_n": int(row["batch_n"] or 0),
        "yield_pct": yield_pct,
        "ng_n": ng_n,
        "handover_wait": {
            "wait_events_n": wait_events_n,
            "wait_ratio_pct": wait_ratio_pct,
            "wait_total_ms": int(row["wait_total_ms"] or 0),
            "wait_avg_nonzero_ms": _round_opt(row["wait_nonzero_avg"], 1),
        },
        "precision": {
            "place_err_avg_mm": _round_opt(row["place_avg"], 3),
            "place_err_p95_mm": _round_opt(row["place_p95"], 3),
            "dock_pos_avg_mm": dock_pos_avg,
            "dock_pos_max_mm": dock_pos_max,
            "dock_pos_tol_mm": dock_pos_tol_mm,
            "dock_trend_delta_mm": dock_trend_delta_mm,
            "dock_yaw_max_deg": dock_yaw_max,
            "dock_yaw_tol_deg": dock_yaw_tol_deg,
        },
        "faults": {
            "by_fail_code": fault_counts,
            "recovery_n": int(row["recovery_n"] or 0),
            "recovery_total_ms": int(row["recovery_total_ms"] or 0),
        },
    }
