#!/usr/bin/env python3
"""Benchmark SSAFY GMS candidate models for docs/07 Track A (3x6) and Track B (3x4).

Never logs or prints API keys. Run with ~/.venvs/bearing-mes/bin/python.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import sys
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Dict, List

from sqlalchemy import text

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from app.agent import MonitoringAgent
from app.config import Settings
from app.db import Database

KST = timezone(timedelta(hours=9))
TRACK_A_MODELS = ("gpt-4.1-nano", "gpt-4o-mini", "gemini-2.5-flash-lite")
TRACK_B_MODELS = ("gpt-4o-mini", "gpt-4.1-mini", "gemini-2.5-flash")

TRACK_A_CASES = [
    ("bench_a_glare", "VIS_GLARE_FAIL", ["조명", "난반사", "디퓨저", "glare", "D435i"]),
    ("bench_a_grasp", "JIG_GRASP_FAIL", ["그리퍼", "파지", "포켓", "SO-101", "Dobot", "안착"]),
    ("bench_a_cal", "CAL_MARKER_MISS", ["마커", "가림", "시야", "카메라", "ArUco"]),
    ("bench_a_dock", "DOCK_TOL_EXCEED", ["도킹", "오차", "가이드", "TB3", "Waffle"]),
    ("bench_a_com", "COM_TIMEOUT", ["통신", "타임아웃", "비상정지", "E-Stop", "Modbus", "ROS"]),
    ("bench_a_multi", "DOCK_TOL_EXCEED", ["도킹", "마커", "재시도", "허용", "TB3"]),
]

TRACK_B_CASES = [
    ("query", "bench_base_01과 bench_imp1_01의 도킹 위치 오차와 사이클 시간 변화를 수치로 비교해줘.", ["8.400", "3.100", "63.1"]),
    ("query", "도킹 오차가 가장 큰 run_id와 그 수치를 정확히 알려줘.", ["bench_base_01", "8.4"]),
    ("report", ("bench_base", "v0_raw", "bench_imp1", "v1_chamfer"), ["3200", "2700", "8.4", "3.1"]),
    ("report", ("bench_base", None, None, None), ["3200", "16000", "8.4"]),
]


async def _seed_benchmark_data(db: Database) -> None:
    now = datetime(2026, 12, 17, 15, 0, 0, tzinfo=KST)
    async with db.session() as sess:
        await sess.execute(text("DELETE FROM events WHERE exp_tag IN ('bench_base', 'bench_imp1')"))
        await sess.execute(text("DELETE FROM runs WHERE exp_tag IN ('bench_base', 'bench_imp1')"))

        run_rows = [
            ("b_r1", "bench_base_01", "bench_base", "v0_raw", "real", "CYCLE", "608ZZ", "OK", 3200, 0, 0, 1.5, None, None, "NONE", now),
            ("b_r2", "bench_base_01", "bench_base", "v0_raw", "real", "BATCH", "608ZZ", "OK", 16000, None, 0, None, 8.4, 2.2, "NONE", now + timedelta(seconds=10)),
            ("b_r3", "bench_imp1_01", "bench_imp1", "v1_chamfer", "real", "CYCLE", "608ZZ", "OK", 2700, 0, 0, 0.8, None, None, "NONE", now + timedelta(seconds=20)),
            ("b_r4", "bench_imp1_01", "bench_imp1", "v1_chamfer", "real", "BATCH", "608ZZ", "OK", 13200, None, 0, None, 3.1, 0.9, "NONE", now + timedelta(seconds=30)),
        ]
        for r in run_rows:
            await sess.execute(
                text(
                    """
                    INSERT INTO runs (
                        source_line_hash, run_id, exp_tag, jig_ver, mode, record_type,
                        part_type, verdict, total_ms, handover_wait_ms, recovery_ms,
                        place_err_mm, dock_pos_err_mm, dock_yaw_err_deg, fail_code, recorded_at
                    ) VALUES (
                        :h, :run_id, :exp_tag, :jig_ver, :mode, :record_type,
                        :part_type, :verdict, :total_ms, :hw, :rec,
                        :place, :dpos, :dyaw, :fc, :ts
                    ) ON CONFLICT DO NOTHING
                    """
                ),
                {
                    "h": f"{r[0]}_0000000000000000",
                    "run_id": r[1], "exp_tag": r[2], "jig_ver": r[3], "mode": r[4],
                    "record_type": r[5], "part_type": r[6], "verdict": r[7], "total_ms": r[8],
                    "hw": r[9], "rec": r[10], "place": r[11], "dpos": r[12], "dyaw": r[13],
                    "fc": r[14], "ts": r[15],
                },
            )

        for idx, (rid, fc, _) in enumerate(TRACK_A_CASES):
            await sess.execute(
                text(
                    """
                    INSERT INTO events (
                        source_line_hash, recorded_at, run_id, exp_tag, jig_ver,
                        mode, state, event, step_ms, fail_code, meta
                    ) VALUES (
                        :h, :ts, :run_id, 'bench_base', 'v0_raw',
                        'real', 'ERROR', :ev, 450, :fc, CAST(:meta AS JSONB)
                    ) ON CONFLICT DO NOTHING
                    """
                ),
                {
                    "h": f"bench_ev_{idx}_0000000000000",
                    "ts": now + timedelta(seconds=100 + idx),
                    "run_id": rid,
                    "ev": f"FAULT_{fc}",
                    "fc": fc,
                    "meta": json.dumps({"attempt": 3, "slot": "SLOT_A"}),
                },
            )


async def _cleanup_benchmark_data(db: Database) -> None:
    async with db.session() as sess:
        await sess.execute(text("DELETE FROM events WHERE exp_tag IN ('bench_base', 'bench_imp1')"))
        await sess.execute(text("DELETE FROM runs WHERE exp_tag IN ('bench_base', 'bench_imp1')"))


def _base_url_for_model(default_url: str, model: str) -> str:
    if model.startswith("gemini-"):
        return "https://gms.ssafy.io/gmsapi/generativelanguage.googleapis.com/v1beta/openai/"
    return default_url


async def main(allow_fallback: bool = False) -> int:
    base_settings = Settings()
    if not base_settings.gms_api_key and not allow_fallback:
        print("ERROR: gms_api_key missing in environment / mes_app/.env (pass --allow-fallback for dry-run)")
        return 1

    db = Database(base_settings.database_url)
    await db.init_schema()
    await _seed_benchmark_data(db)

    results: Dict[str, Any] = {"track_a": [], "track_b": []}
    try:
        # Track A: 3 models x 6 cases
        for model in TRACK_A_MODELS:
            cfg = base_settings.model_copy(
                update={
                    "llm_model_track_a": model,
                    "gms_base_url": _base_url_for_model(base_settings.gms_base_url, model),
                    "agent_rate_limit_per_min": 200,
                    "agent_timeout_ms": 8000,
                }
            )
            agent = MonitoringAgent(db, cfg)
            latencies: List[int] = []
            tokens: List[int] = []
            ok_fmt = 0
            ok_cause = 0
            ok_live = 0

            for rid, fc, keywords in TRACK_A_CASES:
                res = await agent.diagnose(run_id=rid, fail_code=fc, window_events=15)
                latencies.append(res["latency_ms"])
                tokens.append(res["token_usage"]["prompt"] + res["token_usage"]["completion"])
                if not res["fallback"]:
                    ok_live += 1
                lines = res["summary_lines"]
                if 1 <= len(lines) <= 3:
                    ok_fmt += 1
                joined = " ".join(lines).lower()
                if any(k.lower() in joined for k in keywords):
                    ok_cause += 1

            results["track_a"].append(
                {
                    "model": model,
                    "live_ok": f"{ok_live}/6",
                    "cause_acc_pct": round((ok_cause / 6) * 100, 1),
                    "format_pct": round((ok_fmt / 6) * 100, 1),
                    "avg_ms": round(sum(latencies) / len(latencies), 1),
                    "avg_tokens": round(sum(tokens) / len(tokens), 1),
                }
            )

        # Track B: 3 models x 4 cases
        for model in TRACK_B_MODELS:
            cfg = base_settings.model_copy(
                update={
                    "llm_model_track_b": model,
                    "gms_base_url": _base_url_for_model(base_settings.gms_base_url, model),
                    "agent_rate_limit_per_min": 200,
                    "agent_timeout_ms": 10000,
                }
            )
            agent = MonitoringAgent(db, cfg)
            latencies = []
            tokens = []
            ok_live = 0
            ok_facts = 0

            for kind, arg, expected_strs in TRACK_B_CASES:
                if kind == "query":
                    res = await agent.query(question=arg, run_id=None)
                    text_out = res["answer"]
                else:
                    b_exp, b_jig, t_exp, t_jig = arg
                    res = await agent.report(b_exp, b_jig, t_exp, t_jig)
                    text_out = res["markdown"]
                latencies.append(res["latency_ms"])
                tokens.append(res["token_usage"]["prompt"] + res["token_usage"]["completion"])
                if not res["fallback"]:
                    ok_live += 1
                # Count grounded if at least 2 expected numeric facts appear verbatim
                hits = sum(1 for s in expected_strs if s in text_out or s.rstrip("0").rstrip(".") in text_out)
                if hits >= min(2, len(expected_strs)):
                    ok_facts += 1

            results["track_b"].append(
                {
                    "model": model,
                    "live_ok": f"{ok_live}/4",
                    "factual_pct": round((ok_facts / 4) * 100, 1),
                    "avg_ms": round(sum(latencies) / len(latencies), 1),
                    "avg_tokens": round(sum(tokens) / len(tokens), 1),
                }
            )
    finally:
        await _cleanup_benchmark_data(db)
        await db.dispose()

    print(json.dumps(results, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Benchmark SSAFY GMS Track A/B models (docs/07)")
    parser.add_argument("--allow-fallback", action="store_true", help="Run dry-run using Rule-based fallback when GMS_API_KEY is unset")
    parsed = parser.parse_args()
    raise SystemExit(asyncio.run(main(allow_fallback=parsed.allow_fallback)))
