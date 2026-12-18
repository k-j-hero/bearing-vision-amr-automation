"""Tests for offline pandas/matplotlib KPI aggregator (F-B26b)."""

from __future__ import annotations

import csv
from pathlib import Path

from offline_report import compare_csv, render_chart, render_markdown


def test_offline_report_separates_cycle_and_batch_and_renders_png(tmp_path: Path) -> None:
    csv_path = tmp_path / "runs.csv"
    cols = [
        "run_id", "exp_tag", "jig_ver", "mode", "record_type", "part_type",
        "verdict", "total_ms", "handover_wait_ms", "recovery_ms",
        "place_err_mm", "dock_pos_err_mm", "dock_yaw_err_deg", "fail_code", "timestamp",
    ]
    rows = [
        ["r1", "baseline_real", "v0_raw", "real", "CYCLE", "608ZZ", "OK", "3200", "0", "0", "1.400", "", "", "NONE", "2026-12-17T10:00:00+09:00"],
        ["r1", "baseline_real", "v0_raw", "real", "BATCH", "608ZZ", "OK", "16000", "", "0", "", "8.200", "2.100", "NONE", "2026-12-17T10:00:20+09:00"],
        ["r2", "imp1", "v1_chamfer", "real", "CYCLE", "608ZZ", "OK", "2800", "0", "0", "0.900", "", "", "NONE", "2026-12-17T10:05:00+09:00"],
        ["r2", "imp1", "v1_chamfer", "real", "BATCH", "608ZZ", "OK", "13000", "", "0", "", "3.100", "0.800", "NONE", "2026-12-17T10:05:20+09:00"],
    ]
    with csv_path.open("w", encoding="utf-8", newline="") as fp:
        w = csv.writer(fp)
        w.writerow(cols)
        w.writerows(rows)

    rep = compare_csv(csv_path, "baseline_real", "v0_raw", "imp1", "v1_chamfer")
    assert rep["baseline"]["counts"]["cycle_n"] == 1
    assert rep["baseline"]["counts"]["batch_n"] == 1
    assert rep["baseline"]["cycle_total_ms"]["avg"] == 3200.0
    assert rep["baseline"]["dock_pos_err_mm"]["avg"] == 8.2
    assert rep["delta_pct"]["dock_pos_err_mm_avg_pct"] == -62.2

    md = render_markdown(rep)
    assert "-62.2" in md
    png_path = tmp_path / "out" / "kpi.png"
    render_chart(rep, png_path)
    assert png_path.is_file() and png_path.stat().st_size > 1000
