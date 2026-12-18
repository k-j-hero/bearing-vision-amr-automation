#!/usr/bin/env python3
"""Offline pandas/matplotlib KPI aggregator and Before-vs-After report CLI (F-B26b / Plan B).

Strictly enforces CYCLE vs BATCH separation on the frozen 15-column runs.csv schema.
Requires system Python (pandas, matplotlib).
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any, Dict, Optional

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd


FAIL_CODES_ORDER = (
    "NONE",
    "VIS_GLARE_FAIL",
    "JIG_GRASP_FAIL",
    "CAL_MARKER_MISS",
    "DOCK_TOL_EXCEED",
    "COM_TIMEOUT",
)


def _safe_stats(series: pd.Series) -> Dict[str, Optional[float]]:
    clean = pd.to_numeric(series, errors="coerce").dropna()
    n = int(len(clean))
    if n == 0:
        return {"n": 0, "avg": None, "p95": None, "max": None}
    return {
        "n": n,
        "avg": round(float(clean.mean()), 3),
        "p95": round(float(clean.quantile(0.95)), 3),
        "max": round(float(clean.max()), 3),
    }


def _delta_pct(base_val: Optional[float], target_val: Optional[float]) -> Optional[float]:
    if base_val is None or target_val is None or base_val == 0:
        return None
    return round(((target_val - base_val) / base_val) * 100.0, 2)


def summarize_cohort(df: pd.DataFrame, exp_tag: str, jig_ver: Optional[str] = None) -> Dict[str, Any]:
    """Compute CYCLE/BATCH-separated 6 KPI metrics for one (exp_tag, optional jig_ver) slice."""
    sub = df[df["exp_tag"] == exp_tag]
    if jig_ver:
        sub = sub[sub["jig_ver"] == jig_ver]

    cycles = sub[sub["record_type"] == "CYCLE"]
    batches = sub[sub["record_type"] == "BATCH"]
    rec_rows = sub[pd.to_numeric(sub["recovery_ms"], errors="coerce").fillna(0) > 0]

    fc_counts = {fc: int((sub["fail_code"] == fc).sum()) for fc in FAIL_CODES_ORDER}

    return {
        "exp_tag": exp_tag,
        "jig_ver": jig_ver or "ALL",
        "counts": {
            "total": int(len(sub)),
            "cycle_n": int(len(cycles)),
            "batch_n": int(len(batches)),
            "ok_n": int((sub["verdict"] == "OK").sum()),
            "ng_n": int((sub["verdict"] == "NG").sum()),
        },
        "cycle_total_ms": _safe_stats(cycles["total_ms"]),
        "batch_total_ms": _safe_stats(batches["total_ms"]),
        "handover_wait_ms": _safe_stats(cycles["handover_wait_ms"]),
        "place_err_mm": _safe_stats(cycles["place_err_mm"]),
        "dock_pos_err_mm": _safe_stats(batches["dock_pos_err_mm"]),
        "dock_yaw_err_deg": _safe_stats(batches["dock_yaw_err_deg"]),
        "recovery_ms": _safe_stats(rec_rows["recovery_ms"]),
        "fail_code_dist": fc_counts,
    }


def compare_csv(
    csv_path: Path,
    baseline_exp: str,
    baseline_jig: Optional[str] = None,
    target_exp: Optional[str] = None,
    target_jig: Optional[str] = None,
) -> Dict[str, Any]:
    """Load runs.csv and compare baseline vs optional target cohort."""
    df = pd.read_csv(csv_path)
    base = summarize_cohort(df, baseline_exp, baseline_jig)
    target = summarize_cohort(df, target_exp, target_jig) if target_exp else None
    deltas: Dict[str, Optional[float]] = {}
    if target is not None:
        for key in (
            "cycle_total_ms",
            "batch_total_ms",
            "handover_wait_ms",
            "place_err_mm",
            "dock_pos_err_mm",
            "dock_yaw_err_deg",
            "recovery_ms",
        ):
            deltas[f"{key}_avg_pct"] = _delta_pct(base[key]["avg"], target[key]["avg"])
    return {"baseline": base, "target": target, "delta_pct": deltas}


def render_markdown(report: Dict[str, Any]) -> str:
    """Format a Markdown Before-vs-After KPI table."""
    b = report["baseline"]
    t = report["target"]
    d = report["delta_pct"]

    def _fmt(v: Optional[float]) -> str:
        return "-" if v is None else f"{v}"

    rows = [
        ("CYCLE total_ms (avg)", "cycle_total_ms"),
        ("BATCH total_ms (avg)", "batch_total_ms"),
        ("handover_wait_ms (avg)", "handover_wait_ms"),
        ("place_err_mm (avg)", "place_err_mm"),
        ("dock_pos_err_mm (avg)", "dock_pos_err_mm"),
        ("dock_yaw_err_deg (avg)", "dock_yaw_err_deg"),
        ("recovery_ms (avg)", "recovery_ms"),
    ]
    lines = [
        "# Offline KPI Comparison Report",
        "",
        f"- **Baseline**: `{b['exp_tag']}` / `{b['jig_ver']}` (CYCLE={b['counts']['cycle_n']}, BATCH={b['counts']['batch_n']}, OK={b['counts']['ok_n']}, NG={b['counts']['ng_n']})",
    ]
    if t:
        lines.append(
            f"- **Target**: `{t['exp_tag']}` / `{t['jig_ver']}` (CYCLE={t['counts']['cycle_n']}, BATCH={t['counts']['batch_n']}, OK={t['counts']['ok_n']}, NG={t['counts']['ng_n']})"
        )
    lines.extend(
        [
            "",
            "| Metric | Baseline | Target | Delta (%) |",
            "| :--- | :---: | :---: | :---: |",
        ]
    )
    for label, key in rows:
        bv = _fmt(b[key]["avg"])
        tv = _fmt(t[key]["avg"]) if t else "-"
        dv = _fmt(d.get(f"{key}_avg_pct")) if t else "-"
        lines.append(f"| {label} | {bv} | {tv} | {dv} |")
    lines.append("")
    lines.append(f"- **Baseline fail_code**: `{b['fail_code_dist']}`")
    if t:
        lines.append(f"- **Target fail_code**: `{t['fail_code_dist']}`")
    return "\n".join(lines) + "\n"


def render_chart(report: Dict[str, Any], out_png: Path) -> None:
    """Generate Before-vs-After comparison PNG chart."""
    b = report["baseline"]
    t = report["target"]
    labels = ["Baseline"] + (["Target"] if t else [])
    colors = ["#4c8bf5", "#2ea043"][: len(labels)]

    fig, axes = plt.subplots(2, 2, figsize=(10, 6.5))
    fig.suptitle(
        f"Bearing Cell KPI Comparison: {b['exp_tag']}" + (f" vs {t['exp_tag']}" if t else ""),
        fontsize=12,
        fontweight="bold",
    )

    def _vals(metric: str) -> list[float]:
        out = [float(b[metric]["avg"] or 0.0)]
        if t:
            out.append(float(t[metric]["avg"] or 0.0))
        return out

    axes[0, 0].bar(labels, _vals("cycle_total_ms"), color=colors)
    axes[0, 0].set_title("CYCLE Avg Time (ms)")
    axes[0, 0].grid(axis="y", alpha=0.3)

    axes[0, 1].bar(labels, _vals("batch_total_ms"), color=colors)
    axes[0, 1].set_title("BATCH Avg Time (ms)")
    axes[0, 1].grid(axis="y", alpha=0.3)

    axes[1, 0].bar(labels, _vals("dock_pos_err_mm"), color=colors)
    axes[1, 0].axhline(10.0, color="#da3633", linestyle="--", linewidth=1.2, label="10.0mm Limit")
    axes[1, 0].set_title("Dock Position Error Avg (mm)")
    axes[1, 0].legend(loc="upper right", fontsize=8)
    axes[1, 0].grid(axis="y", alpha=0.3)

    axes[1, 1].bar(labels, _vals("place_err_mm"), color=colors)
    axes[1, 1].set_title("Place Error Avg (mm)")
    axes[1, 1].grid(axis="y", alpha=0.3)

    plt.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description="Offline pandas/matplotlib KPI comparison report (F-B26b)")
    parser.add_argument("--csv", required=True, help="Path to runs.csv")
    parser.add_argument("--baseline-exp", required=True, help="Baseline exp_tag")
    parser.add_argument("--baseline-jig", default=None, help="Optional baseline jig_ver")
    parser.add_argument("--target-exp", default=None, help="Optional target exp_tag")
    parser.add_argument("--target-jig", default=None, help="Optional target jig_ver")
    parser.add_argument("--out-dir", default="logs/dev/offline_report", help="Output directory for md and png")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    report = compare_csv(
        Path(args.csv),
        baseline_exp=args.baseline_exp,
        baseline_jig=args.baseline_jig,
        target_exp=args.target_exp,
        target_jig=args.target_jig,
    )
    md = render_markdown(report)
    md_path = out_dir / "kpi_summary.md"
    png_path = out_dir / "kpi_comparison.png"
    md_path.write_text(md, encoding="utf-8")
    render_chart(report, png_path)
    print(md)
    print(f"Saved: {md_path} and {png_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
