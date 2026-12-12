"""Unit tests for EdgeLogger (F-B05): 15-col CSV, CYCLE/BATCH NULL rules, NTP & path guards."""

from __future__ import annotations

import csv
import json
from datetime import datetime
from pathlib import Path

import pytest

from bearing_logistics_py.edge_logger import (
    KST,
    RUNS_CSV_COLUMNS,
    EdgeLogger,
)


def _fixed_now() -> datetime:
    return datetime(2026, 12, 12, 14, 30, 0, 123000, tzinfo=KST)


def test_runs_csv_15_columns_and_cycle_batch_null_rules(tmp_path: Path) -> None:
    log_dir = tmp_path / "logs" / "dev"
    logger = EdgeLogger(
        log_dir=log_dir,
        run_id="20261212_mock_01",
        exp_tag="dev_test",
        jig_ver="v0_raw",
        mode="mock",
        now_fn=_fixed_now,
    )

    logger.log_cycle(
        part_type="608ZZ",
        verdict="OK",
        total_ms=4820,
        handover_wait_ms=0,
        recovery_ms=0,
        place_err_mm=1.35,
        fail_code="NONE",
    )
    logger.log_batch(
        target_part_type="608ZZ",
        verdict="OK",
        total_ms=28400,
        recovery_ms=0,
        dock_pos_err_mm=6.2,
        dock_yaw_err_deg=1.4,
        fail_code="NONE",
    )

    with (log_dir / "runs.csv").open("r", encoding="utf-8", newline="") as fp:
        rows = list(csv.reader(fp))

    assert tuple(rows[0]) == RUNS_CSV_COLUMNS
    assert len(rows[0]) == 15
    assert len(rows) == 3

    cycle_row = dict(zip(RUNS_CSV_COLUMNS, rows[1]))
    assert cycle_row["record_type"] == "CYCLE"
    assert cycle_row["handover_wait_ms"] == "0"
    assert cycle_row["place_err_mm"] == "1.350"
    assert cycle_row["dock_pos_err_mm"] == ""
    assert cycle_row["dock_yaw_err_deg"] == ""

    batch_row = dict(zip(RUNS_CSV_COLUMNS, rows[2]))
    assert batch_row["record_type"] == "BATCH"
    assert batch_row["part_type"] == "608ZZ"
    assert batch_row["handover_wait_ms"] == ""
    assert batch_row["place_err_mm"] == ""
    assert batch_row["dock_pos_err_mm"] == "6.200"
    assert batch_row["dock_yaw_err_deg"] == "1.400"


def test_events_jsonl_required_10_keys_and_invalid_enums_rejected(tmp_path: Path) -> None:
    log_dir = tmp_path / "logs" / "dev"
    logger = EdgeLogger(log_dir=log_dir, run_id="20261212_mock_02", now_fn=_fixed_now)

    logger.log_event(
        state="INSPECT",
        event="INSPECT_DONE",
        step_ms=140,
        fail_code="NONE",
        meta={"glare_pixel_ratio": 0.04},
    )

    lines = (log_dir / "events.jsonl").read_text(encoding="utf-8").splitlines()
    assert len(lines) == 1
    obj = json.loads(lines[0])
    for key in (
        "timestamp",
        "run_id",
        "exp_tag",
        "jig_ver",
        "mode",
        "state",
        "event",
        "step_ms",
        "fail_code",
        "meta",
    ):
        assert key in obj

    with pytest.raises(ValueError):
        logger.log_event(state="UNKNOWN_STATE", event="BAD")

    with pytest.raises(ValueError):
        logger.log_cycle(part_type="608ZZ", verdict="NG", total_ms=100, fail_code="CUSTOM_BAD_CODE")


def test_official_exp_policy_blocks_mock_and_dev_test(tmp_path: Path) -> None:
    exp_dir = tmp_path / "logs" / "exp"
    with pytest.raises(ValueError):
        EdgeLogger(log_dir=exp_dir, run_id="r1", exp_tag="baseline_sim", mode="mock", now_fn=_fixed_now)
    with pytest.raises(ValueError):
        EdgeLogger(log_dir=exp_dir, run_id="r2", exp_tag="dev_test", mode="sim", now_fn=_fixed_now)


def test_ntp_clock_guard_rejects_unsynced_rpi_clock(tmp_path: Path) -> None:
    stale_clock = lambda: datetime(1970, 1, 1, 0, 0, 10, tzinfo=KST)
    with pytest.raises(RuntimeError):
        EdgeLogger(log_dir=tmp_path / "logs" / "dev", run_id="r3", now_fn=stale_clock)
