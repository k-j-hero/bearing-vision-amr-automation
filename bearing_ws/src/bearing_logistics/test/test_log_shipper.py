"""Unit tests for Store-and-Forward LogShipper (F-B06)."""

from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List

from bearing_logistics_py.edge_logger import EdgeLogger, KST
from bearing_logistics_py.log_shipper import LogShipper, ShipResult


class FakeIngestTransport:
    def __init__(self, fail: bool = False) -> None:
        self.fail = fail
        self.batches: List[Dict[str, Any]] = []
        self.reject_indices: List[int] = []

    def post_batch(self, endpoint: str, payload: Dict[str, Any], timeout_s: float) -> ShipResult:
        if self.fail:
            return ShipResult(accepted=False, error="connection refused")
        self.batches.append({"endpoint": endpoint, "rows": payload["rows"]})
        rejected = tuple(
            {"index": i, "reason": "invalid_row"}
            for i in self.reject_indices
            if 0 <= i < len(payload["rows"])
        )
        inserted = len(payload["rows"]) - len(rejected)
        return ShipResult(accepted=True, inserted=inserted, skipped=0, rejected=rejected)


def _fixed_now() -> datetime:
    return datetime(2026, 12, 12, 13, 0, 0, tzinfo=KST)


def test_log_shipper_cursor_and_empty_to_null(tmp_path: Path) -> None:
    log_root = tmp_path / "logs"
    logger = EdgeLogger(log_root / "dev", run_id="r_ship", mode="mock", now_fn=_fixed_now)
    logger.log_cycle(part_type="608ZZ", verdict="OK", total_ms=500, handover_wait_ms=0, place_err_mm=1.2)
    logger.log_batch(target_part_type="608ZZ", verdict="OK", total_ms=3000, dock_pos_err_mm=4.5, dock_yaw_err_deg=1.0)
    logger.log_event(state="IDLE", event="CYCLE_DONE", step_ms=500)

    transport = FakeIngestTransport()
    shipper = LogShipper(
        log_root=log_root,
        cursor_path=tmp_path / "state" / "cursors.json",
        dlq_path=tmp_path / "state" / "dlq.jsonl",
        transport=transport,
    )

    stats = shipper.poll_once()
    assert stats == {"shipped": 3, "dlq": 0, "failed": 0}
    runs_rows = transport.batches[0]["rows"]
    assert len(runs_rows) == 2
    assert runs_rows[0]["record_type"] == "CYCLE"
    assert runs_rows[0]["dock_pos_err_mm"] is None
    assert runs_rows[1]["record_type"] == "BATCH"
    assert runs_rows[1]["handover_wait_ms"] is None
    assert len(runs_rows[0]["row_hash"]) == 64

    # Re-polling with persisted cursor sends 0 duplicates
    shipper2 = LogShipper(
        log_root=log_root,
        cursor_path=tmp_path / "state" / "cursors.json",
        dlq_path=tmp_path / "state" / "dlq.jsonl",
        transport=transport,
    )
    assert shipper2.poll_once() == {"shipped": 0, "dlq": 0, "failed": 0}


def test_log_shipper_backoff_and_poison_line_dlq(tmp_path: Path) -> None:
    log_root = tmp_path / "logs"
    dev_dir = log_root / "dev"
    dev_dir.mkdir(parents=True)
    events_path = dev_dir / "events.jsonl"
    events_path.write_text(
        '{"timestamp":"2026-12-12T13:00:00+09:00","run_id":"r1","exp_tag":"dev_test","jig_ver":"v0_raw","mode":"mock","state":"IDLE","event":"OK","step_ms":10,"fail_code":"NONE","meta":{}}\n'
        'NOT_VALID_JSON\n',
        encoding="utf-8",
    )

    transport = FakeIngestTransport(fail=True)
    dlq_path = tmp_path / "state" / "dlq.jsonl"
    shipper = LogShipper(
        log_root=log_root,
        cursor_path=tmp_path / "state" / "cursors.json",
        dlq_path=dlq_path,
        transport=transport,
        base_backoff_s=1.0,
    )

    # 1. Server down -> failed=1, backoff increases, valid line preserved
    res1 = shipper.poll_once()
    assert res1["failed"] == 1
    assert shipper.current_backoff_s() == 1.0

    # 2. Server recovers -> valid line shipped, poison line quarantined to DLQ
    transport.fail = False
    res2 = shipper.poll_once()
    assert res2 == {"shipped": 1, "dlq": 1, "failed": 0}
    assert shipper.current_backoff_s() == 0.0
    dlq_lines = dlq_path.read_text(encoding="utf-8").splitlines()
    assert len(dlq_lines) == 1
    assert json.loads(dlq_lines[0])["raw_line"] == "NOT_VALID_JSON"
