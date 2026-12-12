"""Edge SSOT central logger (F-B05): runs.csv (15 fixed columns) + events.jsonl."""

from __future__ import annotations

import csv
import json
import os
import threading
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Callable, Dict, Optional

KST = timezone(timedelta(hours=9))

RUNS_CSV_COLUMNS = (
    "run_id",
    "exp_tag",
    "jig_ver",
    "mode",
    "record_type",
    "part_type",
    "verdict",
    "total_ms",
    "handover_wait_ms",
    "recovery_ms",
    "place_err_mm",
    "dock_pos_err_mm",
    "dock_yaw_err_deg",
    "fail_code",
    "timestamp",
)

FAIL_CODES = frozenset(
    {
        "NONE",
        "VIS_GLARE_FAIL",
        "JIG_GRASP_FAIL",
        "CAL_MARKER_MISS",
        "DOCK_TOL_EXCEED",
        "COM_TIMEOUT",
    }
)

VALID_MODES = frozenset({"sim", "real", "mock"})
VALID_RECORD_TYPES = frozenset({"CYCLE", "BATCH"})
VALID_VERDICTS = frozenset({"OK", "NG"})

VALID_STATES = frozenset(
    {
        # STD 4.1 Single-bearing Cycle FSM
        "IDLE",
        "WAIT_AVAILABLE_SLOT",
        "INSPECT",
        "PICK",
        "PLACE_OK",
        "PLACE_NG",
        "TRAY_FULL_EVENT",
        "ERROR",
        "RECOVERING",
        # STD 4.2 Parallel Batch Transfer FSM (DEC-012 3-way recovery split)
        "WAIT_TRAY",
        "TRAY_FULL",
        "DOCKED",
        "TRAY_LOADED",
        "MOVING_NEXT",
        "RETURN_DOCKED",
        "LOAD_ERROR",
        "RECOVERING_LOAD",
        "RETURN_DOCK_ERROR",
        "RECOVERING_RETURN_DOCK",
        "RETURN_HANDOVER_ERROR",
        "RECOVERING_RETURN_HANDOVER",
    }
)


def _format_float(value: Optional[float], decimals: int = 3) -> str:
    if value is None:
        return ""
    return f"{float(value):.{decimals}f}"


def _format_int(value: Optional[int]) -> str:
    if value is None:
        return ""
    return str(int(value))


class EdgeLogger:
    """Thread-safe local SSOT logger writing runs.csv and events.jsonl with immediate flush+fsync."""

    def __init__(
        self,
        log_dir: str | Path,
        run_id: str,
        exp_tag: str = "dev_test",
        jig_ver: str = "v0_raw",
        mode: str = "mock",
        now_fn: Optional[Callable[[], datetime]] = None,
        enforce_clock_year: int = 2026,
    ) -> None:
        if mode not in VALID_MODES:
            raise ValueError(f"Invalid mode '{mode}'. Expected one of {sorted(VALID_MODES)}")

        self._now_fn = now_fn or (lambda: datetime.now(KST))
        self._enforce_clock_year = enforce_clock_year
        self._lock = threading.Lock()

        self.log_dir = Path(log_dir)
        self.run_id = run_id
        self.exp_tag = exp_tag
        self.jig_ver = jig_ver
        self.mode = mode

        self._validate_log_path_policy()
        self.verify_ntp_clock()

        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.runs_csv_path = self.log_dir / "runs.csv"
        self.events_jsonl_path = self.log_dir / "events.jsonl"

        self._ensure_csv_header()

    def _validate_log_path_policy(self) -> None:
        """Prevent mock/dev runs from contaminating official logs/exp/ directory."""
        normalized_parts = [part.lower() for part in self.log_dir.parts]
        is_official_exp = "exp" in normalized_parts and "logs" in normalized_parts
        if is_official_exp:
            if self.mode == "mock":
                raise ValueError("Policy violation: mode='mock' is forbidden inside official logs/exp/")
            if self.exp_tag == "dev_test":
                raise ValueError("Policy violation: exp_tag='dev_test' is forbidden inside official logs/exp/")

    def verify_ntp_clock(self) -> datetime:
        """Verify system clock has synced via chrony/NTP (No-RTC guard: year >= 2026)."""
        now = self._now_fn()
        if now.tzinfo is None:
            now = now.replace(tzinfo=KST)
        if now.year < self._enforce_clock_year:
            raise RuntimeError(
                f"Clock unsynchronized ({now.isoformat()} < year {self._enforce_clock_year}). "
                "Verify chrony/NTP on RPi before logging."
            )
        return now

    def update_work_order(
        self,
        run_id: str,
        exp_tag: str,
        jig_ver: str,
    ) -> None:
        """Update active work-order metadata for subsequent log rows."""
        with self._lock:
            prev = (self.run_id, self.exp_tag, self.jig_ver)
            self.run_id = run_id
            self.exp_tag = exp_tag
            self.jig_ver = jig_ver
            try:
                self._validate_log_path_policy()
            except ValueError:
                self.run_id, self.exp_tag, self.jig_ver = prev
                raise

    def _ensure_csv_header(self) -> None:
        if not self.runs_csv_path.exists() or self.runs_csv_path.stat().st_size == 0:
            with self.runs_csv_path.open("w", encoding="utf-8", newline="") as fp:
                writer = csv.writer(fp, lineterminator="\n")
                writer.writerow(RUNS_CSV_COLUMNS)
                fp.flush()
                os.fsync(fp.fileno())

    def _iso_now(self) -> str:
        now = self.verify_ntp_clock()
        return now.isoformat(timespec="milliseconds")

    def log_cycle(
        self,
        part_type: str,
        verdict: str,
        total_ms: int,
        handover_wait_ms: int = 0,
        recovery_ms: int = 0,
        place_err_mm: Optional[float] = None,
        fail_code: str = "NONE",
    ) -> Dict[str, str]:
        """Record one completed single-bearing CYCLE row to runs.csv (dock fields strictly '')."""
        return self._write_run_row(
            record_type="CYCLE",
            part_type=part_type,
            verdict=verdict,
            total_ms=total_ms,
            handover_wait_ms=handover_wait_ms,
            recovery_ms=recovery_ms,
            place_err_mm=place_err_mm,
            dock_pos_err_mm=None,
            dock_yaw_err_deg=None,
            fail_code=fail_code,
        )

    def log_batch(
        self,
        target_part_type: str,
        verdict: str,
        total_ms: int,
        recovery_ms: int = 0,
        dock_pos_err_mm: Optional[float] = None,
        dock_yaw_err_deg: Optional[float] = None,
        fail_code: str = "NONE",
    ) -> Dict[str, str]:
        """Record one completed tray BATCH transfer row to runs.csv (handover_wait & place_err strictly '')."""
        return self._write_run_row(
            record_type="BATCH",
            part_type=target_part_type,
            verdict=verdict,
            total_ms=total_ms,
            handover_wait_ms=None,
            recovery_ms=recovery_ms,
            place_err_mm=None,
            dock_pos_err_mm=dock_pos_err_mm,
            dock_yaw_err_deg=dock_yaw_err_deg,
            fail_code=fail_code,
        )

    def _write_run_row(
        self,
        record_type: str,
        part_type: str,
        verdict: str,
        total_ms: int,
        handover_wait_ms: Optional[int],
        recovery_ms: Optional[int],
        place_err_mm: Optional[float],
        dock_pos_err_mm: Optional[float],
        dock_yaw_err_deg: Optional[float],
        fail_code: str,
    ) -> Dict[str, str]:
        if record_type not in VALID_RECORD_TYPES:
            raise ValueError(f"Invalid record_type '{record_type}'")
        if verdict not in VALID_VERDICTS:
            raise ValueError(f"Invalid verdict '{verdict}' (expected OK or NG)")
        if fail_code not in FAIL_CODES:
            raise ValueError(f"Invalid fail_code '{fail_code}'. Must be one of {sorted(FAIL_CODES)}")

        # Enforce CYCLE vs BATCH empty-string (SQL NULL) contract strictly
        if record_type == "CYCLE":
            dock_pos_err_mm = None
            dock_yaw_err_deg = None
            if handover_wait_ms is None:
                handover_wait_ms = 0
            if recovery_ms is None:
                recovery_ms = 0
        else:  # BATCH
            handover_wait_ms = None
            place_err_mm = None
            if recovery_ms is None:
                recovery_ms = 0

        with self._lock:
            row = {
                "run_id": self.run_id,
                "exp_tag": self.exp_tag,
                "jig_ver": self.jig_ver,
                "mode": self.mode,
                "record_type": record_type,
                "part_type": part_type,
                "verdict": verdict,
                "total_ms": _format_int(max(0, int(total_ms))),
                "handover_wait_ms": _format_int(max(0, int(handover_wait_ms))) if handover_wait_ms is not None else "",
                "recovery_ms": _format_int(max(0, int(recovery_ms))) if recovery_ms is not None else "",
                "place_err_mm": _format_float(place_err_mm),
                "dock_pos_err_mm": _format_float(dock_pos_err_mm),
                "dock_yaw_err_deg": _format_float(dock_yaw_err_deg),
                "fail_code": fail_code,
                "timestamp": self._iso_now(),
            }
            with self.runs_csv_path.open("a", encoding="utf-8", newline="") as fp:
                writer = csv.writer(fp, lineterminator="\n")
                writer.writerow([row[col] for col in RUNS_CSV_COLUMNS])
                fp.flush()
                os.fsync(fp.fileno())
            return row

    def log_event(
        self,
        state: str,
        event: str,
        step_ms: int = 0,
        fail_code: str = "NONE",
        meta: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        """Append one structured JSON event line to events.jsonl with immediate flush+fsync."""
        if state not in VALID_STATES:
            raise ValueError(f"Invalid state '{state}'. Must match official STD Enum.")
        if fail_code not in FAIL_CODES:
            raise ValueError(f"Invalid fail_code '{fail_code}'. Must be one of {sorted(FAIL_CODES)}")

        with self._lock:
            payload: Dict[str, Any] = {
                "timestamp": self._iso_now(),
                "run_id": self.run_id,
                "exp_tag": self.exp_tag,
                "jig_ver": self.jig_ver,
                "mode": self.mode,
                "state": state,
                "event": event,
                "step_ms": max(0, int(step_ms)),
                "fail_code": fail_code,
                "meta": dict(meta) if meta is not None else {},
            }
            line = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
            with self.events_jsonl_path.open("a", encoding="utf-8", newline="\n") as fp:
                fp.write(line + "\n")
                fp.flush()
                os.fsync(fp.fileno())
            return payload
