"""Store-and-Forward Log Shipper daemon (F-B06) for ③ RPi -> ① Laptop MES.

Features:
- Multi-file tracking by relative path: {"<relpath>": {"inode": int, "byte_offset": int, "line_no": int}}
- Atomic cursor persistence (write temp + os.replace)
- Automatic inode/truncation reset detection
- runs.csv header (line_no == 1) skip + "" -> None + timestamp -> recorded_at + row_hash(sha256)
- Poison-line isolation: server-returned rejected[] entries appended to DLQ jsonl while cursor advances
- Exponential backoff when MES API is unreachable (zero OT blocking)
"""

from __future__ import annotations

import csv
import hashlib
import io
import json
import os
import urllib.error
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Protocol, Tuple

from .edge_logger import RUNS_CSV_COLUMNS


@dataclass(frozen=True)
class ShipResult:
    accepted: bool
    inserted: int = 0
    skipped: int = 0
    rejected: Tuple[Dict[str, Any], ...] = ()
    error: str = ""


class IngestTransport(Protocol):
    def post_batch(self, endpoint: str, payload: Dict[str, Any], timeout_s: float) -> ShipResult: ...


class HttpIngestTransport:
    """Stdlib urllib HTTP transport with X-OT-Token header."""

    def __init__(self, base_url: str, ot_token: str = "") -> None:
        self.base_url = base_url.rstrip("/")
        self.ot_token = ot_token

    def post_batch(self, endpoint: str, payload: Dict[str, Any], timeout_s: float) -> ShipResult:
        url = f"{self.base_url}{endpoint}"
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        headers = {"Content-Type": "application/json"}
        if self.ot_token:
            headers["X-OT-Token"] = self.ot_token
        req = urllib.request.Request(url, data=body, headers=headers, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                return ShipResult(
                    accepted=True,
                    inserted=int(data.get("inserted", 0)),
                    skipped=int(data.get("skipped", 0)),
                    rejected=tuple(data.get("rejected", ())),
                )
        except (urllib.error.URLError, TimeoutError, OSError, ValueError) as exc:
            return ShipResult(accepted=False, error=str(exc))


def _empty_to_none(val: str) -> Optional[str]:
    return None if val == "" else val


def _parse_optional_int(val: str) -> Optional[int]:
    return None if val == "" else int(val)


def _parse_optional_float(val: str) -> Optional[float]:
    return None if val == "" else float(val)


def parse_runs_csv_line(raw_line: str) -> Dict[str, Any]:
    """Parse a single runs.csv line into API-06 ingest JSON row with sha256 row_hash."""
    stripped = raw_line.rstrip("\r\n")
    row_values = next(csv.reader(io.StringIO(stripped)))
    if len(row_values) != len(RUNS_CSV_COLUMNS):
        raise ValueError(f"Expected {len(RUNS_CSV_COLUMNS)} CSV columns, got {len(row_values)}")

    raw = dict(zip(RUNS_CSV_COLUMNS, row_values))
    row_hash = hashlib.sha256(stripped.encode("utf-8")).hexdigest()
    return {
        "row_hash": row_hash,
        "run_id": raw["run_id"],
        "exp_tag": raw["exp_tag"],
        "jig_ver": raw["jig_ver"],
        "mode": raw["mode"],
        "record_type": raw["record_type"],
        "part_type": raw["part_type"],
        "verdict": raw["verdict"],
        "total_ms": int(raw["total_ms"]),
        "handover_wait_ms": _parse_optional_int(raw["handover_wait_ms"]),
        "recovery_ms": int(raw["recovery_ms"]),
        "place_err_mm": _parse_optional_float(raw["place_err_mm"]),
        "dock_pos_err_mm": _parse_optional_float(raw["dock_pos_err_mm"]),
        "dock_yaw_err_deg": _parse_optional_float(raw["dock_yaw_err_deg"]),
        "fail_code": raw["fail_code"],
        "recorded_at": _empty_to_none(raw["timestamp"]),
    }


def parse_events_jsonl_line(raw_line: str) -> Dict[str, Any]:
    """Parse a single events.jsonl line into API-07 ingest JSON row with sha256 event_hash."""
    stripped = raw_line.rstrip("\r\n")
    obj = json.loads(stripped)
    if not isinstance(obj, dict):
        raise ValueError("Event JSONL line must be a JSON object")
    event_hash = hashlib.sha256(stripped.encode("utf-8")).hexdigest()
    return {
        "event_hash": event_hash,
        "recorded_at": obj["timestamp"],
        "run_id": obj["run_id"],
        "exp_tag": obj["exp_tag"],
        "jig_ver": obj["jig_ver"],
        "mode": obj["mode"],
        "state": obj["state"],
        "event": obj["event"],
        "step_ms": int(obj["step_ms"]),
        "fail_code": obj["fail_code"],
        "meta": obj.get("meta", {}),
    }


class LogShipper:
    """Multi-file tailing & Store-and-Forward shipper with atomic cursor and DLQ."""

    def __init__(
        self,
        log_root: str | Path,
        cursor_path: str | Path,
        dlq_path: str | Path,
        transport: IngestTransport,
        timeout_s: float = 2.0,
        batch_size: int = 100,
        base_backoff_s: float = 1.0,
        max_backoff_s: float = 30.0,
    ) -> None:
        self.log_root = Path(log_root)
        self.cursor_path = Path(cursor_path)
        self.dlq_path = Path(dlq_path)
        self.transport = transport
        self.timeout_s = float(timeout_s)
        self.batch_size = max(1, int(batch_size))
        self.base_backoff_s = float(base_backoff_s)
        self.max_backoff_s = float(max_backoff_s)
        self._consecutive_failures = 0
        self._cursors: Dict[str, Dict[str, int]] = self._load_cursors()

    def _load_cursors(self) -> Dict[str, Dict[str, int]]:
        if not self.cursor_path.is_file():
            return {}
        with self.cursor_path.open("r", encoding="utf-8") as fp:
            data = json.load(fp)
        return data if isinstance(data, dict) else {}

    def _save_cursors(self) -> None:
        self.cursor_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.cursor_path.with_suffix(self.cursor_path.suffix + ".tmp")
        with tmp.open("w", encoding="utf-8") as fp:
            json.dump(self._cursors, fp, indent=2, sort_keys=True)
            fp.flush()
            os.fsync(fp.fileno())
        os.replace(tmp, self.cursor_path)

    def _append_dlq(self, relpath: str, line_no: int, raw_line: str, reason: str) -> None:
        self.dlq_path.parent.mkdir(parents=True, exist_ok=True)
        record = {
            "relpath": relpath,
            "line_no": line_no,
            "reason": reason,
            "raw_line": raw_line.rstrip("\r\n"),
        }
        with self.dlq_path.open("a", encoding="utf-8") as fp:
            fp.write(json.dumps(record, ensure_ascii=False) + "\n")
            fp.flush()

    def current_backoff_s(self) -> float:
        if self._consecutive_failures <= 0:
            return 0.0
        return min(self.max_backoff_s, self.base_backoff_s * (2 ** (self._consecutive_failures - 1)))

    def _ship_file(
        self,
        file_path: Path,
        endpoint: str,
        parser: Callable[[str], Dict[str, Any]],
        skip_header: bool,
    ) -> Tuple[int, int]:
        """Read pending complete lines from file_path and push in batches.

        Returns (shipped_count, dlq_count). Returns (-1, 0) on transport failure.
        """
        relpath = str(file_path.relative_to(self.log_root))
        stat = file_path.stat()
        inode = int(stat.st_ino)
        size = int(stat.st_size)

        cur = self._cursors.get(relpath, {"inode": inode, "byte_offset": 0, "line_no": 0})
        if cur["inode"] != inode or size < cur["byte_offset"]:
            cur = {"inode": inode, "byte_offset": 0, "line_no": 0}

        if size == cur["byte_offset"]:
            return 0, 0

        shipped = 0
        dlq_count = 0

        with file_path.open("rb") as fp:
            fp.seek(cur["byte_offset"])
            while True:
                batch_rows: List[Dict[str, Any]] = []
                batch_meta: List[Tuple[int, str]] = []
                pending_parse_dlq: List[Tuple[int, str, str]] = []
                new_offset = fp.tell()
                new_line_no = cur["line_no"]

                while len(batch_rows) < self.batch_size:
                    raw_bytes = fp.readline()
                    if not raw_bytes or not raw_bytes.endswith(b"\n"):
                        # Incomplete line still being flushed; rewind to last complete offset
                        fp.seek(new_offset)
                        break
                    new_offset = fp.tell()
                    new_line_no += 1
                    raw_line = raw_bytes.decode("utf-8", errors="replace")

                    if skip_header and new_line_no == 1:
                        continue
                    if not raw_line.strip():
                        continue

                    try:
                        parsed = parser(raw_line)
                        batch_rows.append(parsed)
                        batch_meta.append((new_line_no, raw_line))
                    except Exception as exc:
                        pending_parse_dlq.append((new_line_no, raw_line, f"parse_error: {exc}"))

                if not batch_rows:
                    # Still advance cursor past skipped headers/parse-error lines
                    if new_offset != cur["byte_offset"] or new_line_no != cur["line_no"]:
                        for ln, rl, reason in pending_parse_dlq:
                            self._append_dlq(relpath, ln, rl, reason)
                            dlq_count += 1
                        cur = {"inode": inode, "byte_offset": new_offset, "line_no": new_line_no}
                        self._cursors[relpath] = cur
                        self._save_cursors()
                    break

                res = self.transport.post_batch(endpoint, {"rows": batch_rows}, timeout_s=self.timeout_s)
                if not res.accepted:
                    self._consecutive_failures += 1
                    return -1, dlq_count

                self._consecutive_failures = 0
                for ln, rl, reason in pending_parse_dlq:
                    self._append_dlq(relpath, ln, rl, reason)
                    dlq_count += 1
                if res.rejected:
                    for rej in res.rejected:
                        idx = int(rej.get("index", -1))
                        reason = str(rej.get("reason", "server_rejected"))
                        if 0 <= idx < len(batch_meta):
                            ln, rl = batch_meta[idx]
                            self._append_dlq(relpath, ln, rl, reason)
                            dlq_count += 1

                shipped += res.inserted + res.skipped
                cur = {"inode": inode, "byte_offset": new_offset, "line_no": new_line_no}
                self._cursors[relpath] = cur
                self._save_cursors()

        return shipped, dlq_count

    def poll_once(self) -> Dict[str, int]:
        """Scan log_root for runs.csv and events.jsonl files and ship pending records."""
        total_shipped = 0
        total_dlq = 0
        if not self.log_root.exists():
            return {"shipped": 0, "dlq": 0, "failed": 0}

        for csv_path in sorted(self.log_root.rglob("runs.csv")):
            s, d = self._ship_file(csv_path, "/api/ingest/runs", parse_runs_csv_line, skip_header=True)
            total_dlq += d
            if s < 0:
                return {"shipped": total_shipped, "dlq": total_dlq, "failed": 1}
            total_shipped += s

        for jsonl_path in sorted(self.log_root.rglob("events.jsonl")):
            s, d = self._ship_file(jsonl_path, "/api/ingest/events", parse_events_jsonl_line, skip_header=False)
            total_dlq += d
            if s < 0:
                return {"shipped": total_shipped, "dlq": total_dlq, "failed": 1}
            total_shipped += s

        return {"shipped": total_shipped, "dlq": total_dlq, "failed": 0}
