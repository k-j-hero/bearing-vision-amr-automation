"""DB-independent in-memory telemetry cache and SSE broadcaster (API-08, API-09, API-09a)."""

from __future__ import annotations

import asyncio
import json
import time
from collections import deque
from datetime import datetime, timezone
from typing import Any, AsyncIterator, Deque, Dict, List, Optional, Set


def _iso_now() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="milliseconds")


def _format_sse(event: str, data: Dict[str, Any], event_id: Optional[int] = None, retry_ms: Optional[int] = None) -> str:
    lines = []
    if retry_ms is not None:
        lines.append(f"retry: {retry_ms}")
    if event_id is not None:
        lines.append(f"id: {event_id}")
    lines.append(f"event: {event}")
    lines.append(f"data: {json.dumps(data, ensure_ascii=False)}")
    return "\n".join(lines) + "\n\n"


class TelemetryHub:
    """Stores latest OT state snapshot and fans out SSE updates without blocking on PostgreSQL."""

    def __init__(self, ot_stale_after_s: float = 5.0, queue_size: int = 50) -> None:
        self._ot_stale_after_s = ot_stale_after_s
        self._queue_size = queue_size
        self._latest_snapshot: Optional[Dict[str, Any]] = None
        self._recent_snapshots: Deque[Dict[str, Any]] = deque(maxlen=30)
        self._last_telemetry_mono: Optional[float] = None
        self._last_fail_seq: int = 0
        self._event_seq: int = 0
        self._subscribers: Set[asyncio.Queue[str]] = set()

    @property
    def last_telemetry_age_ms(self) -> Optional[int]:
        if self._last_telemetry_mono is None:
            return None
        return max(0, int(round((time.monotonic() - self._last_telemetry_mono) * 1000.0)))

    @property
    def ot_online(self) -> bool:
        age_ms = self.last_telemetry_age_ms
        return age_ms is not None and age_ms <= int(self._ot_stale_after_s * 1000)

    def _broadcast(self, frame: str) -> None:
        stale: list[asyncio.Queue[str]] = []
        for q in self._subscribers:
            if q.full():
                try:
                    q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            try:
                q.put_nowait(frame)
            except asyncio.QueueFull:
                stale.append(q)
        for q in stale:
            self._subscribers.discard(q)

    def publish_snapshot(self, snapshot: Dict[str, Any]) -> None:
        self._latest_snapshot = dict(snapshot)
        self._recent_snapshots.append(dict(snapshot))
        self._last_telemetry_mono = time.monotonic()
        self._event_seq += 1
        self._broadcast(_format_sse("state_snapshot", self._latest_snapshot, event_id=self._event_seq))

        fail_seq = int(snapshot.get("fail_event_seq", 0) or 0)
        fail_code = str(snapshot.get("last_fail_code", "NONE") or "NONE")
        if fail_seq > self._last_fail_seq:
            self._last_fail_seq = fail_seq
            if fail_code != "NONE":
                self._event_seq += 1
                alert = {
                    "fail_event_seq": fail_seq,
                    "run_id": snapshot.get("run_id"),
                    "fail_code": fail_code,
                    "state": snapshot.get("cell_state"),
                    "timestamp": snapshot.get("timestamp") or _iso_now(),
                }
                self._broadcast(_format_sse("alert_fail_code", alert, event_id=self._event_seq))

    def publish_db_updated(self, kind: str, inserted: int) -> None:
        if inserted <= 0:
            return
        self._event_seq += 1
        self._broadcast(
            _format_sse(
                "db_updated",
                {"kind": kind, "inserted": inserted, "ts": _iso_now()},
                event_id=self._event_seq,
            )
        )

    def current_status(self) -> Dict[str, Any]:
        return {
            "ot_online": self.ot_online,
            "ot_last_telemetry_age_ms": self.last_telemetry_age_ms,
            "snapshot": self._latest_snapshot,
        }

    def recent_snapshots(self, limit: int = 15) -> List[Dict[str, Any]]:
        if limit <= 0:
            return []
        return list(self._recent_snapshots)[-limit:]

    async def stream(self, heartbeat_s: float = 15.0) -> AsyncIterator[str]:
        queue: asyncio.Queue[str] = asyncio.Queue(maxsize=self._queue_size)
        self._subscribers.add(queue)
        try:
            if self._latest_snapshot is not None:
                yield _format_sse(
                    "state_snapshot",
                    self._latest_snapshot,
                    event_id=self._event_seq,
                    retry_ms=3000,
                )
            else:
                yield _format_sse(
                    "heartbeat",
                    {"ts": _iso_now(), "ot_online": self.ot_online},
                    retry_ms=3000,
                )

            while True:
                try:
                    frame = await asyncio.wait_for(queue.get(), timeout=heartbeat_s)
                    yield frame
                except asyncio.TimeoutError:
                    yield _format_sse("heartbeat", {"ts": _iso_now(), "ot_online": self.ot_online})
        finally:
            self._subscribers.discard(queue)
