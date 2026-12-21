"""Validate the team's two completed log files and replace one snapshot atomically."""

import csv
import hashlib
import io
import json
import math
import re
from datetime import datetime
from pathlib import Path

from psycopg.types.json import Jsonb


SOURCE_PATTERN = r"^[A-Za-z0-9][A-Za-z0-9._-]{0,79}$"
RUN_FIELDS = (
    "run_id", "exp_tag", "jig_ver", "mode", "record_type", "part_type", "verdict",
    "total_ms", "handover_wait_ms", "recovery_ms", "place_err_mm", "dock_pos_err_mm",
    "dock_yaw_err_deg", "fail_code", "timestamp",
)
FAIL_CODES = {
    "NONE", "VIS_GLARE_FAIL", "JIG_GRASP_FAIL", "CAL_MARKER_MISS",
    "DOCK_TOL_EXCEED", "COM_TIMEOUT",
}

SCHEMA = """
CREATE SCHEMA IF NOT EXISTS workcell_mes;
CREATE TABLE IF NOT EXISTS workcell_mes.sources (
    source text PRIMARY KEY, revision text NOT NULL
);
CREATE TABLE IF NOT EXISTS workcell_mes.run_records (
    source text REFERENCES workcell_mes.sources, line_no bigint NOT NULL,
    run_id text NOT NULL, exp_tag text NOT NULL, jig_ver text NOT NULL, mode text NOT NULL,
    record_type text NOT NULL, part_type text, verdict text,
    total_ms bigint, handover_wait_ms bigint, recovery_ms bigint,
    place_err_mm double precision, dock_pos_err_mm double precision,
    dock_yaw_err_deg double precision, fail_code text NOT NULL, timestamp timestamptz NOT NULL,
    PRIMARY KEY (source, line_no)
);
CREATE TABLE IF NOT EXISTS workcell_mes.events (
    source text REFERENCES workcell_mes.sources, line_no bigint NOT NULL,
    run_id text NOT NULL, exp_tag text NOT NULL, jig_ver text NOT NULL, mode text NOT NULL,
    state text NOT NULL, event text NOT NULL, step_ms bigint, fail_code text NOT NULL,
    timestamp timestamptz NOT NULL, meta jsonb NOT NULL, queue_wait_ms double precision,
    PRIMARY KEY (source, line_no)
);
CREATE INDEX IF NOT EXISTS run_scope ON workcell_mes.run_records (source, mode, exp_tag, run_id);
CREATE INDEX IF NOT EXISTS event_scope ON workcell_mes.events (source, mode, exp_tag, run_id);
"""


def text_value(value, field):
    if not isinstance(value, str) or not value.strip() or "\x00" in value:
        raise ValueError(f"{field} must be a nonempty string")
    return value.strip()


def enum_value(value, field, allowed):
    if value not in allowed:
        raise ValueError(f"invalid {field}: {value!r}")
    return value


def time_value(value):
    stamp = datetime.fromisoformat(text_value(value, "timestamp").replace("Z", "+00:00"))
    if stamp.utcoffset() is None:
        raise ValueError("timestamp must include an explicit UTC offset")
    return stamp


def number(value, field, *, duration=False):
    if value is None or value == "":
        return None
    if isinstance(value, bool):
        raise ValueError(f"{field} must be numeric")
    if duration:
        if not re.fullmatch(r"[0-9]+", str(value)):
            raise ValueError(f"{field} must be a nonnegative integer in ms")
        return int(value)
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{field} must be a finite number")
    return result


def tags(row):
    return (
        text_value(row["run_id"], "run_id"), text_value(row["exp_tag"], "exp_tag"),
        text_value(row["jig_ver"], "jig_ver"), enum_value(row["mode"], "mode", ("sim", "real")),
    )


def run_rows(source, content):
    reader = csv.DictReader(io.StringIO(content.decode("utf-8-sig"), newline=""), strict=True)
    if tuple(reader.fieldnames or ()) != RUN_FIELDS:
        raise ValueError("runs.csv header must match the 15 ordered columns of docs/03")
    for row in reader:
        try:
            if None in row or None in row.values():
                raise ValueError("unexpected number of columns")
            yield (
                source, reader.line_num, *tags(row),
                enum_value(row["record_type"], "record_type", ("CYCLE", "BATCH")),
                row["part_type"] or None, row["verdict"] or None,
                *(number(row[key], key, duration=True) for key in RUN_FIELDS[7:10]),
                *(number(row[key], key) for key in RUN_FIELDS[10:13]),
                enum_value(row["fail_code"], "fail_code", FAIL_CODES), time_value(row["timestamp"]),
            )
        except (TypeError, ValueError, KeyError) as exc:
            raise ValueError(f"runs.csv:L{reader.line_num}: {exc}") from exc


def event_rows(source, content):
    for line_no, line in enumerate(io.StringIO(content.decode("utf-8-sig")), start=1):
        if not line.strip():
            continue
        try:
            row = json.loads(line)
            if not isinstance(row, dict) or not isinstance(row.get("meta", {}), dict):
                raise ValueError("expected an event object with object-valued meta")
            meta = row.get("meta", {})
            json.dumps(meta, allow_nan=False)
            wait = meta.get("queue_wait_ms")
            if wait is not None:
                if type(wait) not in (int, float) or not math.isfinite(wait) or wait < 0:
                    raise ValueError("meta.queue_wait_ms must be a nonnegative finite number")
            yield (
                source, line_no, *tags(row), text_value(row["state"], "state"),
                text_value(row["event"], "event"), number(row.get("step_ms"), "step_ms", duration=True),
                enum_value(row["fail_code"], "fail_code", FAIL_CODES), time_value(row["timestamp"]),
                Jsonb(meta), wait,
            )
        except (TypeError, ValueError, KeyError) as exc:
            raise ValueError(f"events.jsonl:L{line_no}: {exc}") from exc


def copy_rows(conn, sql, rows):
    count = 0
    with conn.cursor() as cursor, cursor.copy(sql) as copy:
        for row in rows:
            copy.write_row(row)
            count += 1
    return count


def import_snapshot(conn, source: str, runs_path: Path, events_path: Path):
    if not re.fullmatch(SOURCE_PATTERN, source):
        raise ValueError("source must be a 1–80 character identifier")
    # Byte copies make the revision match exactly what gets parsed. Supply closed log pairs.
    runs = runs_path.read_bytes()
    events = events_path.read_bytes()
    digest = hashlib.sha256()
    for content in (runs, events):
        digest.update(len(content).to_bytes(8, "big"))
        digest.update(content)
    revision = digest.hexdigest()
    with conn.transaction():
        # Separate bootstrap from import so concurrent writers only serialize per source.
        conn.execute("SELECT pg_advisory_xact_lock(77912381)")
        conn.execute(SCHEMA)
    with conn.transaction():
        inserted = conn.execute(
            "INSERT INTO workcell_mes.sources VALUES (%s, %s) ON CONFLICT DO NOTHING RETURNING source",
            (source, revision),
        ).fetchone()
        current = conn.execute(
            "SELECT revision FROM workcell_mes.sources WHERE source=%s FOR UPDATE", (source,),
        ).fetchone()
        if not inserted and current["revision"] == revision:
            return {"source": source, "revision": revision, "status": "unchanged"}
        conn.execute("DELETE FROM workcell_mes.run_records WHERE source=%s", (source,))
        conn.execute("DELETE FROM workcell_mes.events WHERE source=%s", (source,))
        record_count = copy_rows(
            conn, "COPY workcell_mes.run_records FROM STDIN", run_rows(source, runs),
        )
        event_count = copy_rows(conn, "COPY workcell_mes.events FROM STDIN", event_rows(source, events))
        conn.execute("UPDATE workcell_mes.sources SET revision=%s WHERE source=%s", (revision, source))
    return {
        "source": source, "revision": revision, "status": "imported",
        "record_count": record_count, "event_count": event_count,
    }
