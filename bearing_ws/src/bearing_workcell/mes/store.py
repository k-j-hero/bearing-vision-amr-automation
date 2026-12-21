"""PostgreSQL read models and the completed-log import CLI."""

import argparse
import csv
import json
import os
from pathlib import Path

import psycopg
from psycopg.rows import dict_row

from .importer import import_snapshot


class SourceMissing(Exception):
    pass


class RevisionChanged(Exception):
    pass


class DatabaseNotConfigured(Exception):
    pass


def connect():
    dsn = os.environ.get("MES_DATABASE_URL") or os.environ.get("DATABASE_URL")
    if not dsn:
        raise DatabaseNotConfigured("Set MES_DATABASE_URL for the PostgreSQL log database.")
    return psycopg.connect(dsn, row_factory=dict_row, autocommit=True, connect_timeout=4)


def source_revision(conn, source):
    row = conn.execute(
        "SELECT revision FROM workcell_mes.sources WHERE source=%s", (source,),
    ).fetchone()
    if row is None:
        raise SourceMissing(source)
    return row["revision"]


def source_list():
    with connect() as conn:
        return conn.execute("SELECT source, revision FROM workcell_mes.sources ORDER BY source").fetchall()


def get_revision(source):
    with connect() as conn:
        return source_revision(conn, source)


def scope_conditions(scope):
    conditions = []
    params = []
    for field in ("source", "mode", "exp_tag", "run_id"):
        value = scope.get(field)
        if value is not None:
            conditions.append(f"{field} = %s")
            params.append(value)
    return " AND ".join(conditions), params


def overview(scope, expected_revision=None):
    with connect() as conn, conn.transaction():
        conn.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ READ ONLY")
        revision = source_revision(conn, scope["source"])
        if expected_revision is not None and revision != expected_revision:
            raise RevisionChanged()
        where, params = scope_conditions(scope)
        run_ref = "(array_agg('runs.csv:L' || line_no || ' (' || run_id || ')' ORDER BY line_no))[1:3]"
        event_ref = "'events.jsonl:L' || line_no || ' (' || run_id || ')'"
        runs = conn.execute(
            f"""SELECT record_type, count(*) AS samples, count(total_ms) AS timed_samples,
                round(avg(total_ms), 3)::double precision AS mean_total_ms, {run_ref} AS refs
                FROM workcell_mes.run_records WHERE {where}
                GROUP BY record_type ORDER BY record_type""", params,
        ).fetchall()
        failures = conn.execute(
            f"""SELECT fail_code, count(*) AS samples, {run_ref} AS refs
                FROM workcell_mes.run_records WHERE {where} AND fail_code <> 'NONE'
                GROUP BY fail_code ORDER BY samples DESC, fail_code""", params,
        ).fetchall()
        quality = conn.execute(
            f"""SELECT verdict, count(*) AS samples, {run_ref} AS refs
                FROM workcell_mes.run_records WHERE {where}
                  AND record_type = 'CYCLE' AND verdict IN ('OK', 'NG')
                GROUP BY verdict ORDER BY verdict""", params,
        ).fetchall()
        stages = conn.execute(
            f"""WITH observed AS (
                    SELECT *, event ~ '_(DONE|COMPLETED|SUCCESS)$' AS is_completion,
                           {event_ref} AS ref
                    FROM workcell_mes.events WHERE {where}
                )
                SELECT state, event, count(*) AS samples, count(step_ms) AS timed_samples,
                    round(avg(step_ms), 3)::double precision AS mean_step_ms,
                    count(*) FILTER (WHERE fail_code <> 'NONE') AS failed_samples,
                    count(*) FILTER (WHERE is_completion AND fail_code = 'NONE') AS completed_samples,
                    count(queue_wait_ms) FILTER (WHERE is_completion) AS wait_samples,
                    count(*) FILTER (WHERE is_completion AND queue_wait_ms > 0) AS positive_wait_samples,
                    round((avg(queue_wait_ms) FILTER (WHERE is_completion))::numeric, 3)
                        ::double precision AS mean_queue_wait_ms,
                    (array_agg(ref ORDER BY line_no))[1:3] AS refs,
                    coalesce((array_agg(ref ORDER BY line_no) FILTER (
                        WHERE is_completion AND queue_wait_ms IS NOT NULL))[1:3], '{{}}') AS wait_refs,
                    coalesce((array_agg(ref ORDER BY line_no) FILTER (
                        WHERE is_completion AND queue_wait_ms > 0))[1:3], '{{}}') AS positive_wait_refs
                FROM observed GROUP BY state, event
                ORDER BY mean_step_ms DESC NULLS LAST, state, event""", params,
        ).fetchall()
        mode_tags = conn.execute(
            f"""SELECT mode, exp_tag FROM workcell_mes.run_records WHERE {where}
                UNION SELECT mode, exp_tag FROM workcell_mes.events WHERE {where}
                ORDER BY mode, exp_tag""", params + params,
        ).fetchall()
    return {
        "source": scope["source"], "revision": revision, "scope": scope,
        "run_counts": runs, "failure_counts": failures, "quality_counts": quality,
        "stages": stages, "mode_tags": mode_tags, "record_count": sum(r["samples"] for r in runs),
        "event_count": sum(s["samples"] for s in stages),
    }


def main():
    parser = argparse.ArgumentParser(description="Import the team's finished log snapshot into PostgreSQL.")
    commands = parser.add_subparsers(dest="command", required=True)
    ingest = commands.add_parser("import", help="atomically load or replace one named source")
    ingest.add_argument("--source", required=True)
    ingest.add_argument("--runs", type=Path, required=True)
    ingest.add_argument("--events", type=Path, required=True)
    args = parser.parse_args()
    try:
        with connect() as conn:
            report = import_snapshot(conn, args.source, args.runs, args.events)
    except (ValueError, OSError, csv.Error, psycopg.Error, DatabaseNotConfigured) as exc:
        parser.exit(1, f"Import failed: {exc}\n")
    print(json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
    main()
