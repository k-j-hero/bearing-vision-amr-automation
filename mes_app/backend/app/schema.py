"""PostgreSQL 16 DDL matching docs/03 §5.3 & docs/08 DB-01~03."""

from __future__ import annotations

SCHEMA_STATEMENTS = (
    """
    CREATE TABLE IF NOT EXISTS work_orders (
        id               BIGSERIAL PRIMARY KEY,
        run_id           TEXT NOT NULL UNIQUE,
        target_part_type TEXT NOT NULL DEFAULT '608ZZ',
        tray_capacity    INT  NOT NULL DEFAULT 6 CHECK (tray_capacity BETWEEN 1 AND 6),
        exp_tag          TEXT NOT NULL,
        jig_ver          TEXT NOT NULL,
        status           TEXT NOT NULL DEFAULT 'ACTIVE' CHECK (status IN ('ACTIVE','COMPLETED','ABORTED')),
        created_at       TIMESTAMPTZ NOT NULL DEFAULT NOW()
    );
    """,
    """
    CREATE UNIQUE INDEX IF NOT EXISTS idx_work_orders_single_active
        ON work_orders (status) WHERE status = 'ACTIVE';
    """,
    """
    CREATE TABLE IF NOT EXISTS runs (
        id                BIGSERIAL PRIMARY KEY,
        source_line_hash  TEXT NOT NULL UNIQUE,
        run_id            TEXT NOT NULL,
        exp_tag           TEXT NOT NULL,
        jig_ver           TEXT NOT NULL,
        mode              TEXT NOT NULL CHECK (mode IN ('sim','real','mock')),
        record_type       TEXT NOT NULL CHECK (record_type IN ('CYCLE','BATCH')),
        part_type         TEXT NOT NULL,
        verdict           TEXT NOT NULL CHECK (verdict IN ('OK','NG')),
        total_ms          INT,
        handover_wait_ms  INT,
        recovery_ms       INT,
        place_err_mm      DOUBLE PRECISION,
        dock_pos_err_mm   DOUBLE PRECISION,
        dock_yaw_err_deg  DOUBLE PRECISION,
        fail_code         TEXT NOT NULL CHECK (fail_code IN ('NONE','VIS_GLARE_FAIL','JIG_GRASP_FAIL','CAL_MARKER_MISS','DOCK_TOL_EXCEED','COM_TIMEOUT')),
        recorded_at       TIMESTAMPTZ NOT NULL
    );
    """,
    "CREATE INDEX IF NOT EXISTS idx_runs_exp_jig ON runs (exp_tag, jig_ver, record_type);",
    "CREATE INDEX IF NOT EXISTS idx_runs_fail_time ON runs (fail_code, recorded_at DESC);",
    "CREATE INDEX IF NOT EXISTS idx_runs_run_time ON runs (run_id, recorded_at DESC);",
    """
    CREATE TABLE IF NOT EXISTS events (
        id                BIGSERIAL,
        source_line_hash  TEXT NOT NULL,
        recorded_at       TIMESTAMPTZ NOT NULL,
        run_id            TEXT NOT NULL,
        exp_tag           TEXT NOT NULL,
        jig_ver           TEXT NOT NULL,
        mode              TEXT NOT NULL,
        state             TEXT NOT NULL,
        event             TEXT NOT NULL,
        step_ms           INT,
        fail_code         TEXT NOT NULL,
        meta              JSONB NOT NULL DEFAULT '{}'::jsonb,
        PRIMARY KEY (id, recorded_at),
        UNIQUE (source_line_hash, recorded_at)
    ) PARTITION BY RANGE (recorded_at);
    """,
    """
    CREATE TABLE IF NOT EXISTS events_2026_12 PARTITION OF events
        FOR VALUES FROM ('2026-12-01T00:00:00+09:00') TO ('2027-01-01T00:00:00+09:00');
    """,
    """
    CREATE TABLE IF NOT EXISTS events_2027_01 PARTITION OF events
        FOR VALUES FROM ('2027-01-01T00:00:00+09:00') TO ('2027-02-01T00:00:00+09:00');
    """,
    """
    CREATE TABLE IF NOT EXISTS events_default PARTITION OF events DEFAULT;
    """,
    "CREATE INDEX IF NOT EXISTS idx_events_run_time ON events (run_id, recorded_at DESC);",
    "CREATE INDEX IF NOT EXISTS idx_events_meta_gin ON events USING GIN (meta);",
    """
    CREATE TABLE IF NOT EXISTS incident_resolutions (
        id                BIGSERIAL PRIMARY KEY,
        run_id            TEXT NOT NULL,
        fail_code         TEXT NOT NULL CHECK (fail_code IN ('NONE','VIS_GLARE_FAIL','JIG_GRASP_FAIL','CAL_MARKER_MISS','DOCK_TOL_EXCEED','COM_TIMEOUT')),
        action_category   TEXT NOT NULL DEFAULT 'OTHER',
        root_cause        TEXT NOT NULL DEFAULT '',
        operator_note     TEXT NOT NULL DEFAULT '',
        sop_update_needed BOOLEAN NOT NULL DEFAULT FALSE,
        sop_draft         TEXT NOT NULL DEFAULT '',
        recovery_ms       INT NOT NULL DEFAULT 0,
        created_at        TIMESTAMPTZ NOT NULL DEFAULT NOW()
    );
    """,
    "CREATE INDEX IF NOT EXISTS idx_resolutions_fail_time ON incident_resolutions (fail_code, created_at DESC);",
)
