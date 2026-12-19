"""Settings and frozen schema constants for the Lightweight MES Backend."""

from __future__ import annotations

from pathlib import Path
from pydantic_settings import BaseSettings, SettingsConfigDict

_MES_ROOT = Path(__file__).resolve().parents[2]
_ENV_FILE = _MES_ROOT / ".env"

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
VALID_ORDER_STATUSES = frozenset({"ACTIVE", "COMPLETED", "ABORTED"})


class Settings(BaseSettings):
    """Runtime configuration loaded from environment / mes_app/.env."""

    model_config = SettingsConfigDict(
        env_file=str(_ENV_FILE) if _ENV_FILE.is_file() else None,
        env_file_encoding="utf-8",
        extra="ignore",
    )

    database_url: str = "postgresql+asyncpg://bearing:bearing_dev_pw@127.0.0.1:5432/bearing_mes"
    rpi_bridge_url: str = "http://127.0.0.1:8081"
    ot_bridge_token: str = ""

    gms_api_key: str = ""
    gms_base_url: str = "https://gms.ssafy.io/gmsapi/api.openai.com/v1"
    gms_gemini_base_url: str = "https://gms.ssafy.io/gmsapi/generativelanguage.googleapis.com/v1beta"
    llm_model_track_a: str = "gemini-2.5-flash-lite"
    llm_model_track_b: str = "gemini-3.1-flash-lite"
    agent_timeout_ms: int = 5000
    agent_rate_limit_per_min: int = 20

    frontend_dist_dir: str = str(_MES_ROOT / "frontend" / "dist")
