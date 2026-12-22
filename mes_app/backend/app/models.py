"""Pydantic request/response schemas and per-row ingest validation."""

from __future__ import annotations

from datetime import datetime
from typing import Any, Dict, List, Optional

from pydantic import BaseModel, Field, field_validator, model_validator

from .config import FAIL_CODES, VALID_MODES, VALID_ORDER_STATUSES, VALID_RECORD_TYPES, VALID_VERDICTS


class WorkOrderCreate(BaseModel):
    run_id: str = Field(min_length=1, max_length=128)
    target_part_type: str = Field(default="608ZZ", min_length=1, max_length=32)
    tray_capacity: int = Field(default=6, ge=1, le=6)
    exp_tag: str = Field(default="dev_test", min_length=1, max_length=64)
    jig_ver: str = Field(default="v0_raw", min_length=1, max_length=64)


class WorkOrderStatusPatch(BaseModel):
    status: str

    @field_validator("status")
    @classmethod
    def _validate_status(cls, v: str) -> str:
        s = v.upper().strip()
        if s not in ("COMPLETED", "ABORTED"):
            raise ValueError("status must be COMPLETED or ABORTED")
        return s


class OperatorCommandRequest(BaseModel):
    command: str = Field(min_length=1, max_length=32)
    target_fsm: str = Field(default="ALL", min_length=1, max_length=16)
    operator_note: str = Field(default="", max_length=256)
    fail_code: Optional[str] = None
    action_category: str = Field(default="", max_length=32)
    root_cause: str = Field(default="", max_length=256)
    sop_update_needed: bool = False
    sop_draft: str = Field(default="", max_length=500)


class RunIngestRow(BaseModel):
    source_line_hash: str = Field(min_length=16, max_length=128)
    run_id: str = Field(min_length=1)
    exp_tag: str = Field(min_length=1)
    jig_ver: str = Field(min_length=1)
    mode: str
    record_type: str
    part_type: str = Field(min_length=1)
    verdict: str
    total_ms: int = Field(ge=0)
    handover_wait_ms: Optional[int] = Field(default=None, ge=0)
    recovery_ms: int = Field(default=0, ge=0)
    place_err_mm: Optional[float] = None
    dock_pos_err_mm: Optional[float] = None
    dock_yaw_err_deg: Optional[float] = None
    fail_code: str
    recorded_at: datetime

    @field_validator("mode")
    @classmethod
    def _check_mode(cls, v: str) -> str:
        if v not in VALID_MODES:
            raise ValueError(f"Invalid mode: {v}")
        return v

    @field_validator("record_type")
    @classmethod
    def _check_record_type(cls, v: str) -> str:
        if v not in VALID_RECORD_TYPES:
            raise ValueError(f"Invalid record_type: {v}")
        return v

    @field_validator("verdict")
    @classmethod
    def _check_verdict(cls, v: str) -> str:
        if v not in VALID_VERDICTS:
            raise ValueError(f"Invalid verdict: {v}")
        return v

    @field_validator("fail_code")
    @classmethod
    def _check_fail_code(cls, v: str) -> str:
        if v not in FAIL_CODES:
            raise ValueError(f"Invalid fail_code: {v}")
        return v

    @model_validator(mode="after")
    def _check_record_type_nulls(self) -> "RunIngestRow":
        # Enforce docs/03 §3.1: inapplicable columns must stay null to avoid corrupting KPIs/exports
        if self.record_type == "CYCLE":
            if self.dock_pos_err_mm is not None or self.dock_yaw_err_deg is not None:
                raise ValueError("CYCLE row must have null dock_pos_err_mm and dock_yaw_err_deg")
        elif self.record_type == "BATCH":
            if self.handover_wait_ms is not None or self.place_err_mm is not None:
                raise ValueError("BATCH row must have null handover_wait_ms and place_err_mm")
        return self


class EventIngestRow(BaseModel):
    source_line_hash: str = Field(min_length=16, max_length=128)
    recorded_at: datetime
    run_id: str = Field(min_length=1)
    exp_tag: str = Field(min_length=1)
    jig_ver: str = Field(min_length=1)
    mode: str
    state: str = Field(min_length=1)
    event: str = Field(min_length=1)
    step_ms: int = Field(default=0, ge=0)
    fail_code: str
    meta: Dict[str, Any] = Field(default_factory=dict)

    @field_validator("mode")
    @classmethod
    def _check_mode(cls, v: str) -> str:
        if v not in VALID_MODES:
            raise ValueError(f"Invalid mode: {v}")
        return v

    @field_validator("fail_code")
    @classmethod
    def _check_fail_code(cls, v: str) -> str:
        if v not in FAIL_CODES:
            raise ValueError(f"Invalid fail_code: {v}")
        return v

    @model_validator(mode="after")
    def _check_record_type_nulls(self) -> "RunIngestRow":
        # Enforce docs/03 §3.1: inapplicable columns must stay null to avoid corrupting KPIs/exports
        if self.record_type == "CYCLE":
            if self.dock_pos_err_mm is not None or self.dock_yaw_err_deg is not None:
                raise ValueError("CYCLE row must have null dock_pos_err_mm and dock_yaw_err_deg")
        elif self.record_type == "BATCH":
            if self.handover_wait_ms is not None or self.place_err_mm is not None:
                raise ValueError("BATCH row must have null handover_wait_ms and place_err_mm")
        return self


class DiagnoseRequest(BaseModel):
    run_id: Optional[str] = None
    fail_code: str = "NONE"
    window_events: int = Field(default=15, ge=1, le=50)

    @field_validator("fail_code")
    @classmethod
    def _check_fail(cls, v: str) -> str:
        if v not in FAIL_CODES:
            raise ValueError(f"Invalid fail_code: {v}")
        return v


class AgentQueryRequest(BaseModel):
    question: str = Field(min_length=1, max_length=500)
    run_id: Optional[str] = None


class AgentReportRequest(BaseModel):
    baseline_exp_tag: str = Field(min_length=1)
    baseline_jig_ver: Optional[str] = None
    target_exp_tag: Optional[str] = None
    target_jig_ver: Optional[str] = None


class HealthBriefRequest(BaseModel):
    exp_tag: Optional[str] = None
    recent_batches: int = Field(default=12, ge=2, le=30)


class ResolutionCreateRequest(BaseModel):
    run_id: str = Field(min_length=1, max_length=128)
    fail_code: str
    action_category: str = Field(default="OTHER", max_length=32)
    root_cause: str = Field(default="", max_length=256)
    operator_note: str = Field(default="", max_length=500)
    sop_update_needed: bool = False
    sop_draft: str = Field(default="", max_length=500)
    recovery_ms: int = Field(default=0, ge=0)

    @field_validator("fail_code")
    @classmethod
    def _check_res_fail(cls, v: str) -> str:
        if v not in FAIL_CODES:
            raise ValueError(f"Invalid fail_code: {v}")
        return v


def extract_ingest_rows(body: Dict[str, Any]) -> List[Any]:
    """Accept both docs/08 ('items') and log_shipper.py ('rows') batch keys."""
    if "items" in body and isinstance(body["items"], list):
        return body["items"]
    if "rows" in body and isinstance(body["rows"], list):
        return body["rows"]
    raise ValueError("Request body must contain an 'items' or 'rows' list")


def normalize_hash_key(raw: Dict[str, Any], alt_key: str) -> Dict[str, Any]:
    normalized = dict(raw)
    if "source_line_hash" not in normalized and alt_key in normalized:
        normalized["source_line_hash"] = normalized[alt_key]
    return normalized
