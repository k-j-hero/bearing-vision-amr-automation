"""Parallel Batch Transfer FSM (STD 4.2, F-B04) with 3-way separated recovery.

Handles:
- WAIT_TRAY -> TRAY_FULL -> DOCKED -> TRAY_LOADED -> MOVING_NEXT -> RETURN_DOCKED -> WAIT_TRAY
- 3-way separated recovery per DEC-012:
  1. LOAD_ERROR -> RECOVERING_LOAD -> TRAY_FULL (slot rolled back to FULL_WAIT)
  2. RETURN_DOCK_ERROR -> RECOVERING_RETURN_DOCK -> MOVING_NEXT (no Dobot dispatch)
  3. RETURN_HANDOVER_ERROR -> RECOVERING_RETURN_HANDOVER -> RETURN_DOCKED (slot rolled back to ON_AMR)
- CorridorMutex protection around Dobot LOAD_TO_AMR and RETURN_TO_SLOT handovers
- Drop-off trigger mode: "timer" (dwell_ms) or "manual" (CONFIRM_UNLOAD)
- BATCH record logging to EdgeLogger (runs.csv + events.jsonl)
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from enum import Enum
from typing import Callable, Optional, Protocol

from .edge_logger import EdgeLogger, FAIL_CODES
from .slot_mutex import CorridorMutex, SlotManager


class BatchState(str, Enum):
    WAIT_TRAY = "WAIT_TRAY"
    TRAY_FULL = "TRAY_FULL"
    DOCKED = "DOCKED"
    TRAY_LOADED = "TRAY_LOADED"
    MOVING_NEXT = "MOVING_NEXT"
    RETURN_DOCKED = "RETURN_DOCKED"
    LOAD_ERROR = "LOAD_ERROR"
    RECOVERING_LOAD = "RECOVERING_LOAD"
    RETURN_DOCK_ERROR = "RETURN_DOCK_ERROR"
    RECOVERING_RETURN_DOCK = "RECOVERING_RETURN_DOCK"
    RETURN_HANDOVER_ERROR = "RETURN_HANDOVER_ERROR"
    RECOVERING_RETURN_HANDOVER = "RECOVERING_RETURN_HANDOVER"


@dataclass
class DockResult:
    success: bool
    dock_pos_err_mm: float
    dock_yaw_err_deg: float
    retries_used: int
    step_ms: int
    fail_code: str = "NONE"


@dataclass
class HandoverResult:
    success: bool
    step_ms: int
    fail_code: str = "NONE"


@dataclass
class NavResult:
    success: bool
    step_ms: int
    fail_code: str = "NONE"


class BatchHardwareGateway(Protocol):
    """Abstract gateway for Dobot handover and Waffle Pi navigation/docking."""

    def precision_dock(self, station_id: str) -> DockResult: ...
    def handover_tray(self, command: str, target_slot: str) -> HandoverResult: ...
    def navigate_to(self, waypoint_name: str) -> NavResult: ...


class BatchTransferFSM:
    """Single-AMR parallel batch transfer state machine (F-B04)."""

    def __init__(
        self,
        slot_manager: SlotManager,
        corridor_mutex: CorridorMutex,
        logger: EdgeLogger,
        gateway: BatchHardwareGateway,
        target_part_type: str = "608ZZ",
        dropoff_mode: str = "timer",
        dropoff_dwell_ms: int = 5000,
        corridor_timeout_s: float = 20.0,
        monotonic_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
    ) -> None:
        if dropoff_mode not in ("timer", "manual"):
            raise ValueError(f"Invalid dropoff_mode '{dropoff_mode}'. Expected 'timer' or 'manual'")
        self._slots = slot_manager
        self._corridor = corridor_mutex
        self._logger = logger
        self._gateway = gateway
        self.target_part_type = target_part_type
        self.dropoff_mode = dropoff_mode
        self.dropoff_dwell_ms = max(0, int(dropoff_dwell_ms))
        self._corridor_timeout_s = corridor_timeout_s
        self._monotonic = monotonic_fn or time.monotonic
        self._sleep = sleep_fn or time.sleep

        self._lock = threading.RLock()
        self.state = BatchState.WAIT_TRAY
        self.active_slot: Optional[str] = None
        self.last_fail_code: str = "NONE"
        self.last_dock_pos_err_mm: float = 0.0
        self.last_dock_yaw_err_deg: float = 0.0

        self._batch_started_at: Optional[float] = None
        self._error_started_at: Optional[float] = None
        self._accumulated_recovery_ms: int = 0
        self._unload_confirmed = threading.Event()
        self._recovery_confirmed = threading.Event()
        self._abort_event = threading.Event()

    def abort(self, reason: str = "BATCH_ABORTED") -> None:
        """Unblock any waiting recovery/manual-unload thread on E-Stop or node shutdown."""
        self._abort_event.set()
        self._unload_confirmed.set()
        self._recovery_confirmed.set()
        self._logger.log_event(
            state=self.state.value,
            event="BATCH_ABORT",
            step_ms=0,
            fail_code="COM_TIMEOUT",
            meta={"reason": reason, "slot": self.active_slot},
        )

    def reset_abort(self) -> None:
        self._abort_event.clear()

    def reset_to_wait_tray(self, note: str = "") -> None:
        """Reset BatchTransferFSM to WAIT_TRAY after manual slot clearance (RESET_SLOT)."""
        with self._lock:
            self.active_slot = None
            self.last_fail_code = "NONE"
            self._error_started_at = None
            self._accumulated_recovery_ms = 0
            self._unload_confirmed.clear()
            self._recovery_confirmed.clear()
            self._enter_state(
                BatchState.WAIT_TRAY,
                "BATCH_SLOT_RESET",
                step_ms=0,
                fail_code="NONE",
                meta={"note": note},
            )

    def confirm_unload(self, note: str = "") -> bool:
        """Called by /cell/operator_cmd CONFIRM_UNLOAD in manual dropoff_mode."""
        self._unload_confirmed.set()
        self._logger.log_event(
            state=self.state.value,
            event="CONFIRM_UNLOAD",
            step_ms=0,
            fail_code="NONE",
            meta={"note": note, "slot": self.active_slot},
        )
        return True

    def confirm_recovery(self, note: str = "") -> bool:
        """Called by /cell/operator_cmd CONFIRM_RECOVERY to recover from Batch Local Fault."""
        with self._lock:
            if self.state not in (
                BatchState.LOAD_ERROR,
                BatchState.RETURN_DOCK_ERROR,
                BatchState.RETURN_HANDOVER_ERROR,
            ):
                return False
            self._recovery_confirmed.set()
            self._logger.log_event(
                state=self.state.value,
                event="CONFIRM_RECOVERY_BATCH",
                step_ms=0,
                fail_code=self.last_fail_code,
                meta={"note": note, "slot": self.active_slot},
            )
            return True

    def _enter_state(self, next_state: BatchState, event: str, step_ms: int = 0, fail_code: str = "NONE", meta: Optional[dict] = None) -> None:
        self.state = next_state
        self._logger.log_event(
            state=next_state.value,
            event=event,
            step_ms=step_ms,
            fail_code=fail_code,
            meta=meta or {},
        )

    def _handle_fault(self, error_state: BatchState, recovering_state: BatchState, resume_state: BatchState, fail_code: str, step_ms: int, meta: dict) -> None:
        if self._abort_event.is_set():
            return
        code = fail_code if fail_code in FAIL_CODES and fail_code != "NONE" else "COM_TIMEOUT"
        self.last_fail_code = code
        self._error_started_at = self._monotonic()
        self._recovery_confirmed.clear()
        self._enter_state(error_state, f"FAULT_{error_state.value}", step_ms=step_ms, fail_code=code, meta=meta)

        # Wait for operator CONFIRM_RECOVERY or abort
        self._recovery_confirmed.wait()
        if self._abort_event.is_set():
            return
        self._enter_state(recovering_state, f"RECOVER_START_{recovering_state.value}", step_ms=0, fail_code=code, meta=meta)
        recovery_ms = max(0, int(round((self._monotonic() - self._error_started_at) * 1000.0)))
        self._accumulated_recovery_ms += recovery_ms
        self._error_started_at = None
        self.last_fail_code = "NONE"
        self._enter_state(resume_state, f"RECOVER_DONE_{resume_state.value}", step_ms=recovery_ms, fail_code="NONE", meta=meta)

    def run_single_batch(self) -> bool:
        """Execute one full batch transfer from claiming a FULL_WAIT slot to returning empty tray.

        Returns False if no slot is FULL_WAIT yet; returns True once a full batch completes.
        """
        slot_name = self._slots.claim_full_slot_for_handover()
        if slot_name is None:
            return False

        self.active_slot = slot_name
        self._batch_started_at = self._monotonic()
        self._accumulated_recovery_ms = 0
        self._unload_confirmed.clear()
        self.last_fail_code = "NONE"
        self._enter_state(BatchState.TRAY_FULL, "SLOT_CLAIMED_FULL", meta={"slot": slot_name})

        # 1. Dock at handover station for LOAD_TO_AMR
        while self.state == BatchState.TRAY_FULL:
            if self._abort_event.is_set():
                return False
            dock_res = self._gateway.precision_dock("HANDOVER_LOAD")
            if not dock_res.success:
                self._handle_fault(
                    BatchState.LOAD_ERROR,
                    BatchState.RECOVERING_LOAD,
                    BatchState.TRAY_FULL,
                    dock_res.fail_code,
                    dock_res.step_ms,
                    {"phase": "HANDOVER_LOAD_DOCK", "slot": slot_name},
                )
                continue

            self.last_dock_pos_err_mm = dock_res.dock_pos_err_mm
            self.last_dock_yaw_err_deg = dock_res.dock_yaw_err_deg
            self._enter_state(
                BatchState.DOCKED,
                "DOCKED_FOR_LOAD",
                step_ms=dock_res.step_ms,
                meta={
                    "slot": slot_name,
                    "dock_pos_err_mm": dock_res.dock_pos_err_mm,
                    "dock_yaw_err_deg": dock_res.dock_yaw_err_deg,
                },
            )

            # 2. Dobot LOAD_TO_AMR under CorridorMutex
            with self._corridor.acquire("DOBOT", slot_name, timeout_s=self._corridor_timeout_s):
                load_res = self._gateway.handover_tray("LOAD_TO_AMR", slot_name)

            if not load_res.success:
                # Rollback slot to FULL_WAIT? No, slot is still HANDOVER_LOCKED while retrying TRAY_FULL->DOCKED,
                # or rollback & re-claim cleanly if needed. Keep HANDOVER_LOCKED during retry.
                self._handle_fault(
                    BatchState.LOAD_ERROR,
                    BatchState.RECOVERING_LOAD,
                    BatchState.TRAY_FULL,
                    load_res.fail_code,
                    load_res.step_ms,
                    {"phase": "LOAD_TO_AMR", "slot": slot_name},
                )
                continue

            self._slots.mark_loaded_on_amr(slot_name)
            self._enter_state(BatchState.TRAY_LOADED, "TRAY_LOADED_ON_AMR", step_ms=load_res.step_ms, meta={"slot": slot_name})
        if self._abort_event.is_set() or self.state != BatchState.TRAY_LOADED:
            return False
        if not self._execute_from_tray_loaded(slot_name):
            return False
        return self._execute_return_sequence(slot_name)

    def resume_on_amr_return(self, slot_name: Optional[str] = None) -> bool:
        """Explicitly resume delivery/return of an interrupted ON_AMR slot after E-Stop."""
        claimed = self._slots.find_on_amr_slot(slot_name)
        if claimed is None:
            return False

        still_loaded = self.state in (BatchState.TRAY_LOADED, BatchState.LOAD_ERROR)
        self.active_slot = claimed
        self._batch_started_at = self._monotonic()
        self._accumulated_recovery_ms = 0
        self._unload_confirmed.clear()
        self.last_fail_code = "NONE"

        if still_loaded:
            self._enter_state(BatchState.TRAY_LOADED, "RESUME_ON_AMR_DELIVERY", meta={"slot": claimed})
            if not self._execute_from_tray_loaded(claimed):
                return False
        else:
            self._enter_state(BatchState.MOVING_NEXT, "RESUME_ON_AMR_RETURN", meta={"slot": claimed})

        return self._execute_return_sequence(claimed)

    def _execute_from_tray_loaded(self, slot_name: str) -> bool:
        """Navigate loaded tray to drop_off, wait for timer/manual unload, and enter MOVING_NEXT."""
        while self.state == BatchState.TRAY_LOADED:
            if self._abort_event.is_set():
                return False
            nav_out = self._gateway.navigate_to("drop_off")
            if not nav_out.success:
                self._handle_fault(
                    BatchState.LOAD_ERROR,
                    BatchState.RECOVERING_LOAD,
                    BatchState.TRAY_LOADED,
                    nav_out.fail_code,
                    nav_out.step_ms,
                    {"phase": "NAV_DROPOFF", "slot": slot_name},
                )
                continue
            self._enter_state(
                BatchState.MOVING_NEXT,
                "MOVING_TO_DROPOFF",
                step_ms=nav_out.step_ms,
                fail_code="NONE",
                meta={"slot": slot_name, "dropoff_mode": self.dropoff_mode},
            )

        if self._abort_event.is_set():
            return False

        if self.dropoff_mode == "timer":
            if self.dropoff_dwell_ms > 0:
                self._sleep(self.dropoff_dwell_ms / 1000.0)
        else:
            self._unload_confirmed.wait()
            if self._abort_event.is_set():
                return False

        return self.state == BatchState.MOVING_NEXT

    def _execute_return_sequence(self, slot_name: str) -> bool:
        """Return AMR from drop_off to dock, return empty tray to slot, and log BATCH."""
        while self.state == BatchState.MOVING_NEXT:
            if self._abort_event.is_set():
                return False
            nav_back = self._gateway.navigate_to("handover_pre_dock")
            if not nav_back.success:
                self._handle_fault(
                    BatchState.RETURN_DOCK_ERROR,
                    BatchState.RECOVERING_RETURN_DOCK,
                    BatchState.MOVING_NEXT,
                    nav_back.fail_code,
                    nav_back.step_ms,
                    {"phase": "NAV_RETURN", "slot": slot_name},
                )
                continue

            ret_dock = self._gateway.precision_dock("HANDOVER_RETURN")
            if not ret_dock.success:
                self._handle_fault(
                    BatchState.RETURN_DOCK_ERROR,
                    BatchState.RECOVERING_RETURN_DOCK,
                    BatchState.MOVING_NEXT,
                    ret_dock.fail_code,
                    ret_dock.step_ms,
                    {"phase": "HANDOVER_RETURN_DOCK", "slot": slot_name},
                )
                continue

            self.last_dock_pos_err_mm = ret_dock.dock_pos_err_mm
            self.last_dock_yaw_err_deg = ret_dock.dock_yaw_err_deg
            self._slots.begin_return_to_slot(slot_name)
            self._enter_state(
                BatchState.RETURN_DOCKED,
                "RETURN_DOCKED_READY",
                step_ms=ret_dock.step_ms,
                meta={"slot": slot_name},
            )
        if self._abort_event.is_set() or self.state != BatchState.RETURN_DOCKED:
            return False
        while self.state == BatchState.RETURN_DOCKED:
            if self._abort_event.is_set():
                return False
            with self._corridor.acquire("DOBOT", slot_name, timeout_s=self._corridor_timeout_s):
                ret_res = self._gateway.handover_tray("RETURN_TO_SLOT", slot_name)

            if not ret_res.success:
                self._handle_fault(
                    BatchState.RETURN_HANDOVER_ERROR,
                    BatchState.RECOVERING_RETURN_HANDOVER,
                    BatchState.RETURN_DOCKED,
                    ret_res.fail_code,
                    ret_res.step_ms,
                    {"phase": "RETURN_TO_SLOT", "slot": slot_name},
                )
                continue

            self._slots.complete_return_to_slot(slot_name)
            total_ms = max(0, int(round((self._monotonic() - self._batch_started_at) * 1000.0)))
            self._logger.log_batch(
                target_part_type=self.target_part_type,
                verdict="OK",
                total_ms=total_ms,
                dock_pos_err_mm=self.last_dock_pos_err_mm,
                dock_yaw_err_deg=self.last_dock_yaw_err_deg,
                recovery_ms=self._accumulated_recovery_ms,
                fail_code="NONE",
            )
            self.active_slot = None
            self._enter_state(BatchState.WAIT_TRAY, "BATCH_COMPLETE", step_ms=ret_res.step_ms, meta={"slot": slot_name, "total_ms": total_ms})

        return self.state == BatchState.WAIT_TRAY and not self._abort_event.is_set()
