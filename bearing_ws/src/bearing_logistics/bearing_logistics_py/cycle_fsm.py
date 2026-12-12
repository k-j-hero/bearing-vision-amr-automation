"""Central CYCLE FSM orchestrator (F-B01) with NO_PART handling & 3-tier fault isolation."""

from __future__ import annotations

import threading
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional

from .edge_logger import FAIL_CODES, EdgeLogger
from .modbus_client import ConveyorClientBase, ConveyorError
from .slot_mutex import CorridorMutex, SlotManager


@dataclass
class InspectResult:
    part_type: str
    verdict: str
    glare_pixel_ratio: float
    pick_x_m: float
    pick_y_m: float
    pick_z_m: float
    step_ms: int
    fail_code: str = "NONE"

    @property
    def is_no_part(self) -> bool:
        """DEC-012 NO_PART convention: UNKNOWN + NONE + fail_code==NONE."""
        return (
            self.part_type == "UNKNOWN"
            and self.verdict == "NONE"
            and self.fail_code == "NONE"
        )


@dataclass
class PickPlaceGoal:
    part_type: str
    verdict: str
    target_slot: str
    pocket_idx: int
    pick_x_m: float
    pick_y_m: float
    pick_z_m: float
    pick_mode: str = "DETERMINISTIC"


@dataclass
class PickPlaceResult:
    success: bool
    place_err_mm: float
    step_ms: int
    fail_code: str = "NONE"


@dataclass
class WorkOrder:
    run_id: str
    target_part_type: str = "608ZZ"
    tray_capacity: int = 6
    exp_tag: str = "dev_test"
    jig_ver: str = "v0_raw"


class WorkcellAdapterBase(ABC):
    """Transport adapter for Part A workcell (/cell/inspect Service & /cell/pick_place Action)."""

    @abstractmethod
    def inspect(self, timeout_ms: int) -> InspectResult:
        """Call /cell/inspect Service with timeout."""

    @abstractmethod
    def pick_place(
        self,
        goal: PickPlaceGoal,
        timeout_ms: int,
        on_feedback: Optional[Callable[[str, float], None]] = None,
    ) -> PickPlaceResult:
        """Call /cell/pick_place Action with timeout and feedback callback."""

    @abstractmethod
    def cancel_active(self) -> None:
        """Cancel any in-flight /cell/pick_place goal immediately."""


class MockWorkcellAdapter(WorkcellAdapterBase):
    """Deterministic mock workcell adapter for Gate 2 Mock E2E & unit testing."""

    def __init__(
        self,
        scripted_inspects: Optional[List[InspectResult]] = None,
        scripted_places: Optional[List[PickPlaceResult]] = None,
    ) -> None:
        self._inspects = list(scripted_inspects) if scripted_inspects else []
        self._places = list(scripted_places) if scripted_places else []
        self.inspect_calls = 0
        self.pick_place_goals: List[PickPlaceGoal] = []
        self.cancelled = False

    def inspect(self, timeout_ms: int) -> InspectResult:
        del timeout_ms
        self.inspect_calls += 1
        if self._inspects:
            return self._inspects.pop(0)
        return InspectResult(
            part_type="608ZZ",
            verdict="OK",
            glare_pixel_ratio=0.04,
            pick_x_m=0.195,
            pick_y_m=-0.010,
            pick_z_m=0.067,
            step_ms=120,
            fail_code="NONE",
        )

    def pick_place(
        self,
        goal: PickPlaceGoal,
        timeout_ms: int,
        on_feedback: Optional[Callable[[str, float], None]] = None,
    ) -> PickPlaceResult:
        del timeout_ms
        self.pick_place_goals.append(goal)
        if on_feedback is not None:
            for phase, ratio in (
                ("APPROACH_PICK", 0.25),
                ("GRASP", 0.50),
                ("MOVE_PLACE", 0.75),
                ("RELEASE", 1.00),
            ):
                on_feedback(phase, ratio)
        if self._places:
            return self._places.pop(0)
        return PickPlaceResult(success=True, place_err_mm=1.2, step_ms=650, fail_code="NONE")

    def cancel_active(self) -> None:
        self.cancelled = True


class CycleOrchestrator:
    """Central CYCLE state machine (STD 4.1) running on Master RPi (③)."""

    def __init__(
        self,
        config: Dict[str, Any],
        logger: EdgeLogger,
        slot_manager: SlotManager,
        corridor_mutex: CorridorMutex,
        conveyor: ConveyorClientBase,
        workcell: WorkcellAdapterBase,
        work_order: WorkOrder,
        on_state_change: Optional[Callable[[Dict[str, Any]], None]] = None,
        on_global_estop: Optional[Callable[[bool], None]] = None,
        monotonic_fn: Optional[Callable[[], float]] = None,
    ) -> None:
        self._config = config
        self._logger = logger
        self._slots = slot_manager
        self._corridor = corridor_mutex
        self._conveyor = conveyor
        self._workcell = workcell
        self._work_order = work_order
        self._on_state_change = on_state_change
        self._on_global_estop = on_global_estop
        self._monotonic = monotonic_fn or time.monotonic

        self._state_lock = threading.RLock()
        self.cell_state: str = "IDLE"
        self.amr_state: str = "WAIT_TRAY"
        self.running: bool = False
        self.paused: bool = False
        self.estop_latched: bool = False
        self.last_fail_code: str = "NONE"
        self.fail_event_seq: int = 0

        self._empty_step_streak: int = 0
        self._error_started_at: Optional[float] = None
        self._counters_by_part: Dict[str, int] = {
            "608ZZ": 0,
            "606ZZ": 0,
            "607ZZ": 0,
            "DUMMY_608": 0,
        }
        self._ok_total: int = 0
        self._ng_total: int = 0
        self._batches_done: int = 0

        timeouts = config.get("timeouts_ms", {})
        self._inspect_timeout_ms = int(timeouts.get("inspect_service", 3000))
        self._pick_place_timeout_ms = int(timeouts.get("pick_place_action", 15000))
        self._max_empty_steps = int(config.get("conveyor", {}).get("max_empty_steps", 3))

    def apply_work_order(self, order: WorkOrder) -> tuple[bool, str]:
        """Apply new Work Order only when cell is IDLE/WAIT_AVAILABLE_SLOT."""
        with self._state_lock:
            if self.cell_state not in ("IDLE", "WAIT_AVAILABLE_SLOT"):
                return False, f"Cannot apply work order while cell_state={self.cell_state}"
            try:
                self._slots.set_tray_capacity(order.tray_capacity)
                self._logger.update_work_order(
                    run_id=order.run_id,
                    exp_tag=order.exp_tag,
                    jig_ver=order.jig_ver,
                )
            except ValueError as exc:
                return False, str(exc)
            self._work_order = order
            self._logger.log_event(
                state=self.cell_state,
                event="WORK_ORDER_APPLIED",
                step_ms=0,
                fail_code="NONE",
                meta={
                    "target_part_type": order.target_part_type,
                    "tray_capacity": order.tray_capacity,
                },
            )
            self._emit_snapshot()
            return True, "Work order applied on RPi master"

    def handle_operator_cmd(
        self,
        command: str,
        target_fsm: str = "ALL",
        operator_note: str = "",
    ) -> tuple[bool, str]:
        """Handle OT-only /cell/operator_cmd lifecycle commands (ROS-SRV-04)."""
        cmd = command.upper().strip()
        with self._state_lock:
            if cmd == "START":
                if self.estop_latched:
                    return False, "E-Stop is latched. Send CLEAR_ESTOP before START."
                self.running = True
                self.paused = False
                self._empty_step_streak = 0
                self._logger.log_event(
                    state=self.cell_state,
                    event="OPERATOR_START",
                    meta={"target_fsm": target_fsm, "note": operator_note},
                )
                self._emit_snapshot()
                return True, "Cell started"

            if cmd == "PAUSE":
                self.paused = True
                self._logger.log_event(
                    state=self.cell_state,
                    event="OPERATOR_PAUSE",
                    meta={"target_fsm": target_fsm, "note": operator_note},
                )
                self._emit_snapshot()
                return True, "Cell paused"

            if cmd == "RESUME":
                if self.estop_latched or self.cell_state == "ERROR":
                    return False, f"Cannot RESUME in state={self.cell_state}, estop={self.estop_latched}"
                self.paused = False
                self._empty_step_streak = 0
                self._logger.log_event(
                    state=self.cell_state,
                    event="OPERATOR_RESUME",
                    meta={"target_fsm": target_fsm, "note": operator_note},
                )
                self._emit_snapshot()
                return True, "Cell resumed"

            if cmd == "ESTOP":
                self.trigger_global_estop(reason=operator_note or "OPERATOR_ESTOP")
                return True, "Global E-Stop triggered"

            if cmd == "CLEAR_ESTOP":
                if not self.estop_latched:
                    return True, "E-Stop was already clear"
                self.estop_latched = False
                if self._on_global_estop is not None:
                    self._on_global_estop(False)
                self._logger.log_event(
                    state=self.cell_state,
                    event="ESTOP_CLEARED",
                    meta={"note": operator_note},
                )
                self._emit_snapshot()
                return True, "E-Stop cleared; send CONFIRM_RECOVERY or START"

            if cmd == "CONFIRM_RECOVERY":
                if self.estop_latched:
                    return False, "Clear E-Stop first via CLEAR_ESTOP"
                if self.cell_state not in ("ERROR", "RECOVERING"):
                    return False, f"Cell is not in ERROR/RECOVERING (current={self.cell_state})"
                recovery_ms = self._complete_recovery(note=operator_note)
                return True, f"Recovered to IDLE (recovery_ms={recovery_ms})"

            if cmd == "CONFIRM_UNLOAD":
                self._logger.log_event(
                    state=self.amr_state,
                    event="OPERATOR_CONFIRM_UNLOAD",
                    meta={"note": operator_note},
                )
                self._emit_snapshot()
                return True, "Unload confirmation logged"

            return False, f"Unknown operator command: {command}"

    def trigger_global_estop(self, reason: str = "GLOBAL_ESTOP") -> None:
        """Tier-3 Global E-Stop: halt conveyor, cancel SO-101 action, broadcast /cell/emergency_stop=True."""
        with self._state_lock:
            self.estop_latched = True
            self.running = False
            self._conveyor.emergency_stop()
            self._workcell.cancel_active()
            if self._on_global_estop is not None:
                self._on_global_estop(True)
            self._enter_error("COM_TIMEOUT", event="GLOBAL_ESTOP", meta={"reason": reason})

    def run_one_cycle(self, pick_mode: str = "DETERMINISTIC") -> str:
        """Execute a single deterministic STD 4.1 cycle step. Returns terminal outcome tag."""
        with self._state_lock:
            if self.estop_latched or self.paused or self.cell_state in ("ERROR", "RECOVERING"):
                return f"BLOCKED:{self.cell_state}"

        # 1. Check slot availability BEFORE feeding conveyor (prevents empty-table placement)
        target = self._slots.acquire_loading_target()
        if target is None:
            if self.cell_state != "WAIT_AVAILABLE_SLOT":
                self._set_state("WAIT_AVAILABLE_SLOT", "WAIT_SLOT_ENTER")
            return "WAIT_AVAILABLE_SLOT"

        target_slot, pocket_idx = target
        handover_wait_ms = self._slots.consume_handover_wait_ms()
        if self.cell_state == "WAIT_AVAILABLE_SLOT":
            self._set_state(
                "IDLE",
                "WAIT_SLOT_EXIT",
                step_ms=handover_wait_ms,
                meta={"handover_wait_ms": handover_wait_ms, "target_slot": target_slot},
            )

        cycle_started = self._monotonic()

        # 2. Conveyor 4-Phase stop-and-pick feed
        try:
            feed_ms = self._conveyor.step_feed()
            self._logger.log_event(
                state="IDLE",
                event="CONVEYOR_STEP_DONE",
                step_ms=feed_ms,
                meta={"target_slot": target_slot, "pocket_idx": pocket_idx},
            )
        except ConveyorError as exc:
            self._enter_error(exc.fail_code, event="CONVEYOR_ERROR", meta={"detail": str(exc)})
            return f"ERROR:{exc.fail_code}"

        # 3. Overhead Vision Inspect (/cell/inspect)
        self._set_state("INSPECT", "INSPECT_START")
        try:
            inspect_res = self._workcell.inspect(timeout_ms=self._inspect_timeout_ms)
        except TimeoutError as exc:
            self._enter_error("COM_TIMEOUT", event="INSPECT_TIMEOUT", meta={"detail": str(exc)})
            return "ERROR:COM_TIMEOUT"

        # 3a. DEC-012 NO_PART (empty conveyor) rule: no PickPlace, no runs.csv pollution
        if inspect_res.is_no_part:
            self._empty_step_streak += 1
            self._logger.log_event(
                state="INSPECT",
                event="NO_PART_DETECTED",
                step_ms=inspect_res.step_ms,
                meta={"streak": self._empty_step_streak, "max_empty_steps": self._max_empty_steps},
            )
            self._set_state("IDLE", "NO_PART_RETURN_IDLE")
            if self._empty_step_streak >= self._max_empty_steps:
                self.paused = True
                self._logger.log_event(
                    state="IDLE",
                    event="NO_PART_WAIT",
                    meta={"streak": self._empty_step_streak},
                )
                self._emit_snapshot()
                return "NO_PART_WAIT"
            return "NO_PART_RETRY"

        self._empty_step_streak = 0

        # 3b. Cycle Local Fault (VIS_GLARE_FAIL / CAL_MARKER_MISS / COM_TIMEOUT) -> does NOT stop Dobot/TB3
        if inspect_res.fail_code != "NONE":
            fail_code = inspect_res.fail_code if inspect_res.fail_code in FAIL_CODES else "VIS_GLARE_FAIL"
            self._enter_error(
                fail_code,
                event="INSPECT_FAILED",
                step_ms=inspect_res.step_ms,
                meta={"glare_pixel_ratio": inspect_res.glare_pixel_ratio},
            )
            total_ms = self._elapsed_ms(cycle_started)
            self._logger.log_cycle(
                part_type=inspect_res.part_type or "UNKNOWN",
                verdict="NG",
                total_ms=total_ms,
                handover_wait_ms=handover_wait_ms,
                recovery_ms=0,
                place_err_mm=None,
                fail_code=fail_code,
            )
            return f"ERROR:{fail_code}"

        self._logger.log_event(
            state="INSPECT",
            event="INSPECT_DONE",
            step_ms=inspect_res.step_ms,
            meta={
                "part_type": inspect_res.part_type,
                "verdict": inspect_res.verdict,
                "glare_pixel_ratio": inspect_res.glare_pixel_ratio,
                "pick_xyz": [inspect_res.pick_x_m, inspect_res.pick_y_m, inspect_res.pick_z_m],
            },
        )

        # 4. Route OK target part -> SLOT_A/B; NG or mismatched part_type -> NG_ZONE
        is_target_ok = (
            inspect_res.verdict == "OK"
            and inspect_res.part_type == self._work_order.target_part_type
        )
        effective_slot = target_slot if is_target_ok else "NG_ZONE"
        effective_pocket = pocket_idx if is_target_ok else -1
        place_state = "PLACE_OK" if is_target_ok else "PLACE_NG"

        goal = PickPlaceGoal(
            part_type=inspect_res.part_type,
            verdict=inspect_res.verdict if is_target_ok else "NG",
            target_slot=effective_slot,
            pocket_idx=effective_pocket,
            pick_x_m=inspect_res.pick_x_m,
            pick_y_m=inspect_res.pick_y_m,
            pick_z_m=inspect_res.pick_z_m,
            pick_mode=pick_mode,
        )

        def _on_feedback(phase: str, ratio: float) -> None:
            if phase == "MOVE_PLACE" and self.cell_state == "PICK":
                self._set_state(place_state, "ACTION_MOVE_PLACE", meta={"progress": ratio})

        self._set_state("PICK", "PICK_PLACE_START", meta={"target_slot": effective_slot, "pocket_idx": effective_pocket})
        try:
            with self._corridor.acquire(
                actor="SO101",
                target_slot=effective_slot,
                timeout_s=self._pick_place_timeout_ms / 1000.0,
            ):
                place_res = self._workcell.pick_place(
                    goal=goal,
                    timeout_ms=self._pick_place_timeout_ms,
                    on_feedback=_on_feedback,
                )
        except TimeoutError as exc:
            self._enter_error("COM_TIMEOUT", event="PICK_PLACE_TIMEOUT", meta={"detail": str(exc)})
            self._logger.log_cycle(
                part_type=inspect_res.part_type,
                verdict="NG",
                total_ms=self._elapsed_ms(cycle_started),
                handover_wait_ms=handover_wait_ms,
                recovery_ms=0,
                place_err_mm=None,
                fail_code="COM_TIMEOUT",
            )
            return "ERROR:COM_TIMEOUT"

        if not place_res.success or place_res.fail_code != "NONE":
            fail_code = place_res.fail_code if place_res.fail_code in FAIL_CODES and place_res.fail_code != "NONE" else "JIG_GRASP_FAIL"
            self._enter_error(
                fail_code,
                event="PICK_PLACE_FAILED",
                step_ms=place_res.step_ms,
                meta={"target_slot": effective_slot, "pocket_idx": effective_pocket},
            )
            self._logger.log_cycle(
                part_type=inspect_res.part_type,
                verdict="NG",
                total_ms=self._elapsed_ms(cycle_started),
                handover_wait_ms=handover_wait_ms,
                recovery_ms=0,
                place_err_mm=place_res.place_err_mm,
                fail_code=fail_code,
            )
            return f"ERROR:{fail_code}"

        # 5. Update counters & Slot Ownership FSM
        with self._state_lock:
            if inspect_res.part_type in self._counters_by_part:
                self._counters_by_part[inspect_res.part_type] += 1
            if is_target_ok:
                self._ok_total += 1
            else:
                self._ng_total += 1

        became_full = False
        new_count = 0
        if is_target_ok:
            new_count, became_full = self._slots.complete_pocket_load(target_slot)

        total_ms = self._elapsed_ms(cycle_started)
        self._logger.log_cycle(
            part_type=inspect_res.part_type,
            verdict="OK" if is_target_ok else "NG",
            total_ms=total_ms,
            handover_wait_ms=handover_wait_ms,
            recovery_ms=0,
            place_err_mm=place_res.place_err_mm,
            fail_code="NONE",
        )

        if became_full:
            self._set_state(
                "TRAY_FULL_EVENT",
                "TRAY_FULL",
                step_ms=place_res.step_ms,
                meta={"slot": target_slot, "count": new_count},
            )
            self._set_state("IDLE", "CYCLE_COMPLETE_SWITCH_SLOT")
            return f"TRAY_FULL:{target_slot}"

        self._set_state("IDLE", "CYCLE_COMPLETE", step_ms=place_res.step_ms)
        return "CYCLE_OK" if is_target_ok else "CYCLE_NG"

    def state_snapshot(self) -> Dict[str, Any]:
        """Build state snapshot matching API-08/API-09 SSE schema."""
        with self._state_lock:
            return {
                "timestamp": self._logger.verify_ntp_clock().isoformat(timespec="milliseconds"),
                "run_id": self._work_order.run_id,
                "exp_tag": self._work_order.exp_tag,
                "mode": self._logger.mode,
                "cell_state": self.cell_state,
                "amr_state": self.amr_state,
                "slots": self._slots.snapshot(),
                "corridor_locked_by": self._corridor.locked_by,
                "counters": {
                    "by_part_type": dict(self._counters_by_part),
                    "ok_total": self._ok_total,
                    "ng_total": self._ng_total,
                    "batches_done": self._batches_done,
                },
                "amr_dock": {
                    "dock_pos_err_mm": None,
                    "dock_yaw_err_deg": None,
                    "retries_used": 0,
                },
                "last_fail_code": self.last_fail_code,
                "fail_event_seq": self.fail_event_seq,
            }

    def _set_state(
        self,
        next_state: str,
        event: str,
        step_ms: int = 0,
        fail_code: str = "NONE",
        meta: Optional[Dict[str, Any]] = None,
    ) -> None:
        with self._state_lock:
            self.cell_state = next_state
            self._logger.log_event(
                state=next_state,
                event=event,
                step_ms=step_ms,
                fail_code=fail_code,
                meta=meta,
            )
            self._emit_snapshot()

    def _enter_error(
        self,
        fail_code: str,
        event: str,
        step_ms: int = 0,
        meta: Optional[Dict[str, Any]] = None,
    ) -> None:
        with self._state_lock:
            self.last_fail_code = fail_code
            self.fail_event_seq += 1
            self._error_started_at = self._monotonic()
            self._set_state("ERROR", event, step_ms=step_ms, fail_code=fail_code, meta=meta)

    def _complete_recovery(self, note: str = "") -> int:
        with self._state_lock:
            self._set_state("RECOVERING", "RECOVERY_START", meta={"note": note})
            recovery_ms = 0
            if self._error_started_at is not None:
                recovery_ms = self._elapsed_ms(self._error_started_at)
                self._error_started_at = None
            self.last_fail_code = "NONE"
            self._set_state(
                "IDLE",
                "RECOVERY_DONE",
                step_ms=recovery_ms,
                meta={"recovery_ms": recovery_ms, "note": note},
            )
            return recovery_ms

    def _elapsed_ms(self, started: float) -> int:
        return max(0, int(round((self._monotonic() - started) * 1000.0)))

    def _emit_snapshot(self) -> None:
        if self._on_state_change is not None:
            self._on_state_change(self.state_snapshot())
