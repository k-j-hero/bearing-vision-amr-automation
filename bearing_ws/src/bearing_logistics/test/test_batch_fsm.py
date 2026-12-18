"""Unit tests for BatchTransferFSM (F-B04) and 3-way separated recovery."""

from __future__ import annotations

import csv
import threading
from datetime import datetime
from pathlib import Path
from typing import List, Tuple

import pytest

from bearing_logistics_py.batch_fsm import (
    BatchState,
    BatchTransferFSM,
    DockResult,
    HandoverResult,
    NavResult,
)
from bearing_logistics_py.edge_logger import EdgeLogger, KST
from bearing_logistics_py.slot_mutex import CorridorMutex, SlotManager, SlotState


class FakeClock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        self.t += 0.05
        return self.t

    def sleep(self, sec: float) -> None:
        self.t += sec


class ScriptedBatchGateway:
    def __init__(
        self,
        dock_results: List[DockResult],
        handover_results: List[HandoverResult],
        nav_results: List[NavResult],
    ) -> None:
        self._dock = list(dock_results)
        self._handover = list(handover_results)
        self._nav = list(nav_results)
        self.calls: List[Tuple[str, str]] = []

    def precision_dock(self, station_id: str) -> DockResult:
        self.calls.append(("dock", station_id))
        return self._dock.pop(0)

    def handover_tray(self, command: str, target_slot: str) -> HandoverResult:
        self.calls.append(("handover", f"{command}:{target_slot}"))
        return self._handover.pop(0)

    def navigate_to(self, waypoint_name: str) -> NavResult:
        self.calls.append(("nav", waypoint_name))
        return self._nav.pop(0)


def _fixed_now() -> datetime:
    return datetime(2026, 12, 12, 12, 0, 0, tzinfo=KST)


def _make_full_slot_manager(slot_name: str = "SLOT_A") -> SlotManager:
    sm = SlotManager(tray_capacity=1)
    s, _ = sm.acquire_loading_target()
    assert s == slot_name
    _, became_full = sm.complete_pocket_load(slot_name)
    assert became_full
    return sm


def test_batch_fsm_happy_path(tmp_path: Path) -> None:
    clock = FakeClock()
    sm = _make_full_slot_manager("SLOT_A")
    corridor = CorridorMutex()
    logger = EdgeLogger(tmp_path / "logs" / "dev", run_id="r_batch_ok", mode="mock", now_fn=_fixed_now)
    gw = ScriptedBatchGateway(
        dock_results=[
            DockResult(True, 3.2, 0.8, 1, 250, "NONE"),
            DockResult(True, 4.1, 1.1, 0, 220, "NONE"),
        ],
        handover_results=[
            HandoverResult(True, 400, "NONE"),
            HandoverResult(True, 380, "NONE"),
        ],
        nav_results=[
            NavResult(True, 600, "NONE"),
            NavResult(True, 620, "NONE"),
        ],
    )
    fsm = BatchTransferFSM(
        sm, corridor, logger, gw,
        dropoff_mode="timer", dropoff_dwell_ms=10,
        monotonic_fn=clock, sleep_fn=clock.sleep,
    )

    assert fsm.run_single_batch() is True
    assert fsm.state == BatchState.WAIT_TRAY
    assert sm.get_slot_state("SLOT_A") == SlotState.READY_EMPTY
    assert gw.calls == [
        ("dock", "HANDOVER_LOAD"),
        ("handover", "LOAD_TO_AMR:SLOT_A"),
        ("nav", "drop_off"),
        ("nav", "handover_pre_dock"),
        ("dock", "HANDOVER_RETURN"),
        ("handover", "RETURN_TO_SLOT:SLOT_A"),
    ]

    with logger.runs_csv_path.open("r", encoding="utf-8") as fp:
        rows = list(csv.DictReader(fp))
    assert len(rows) == 1
    assert rows[0]["record_type"] == "BATCH"
    assert rows[0]["handover_wait_ms"] == ""
    assert rows[0]["place_err_mm"] == ""
    assert rows[0]["dock_pos_err_mm"] == "4.100"


def test_batch_fsm_three_way_recovery_and_manual_unload(tmp_path: Path) -> None:
    clock = FakeClock()
    sm = _make_full_slot_manager("SLOT_A")
    corridor = CorridorMutex()
    logger = EdgeLogger(tmp_path / "logs" / "dev", run_id="r_batch_rec", mode="mock", now_fn=_fixed_now)
    gw = ScriptedBatchGateway(
        dock_results=[
            DockResult(False, 15.0, 4.0, 3, 500, "DOCK_TOL_EXCEED"),  # -> LOAD_ERROR -> TRAY_FULL
            DockResult(True, 3.0, 0.5, 1, 200, "NONE"),
            DockResult(False, 14.0, 5.0, 3, 500, "DOCK_TOL_EXCEED"),  # -> RETURN_DOCK_ERROR -> MOVING_NEXT
            DockResult(True, 2.5, 0.4, 0, 180, "NONE"),
        ],
        handover_results=[
            HandoverResult(True, 350, "NONE"),
            HandoverResult(False, 300, "COM_TIMEOUT"),  # -> RETURN_HANDOVER_ERROR -> RETURN_DOCKED
            HandoverResult(True, 360, "NONE"),
        ],
        nav_results=[
            NavResult(True, 500, "NONE"),
            NavResult(True, 500, "NONE"),
            NavResult(True, 500, "NONE"),
        ],
    )
    fsm = BatchTransferFSM(
        sm, corridor, logger, gw,
        dropoff_mode="manual",
        monotonic_fn=clock, sleep_fn=clock.sleep,
    )

    done = threading.Event()
    def _runner() -> None:
        fsm.run_single_batch()
        done.set()

    t = threading.Thread(target=_runner, daemon=True)
    t.start()

    # Wait & confirm each fault + manual unload
    for expected_state in (
        BatchState.LOAD_ERROR,
    ):
        while fsm.state != expected_state:
            threading.Event().wait(0.005)
        assert fsm.confirm_recovery("fixed dock")

    while fsm.state != BatchState.MOVING_NEXT:
        threading.Event().wait(0.005)
    fsm.confirm_unload("unloaded")

    while fsm.state != BatchState.RETURN_DOCK_ERROR:
        threading.Event().wait(0.005)
    assert fsm.confirm_recovery("fixed return dock")

    while fsm.state != BatchState.RETURN_HANDOVER_ERROR:
        threading.Event().wait(0.005)
    assert fsm.confirm_recovery("fixed return handover")

    assert done.wait(timeout=3.0)
    assert fsm.state == BatchState.WAIT_TRAY
    assert sm.get_slot_state("SLOT_A") == SlotState.READY_EMPTY


def test_batch_fsm_nav_out_retry_and_abort_unblocks(tmp_path: Path) -> None:
    clock = FakeClock()
    sm = _make_full_slot_manager("SLOT_A")
    corridor = CorridorMutex()
    logger = EdgeLogger(tmp_path / "logs" / "dev", run_id="r_batch_abort", mode="mock", now_fn=_fixed_now)
    gw = ScriptedBatchGateway(
        dock_results=[DockResult(True, 2.0, 0.5, 0, 150, "NONE")],
        handover_results=[HandoverResult(True, 300, "NONE")],
        nav_results=[
            NavResult(False, 400, "COM_TIMEOUT"),  # nav_out fails -> LOAD_ERROR -> TRAY_LOADED
            NavResult(True, 450, "NONE"),          # retry nav_out succeeds -> MOVING_NEXT (manual wait)
        ],
    )
    fsm = BatchTransferFSM(
        sm, corridor, logger, gw,
        dropoff_mode="manual",
        monotonic_fn=clock, sleep_fn=clock.sleep,
    )

    results = []
    done = threading.Event()

    def _runner() -> None:
        results.append(fsm.run_single_batch())
        done.set()

    t = threading.Thread(target=_runner, daemon=True)
    t.start()

    while fsm.state != BatchState.LOAD_ERROR:
        threading.Event().wait(0.005)
    assert fsm.confirm_recovery("obstacle cleared")

    while fsm.state != BatchState.MOVING_NEXT:
        threading.Event().wait(0.005)
    fsm.abort("E-Stop during manual unload")

    assert done.wait(timeout=2.0)
    assert results == [False]


@pytest.mark.parametrize(
    ("fault_stage", "expected_fault_state", "expected_slot_state"),
    [
        ("load", BatchState.LOAD_ERROR, SlotState.HANDOVER_LOCKED),
        ("return_dock", BatchState.RETURN_DOCK_ERROR, SlotState.ON_AMR),
        ("return_handover", BatchState.RETURN_HANDOVER_ERROR, SlotState.RETURNING_LOCKED),
    ],
)
def test_batch_fsm_abort_during_faults_returns_false(
    tmp_path: Path,
    fault_stage: str,
    expected_fault_state: BatchState,
    expected_slot_state: SlotState,
) -> None:
    """Aborting during any fault retry loop must return False without logging BATCH completion."""
    clock = FakeClock()
    sm = _make_full_slot_manager("SLOT_A")
    corridor = CorridorMutex()
    logger = EdgeLogger(tmp_path / "logs" / "dev", run_id=f"r_abort_{fault_stage}", mode="mock", now_fn=_fixed_now)

    dock_results = (
        [DockResult(False, 15.0, 4.0, 3, 500, "DOCK_TOL_EXCEED")]
        if fault_stage == "load"
        else [
            DockResult(True, 2.5, 0.5, 0, 150, "NONE"),
            DockResult(False, 14.0, 4.0, 3, 500, "DOCK_TOL_EXCEED")
            if fault_stage == "return_dock"
            else DockResult(True, 2.5, 0.5, 0, 150, "NONE"),
        ]
    )
    handover_results = (
        []
        if fault_stage in ("load", "return_dock")
        else [
            HandoverResult(True, 300, "NONE"),
            HandoverResult(False, 300, "COM_TIMEOUT"),
        ]
    )
    if fault_stage == "return_dock":
        handover_results = [HandoverResult(True, 300, "NONE")]

    nav_results = [
        NavResult(True, 400, "NONE"),
        NavResult(True, 400, "NONE"),
    ]

    gw = ScriptedBatchGateway(
        dock_results=dock_results,
        handover_results=handover_results,
        nav_results=nav_results,
    )
    fsm = BatchTransferFSM(
        sm,
        corridor,
        logger,
        gw,
        dropoff_mode="timer",
        dropoff_dwell_ms=0,
        monotonic_fn=clock,
        sleep_fn=clock.sleep,
    )

    results: List[bool] = []
    done = threading.Event()

    def _runner() -> None:
        results.append(fsm.run_single_batch())
        done.set()

    t = threading.Thread(target=_runner, daemon=True)
    t.start()

    while fsm.state != expected_fault_state:
        threading.Event().wait(0.005)
    fsm.abort(f"E-Stop during {fault_stage}")

    assert done.wait(timeout=2.0)
    assert results == [False]
    assert sm.get_slot_state("SLOT_A") == expected_slot_state
    with logger.runs_csv_path.open("r", encoding="utf-8", newline="") as fp:
        assert list(csv.DictReader(fp)) == []


def test_batch_fsm_does_not_hang_in_fault_if_aborted_before_failure(tmp_path: Path) -> None:
    """If abort() fires while precision_dock is in-flight, late DockResult(False) must exit without entering LOAD_ERROR."""
    clock = FakeClock()
    sm = _make_full_slot_manager("SLOT_A")
    corridor = CorridorMutex()
    logger = EdgeLogger(tmp_path / "logs" / "dev", run_id="r_abort_inflight", mode="mock", now_fn=_fixed_now)
    fsm_ref: List[BatchTransferFSM] = []

    class AbortOnDockGateway(ScriptedBatchGateway):
        def precision_dock(self, station_id: str) -> DockResult:
            self.calls.append(("dock", station_id))
            fsm_ref[0].abort("ESTOP while docking")
            return DockResult(False, 999.0, 180.0, 0, 60, "COM_TIMEOUT")

    gw = AbortOnDockGateway(dock_results=[], handover_results=[], nav_results=[])
    fsm = BatchTransferFSM(sm, corridor, logger, gw, monotonic_fn=clock, sleep_fn=clock.sleep)
    fsm_ref.append(fsm)

    assert fsm.run_single_batch() is False
    assert fsm.state == BatchState.TRAY_FULL


def test_resume_on_amr_return_blocks_double_load_and_completes_interrupted_batch(tmp_path: Path) -> None:
    """After ESTOP while SLOT_A is ON_AMR, SLOT_B cannot double-load until SLOT_A finishes returning."""
    clock = FakeClock()
    sm = _make_full_slot_manager("SLOT_A")
    corridor = CorridorMutex()
    logger = EdgeLogger(tmp_path / "logs" / "dev", run_id="r_resume_amr", mode="mock", now_fn=_fixed_now)
    gw = ScriptedBatchGateway(
        dock_results=[
            DockResult(True, 2.0, 0.5, 0, 150, "NONE"),  # SLOT_A load dock
            DockResult(True, 2.2, 0.6, 1, 180, "NONE"),  # SLOT_A return dock during RESUME_RETURN
            DockResult(True, 1.9, 0.4, 0, 140, "NONE"),  # SLOT_B load dock after SLOT_A cleared
            DockResult(True, 2.1, 0.3, 0, 160, "NONE"),  # SLOT_B return dock
        ],
        handover_results=[
            HandoverResult(True, 300, "NONE"),  # SLOT_A LOAD_TO_AMR
            HandoverResult(True, 310, "NONE"),  # SLOT_A RETURN_TO_SLOT during RESUME_RETURN
            HandoverResult(True, 290, "NONE"),  # SLOT_B LOAD_TO_AMR
            HandoverResult(True, 305, "NONE"),  # SLOT_B RETURN_TO_SLOT
        ],
        nav_results=[
            NavResult(True, 400, "NONE"),  # SLOT_A nav drop_off before abort
            NavResult(True, 420, "NONE"),  # SLOT_A nav return during RESUME_RETURN
            NavResult(True, 410, "NONE"),  # SLOT_B nav drop_off
            NavResult(True, 415, "NONE"),  # SLOT_B nav return
        ],
    )
    fsm = BatchTransferFSM(
        sm,
        corridor,
        logger,
        gw,
        dropoff_mode="manual",
        monotonic_fn=clock,
        sleep_fn=clock.sleep,
    )

    done = threading.Event()
    res = []

    def _run() -> None:
        res.append(fsm.run_single_batch())
        done.set()

    t = threading.Thread(target=_run, daemon=True)
    t.start()
    while fsm.state != BatchState.MOVING_NEXT:
        threading.Event().wait(0.005)
    fsm.abort("MES UI E-Stop during MOVING_NEXT")
    assert done.wait(timeout=2.0)
    assert res == [False]
    assert sm.get_slot_state("SLOT_A") == SlotState.ON_AMR

    # Fill SLOT_B -> FULL_WAIT, verify double-load interlock prevents SLOT_B from boarding TB3
    assert sm.acquire_loading_target() == ("SLOT_B", 0)
    assert sm.complete_pocket_load("SLOT_B") == (1, True)
    fsm.reset_abort()
    assert fsm.run_single_batch() is False
    assert sm.get_slot_state("SLOT_B") == SlotState.FULL_WAIT

    # Explicit RESUME_RETURN completes SLOT_A return without re-loading or re-delivering
    assert fsm.resume_on_amr_return("SLOT_A") is True
    assert sm.get_slot_state("SLOT_A") == SlotState.READY_EMPTY
    assert fsm.state == BatchState.WAIT_TRAY

    # Now SLOT_B is cleanly unlocked for normal batch execution
    fsm.dropoff_mode = "timer"
    fsm.dropoff_dwell_ms = 0
    assert fsm.run_single_batch() is True
    assert sm.get_slot_state("SLOT_B") == SlotState.READY_EMPTY
    with logger.runs_csv_path.open("r", encoding="utf-8", newline="") as fp:
        assert len(list(csv.DictReader(fp))) == 2

