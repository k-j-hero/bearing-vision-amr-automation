"""Unit tests for CycleOrchestrator (F-B01), NO_PART rule, and 4-Phase Modbus client."""

from __future__ import annotations

import csv
from datetime import datetime
from pathlib import Path

import pytest

from bearing_logistics_py.config_loader import load_config
from bearing_logistics_py.cycle_fsm import (
    CycleOrchestrator,
    InspectResult,
    MockWorkcellAdapter,
    WorkOrder,
)
from bearing_logistics_py.edge_logger import KST, RUNS_CSV_COLUMNS, EdgeLogger
from bearing_logistics_py.modbus_client import (
    STATUS_DONE,
    STATUS_IDLE,
    STATUS_MOVING,
    ConveyorTimeoutError,
    MockConveyorClient,
    ModbusTcpConveyorClient,
)
from bearing_logistics_py.slot_mutex import CorridorMutex, SlotManager, SlotState


def _fixed_now() -> datetime:
    return datetime(2026, 12, 12, 15, 0, 0, tzinfo=KST)


def _make_orchestrator(tmp_path: Path, tray_capacity: int = 2, workcell=None, conveyor=None):
    cfg = load_config()
    logger = EdgeLogger(
        log_dir=tmp_path / "logs" / "dev",
        run_id="20261212_mock_ut",
        exp_tag="dev_test",
        jig_ver="v0_raw",
        mode="mock",
        now_fn=_fixed_now,
    )
    slots = SlotManager(tray_capacity=tray_capacity)
    corridor = CorridorMutex()
    conv = conveyor or MockConveyorClient(step_delay_ms=0)
    wc = workcell or MockWorkcellAdapter()
    order = WorkOrder(run_id="20261212_mock_ut", target_part_type="608ZZ", tray_capacity=tray_capacity)
    orch = CycleOrchestrator(
        config=cfg,
        logger=logger,
        slot_manager=slots,
        corridor_mutex=corridor,
        conveyor=conv,
        workcell=wc,
        work_order=order,
    )
    return orch, logger, slots, wc, conv


def test_cycle_2slot_ok_ng_and_no_part_isolation(tmp_path: Path) -> None:
    scripted = [
        # 1. Empty conveyor (NO_PART) -> no PickPlace, no runs.csv row
        InspectResult("UNKNOWN", "NONE", 0.0, 0.0, 0.0, 0.0, 50, "NONE"),
        # 2. Small mismatched bearing (606ZZ) -> routed to NG_ZONE (-1), slot count stays 0
        InspectResult("606ZZ", "OK", 0.03, 0.195, -0.010, 0.067, 80, "NONE"),
        # 3 & 4. Two 608ZZ OK -> fills SLOT_A (capacity=2)
        InspectResult("608ZZ", "OK", 0.02, 0.195, -0.010, 0.067, 90, "NONE"),
        InspectResult("608ZZ", "OK", 0.02, 0.195, -0.010, 0.067, 95, "NONE"),
    ]
    orch, logger, slots, wc, _ = _make_orchestrator(
        tmp_path,
        tray_capacity=2,
        workcell=MockWorkcellAdapter(scripted_inspects=scripted),
    )

    assert orch.run_one_cycle() == "NO_PART_RETRY"
    assert len(wc.pick_place_goals) == 0

    assert orch.run_one_cycle() == "CYCLE_NG"
    assert wc.pick_place_goals[-1].target_slot == "NG_ZONE"
    assert wc.pick_place_goals[-1].pocket_idx == -1

    assert orch.run_one_cycle() == "CYCLE_OK"
    assert wc.pick_place_goals[-1].target_slot == "SLOT_A"
    assert wc.pick_place_goals[-1].pocket_idx == 0

    assert orch.run_one_cycle() == "TRAY_FULL:SLOT_A"
    assert wc.pick_place_goals[-1].pocket_idx == 1

    with logger.runs_csv_path.open("r", encoding="utf-8", newline="") as fp:
        rows = list(csv.DictReader(fp))
    # NO_PART did NOT write to runs.csv -> exactly 3 CYCLE rows (1 NG + 2 OK)
    assert len(rows) == 3
    assert [r["verdict"] for r in rows] == ["NG", "OK", "OK"]
    assert tuple(rows[0].keys()) == RUNS_CSV_COLUMNS


def test_vis_glare_fail_and_operator_recovery_flow(tmp_path: Path) -> None:
    scripted = [InspectResult("UNKNOWN", "NG", 0.31, 0.0, 0.0, 0.0, 75, "VIS_GLARE_FAIL")]
    orch, _, _, _, _ = _make_orchestrator(
        tmp_path, workcell=MockWorkcellAdapter(scripted_inspects=scripted)
    )
    assert orch.run_one_cycle() == "ERROR:VIS_GLARE_FAIL"
    assert orch.cell_state == "ERROR"
    assert orch.estop_latched is False  # Cycle Local Fault must NOT latch Global E-Stop

    ok, _ = orch.handle_operator_cmd("CONFIRM_RECOVERY", operator_note="adjusted diffuser")
    assert ok is True
    assert orch.cell_state == "IDLE"
    assert orch.last_fail_code == "NONE"


def test_modbus_4phase_req_ack_state_machine() -> None:
    class FakeResp:
        def __init__(self, regs=None, err=False):
            self.registers = regs
            self._err = err

        def isError(self):
            return self._err

    class FakeModbusServerClient:
        def __init__(self, host, port, timeout):
            del host, port, timeout
            self.connected = True
            self.status_seq = [STATUS_IDLE, STATUS_MOVING, STATUS_DONE, STATUS_IDLE]
            self.writes = []

        def connect(self):
            return True

        def write_register(self, address, value, slave):
            del slave
            self.writes.append((address, value))
            return FakeResp()

        def read_holding_registers(self, address, count, slave):
            del address, count, slave
            return FakeResp([self.status_seq.pop(0)])

        def close(self):
            self.connected = False

    fake = FakeModbusServerClient("127.0.0.1", 5020, 1.0)
    cli = ModbusTcpConveyorClient(
        host="127.0.0.1",
        port=5020,
        poll_interval_ms=1,
        client_factory=lambda h, p, t: fake,
    )
    elapsed_ms = cli.step_feed()
    assert elapsed_ms >= 0
    # Phase 0 reset (0), Phase 1 REQ (1), Phase 3 release (0)
    assert fake.writes == [(0, 0), (0, 1), (0, 0)]

    mock_timeout = MockConveyorClient(inject_timeout=True)
    with pytest.raises(ConveyorTimeoutError):
        mock_timeout.step_feed()


@pytest.mark.parametrize("stage", ["feed", "inspect", "pick_place"])
@pytest.mark.parametrize("clear_estop", [False, True])
def test_estop_blocks_late_replies_across_cycle_stages(
    tmp_path: Path, stage: str, clear_estop: bool
) -> None:
    """Late replies after ESTOP/CLEAR_ESTOP must never advance slots, counters, or CSV."""
    orch_ref: list[CycleOrchestrator] = []

    def _trigger_estop() -> None:
        orch = orch_ref[0]
        orch.handle_operator_cmd("ESTOP", operator_note="injected mid-stage")
        if clear_estop:
            orch.handle_operator_cmd("CLEAR_ESTOP", operator_note="cleared while still ERROR")

    class EStopInjectingConveyor(MockConveyorClient):
        def step_feed(self) -> int:
            ms = super().step_feed()
            if stage == "feed":
                _trigger_estop()
            return ms

    class EStopInjectingWorkcell(MockWorkcellAdapter):
        def inspect(self, timeout_ms: int) -> InspectResult:
            res = super().inspect(timeout_ms)
            if stage == "inspect":
                _trigger_estop()
            return res

        def pick_place(self, goal, timeout_ms: int, on_feedback=None):
            if stage == "pick_place":
                _trigger_estop()
            return super().pick_place(goal, timeout_ms, on_feedback=on_feedback)

    wc = EStopInjectingWorkcell(
        scripted_inspects=[InspectResult("608ZZ", "OK", 0.02, 0.195, -0.010, 0.067, 80, "NONE")]
    )
    orch, logger, slots, _, _ = _make_orchestrator(
        tmp_path,
        tray_capacity=1,
        workcell=wc,
        conveyor=EStopInjectingConveyor(step_delay_ms=0),
    )
    orch_ref.append(orch)

    outcome = orch.run_one_cycle()
    assert outcome == "BLOCKED:ERROR"
    assert orch.cell_state == "ERROR"
    assert orch.estop_latched is (not clear_estop)
    snap = orch.state_snapshot()
    assert snap["slots"]["SLOT_A"]["count"] == 0
    assert slots.get_slot_state("SLOT_A") == SlotState.LOADING
    assert snap["counters"]["ok_total"] == 0
    assert snap["counters"]["ng_total"] == 0
    with logger.runs_csv_path.open("r", encoding="utf-8", newline="") as fp:
        assert list(csv.DictReader(fp)) == []

    if stage == "feed":
        assert wc.inspect_calls == 0
        assert len(wc.pick_place_goals) == 0
    elif stage == "inspect":
        assert wc.inspect_calls == 1
        assert len(wc.pick_place_goals) == 0
    else:
        assert wc.inspect_calls == 1
        assert len(wc.pick_place_goals) == 1


def test_operator_pause_and_resume_respect_target_fsm(tmp_path: Path) -> None:
    """PAUSE/RESUME/START must isolate CYCLE vs BATCH vs ALL without breaking batch gating."""
    orch, _, _, _, _ = _make_orchestrator(tmp_path, tray_capacity=2)
    assert orch.paused is False
    assert orch.batch_paused is False

    ok, _ = orch.handle_operator_cmd("PAUSE", target_fsm="CYCLE")
    assert ok is True
    assert orch.paused is True
    assert orch.batch_paused is False

    ok, _ = orch.handle_operator_cmd("PAUSE", target_fsm="BATCH")
    assert ok is True
    assert orch.paused is True
    assert orch.batch_paused is True

    ok, _ = orch.handle_operator_cmd("RESUME", target_fsm="CYCLE")
    assert ok is True
    assert orch.paused is False
    assert orch.batch_paused is True

    ok, _ = orch.handle_operator_cmd("RESUME", target_fsm="BATCH")
    assert ok is True
    assert orch.paused is False
    assert orch.batch_paused is False

    ok, _ = orch.handle_operator_cmd("PAUSE", target_fsm="ALL")
    assert ok is True
    assert orch.paused is True
    assert orch.batch_paused is True

    ok, _ = orch.handle_operator_cmd("START", target_fsm="CYCLE")
    assert ok is True
    assert orch.paused is False
    assert orch.batch_paused is True

    ok, _ = orch.handle_operator_cmd("START", target_fsm="ALL")
    assert ok is True
    assert orch.paused is False
    assert orch.batch_paused is False


def test_cycle_event_meta_pocket_and_resolved_fail_code(tmp_path: Path) -> None:
    import json

    scripted = [
        InspectResult("608ZZ", "OK", 0.02, 0.195, -0.010, 0.067, 80, "NONE"),
        InspectResult("608ZZ", "NONE", 0.92, 0.0, 0.0, 0.0, 85, "VIS_GLARE_FAIL"),
    ]
    orch, logger, _, _, _ = _make_orchestrator(
        tmp_path,
        tray_capacity=1,
        workcell=MockWorkcellAdapter(scripted_inspects=scripted),
    )
    assert orch.run_one_cycle() == "TRAY_FULL:SLOT_A"
    assert orch.run_one_cycle() == "ERROR:VIS_GLARE_FAIL"
    assert orch.last_fail_code == "VIS_GLARE_FAIL"

    ok, _ = orch.handle_operator_cmd("CONFIRM_RECOVERY", target_fsm="ALL")
    assert ok is True
    assert orch.last_fail_code == "NONE"

    events = [json.loads(line) for line in logger.events_jsonl_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    tray_full = [e for e in events if e["event"] == "TRAY_FULL"]
    assert len(tray_full) == 1
    assert tray_full[0]["meta"]["target_slot"] == "SLOT_A"
    assert tray_full[0]["meta"]["pocket_idx"] == 0
    assert "place_err_mm" in tray_full[0]["meta"]

    rec_start = [e for e in events if e["event"] == "RECOVERY_START"]
    rec_done = [e for e in events if e["event"] == "RECOVERY_DONE"]
    assert rec_start and rec_start[-1]["meta"]["resolved_fail_code"] == "VIS_GLARE_FAIL"
    assert rec_done and rec_done[-1]["meta"]["resolved_fail_code"] == "VIS_GLARE_FAIL"
