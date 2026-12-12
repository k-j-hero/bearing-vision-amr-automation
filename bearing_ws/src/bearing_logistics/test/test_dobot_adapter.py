"""Unit tests for DobotHandoverController (F-B10~F-B13)."""

from __future__ import annotations

import threading

from bearing_logistics_py.dobot_adapter import (
    DobotHandoverController,
    MockDobotTransport,
)


def test_dobot_initialize_and_load_return() -> None:
    transport = MockDobotTransport(step_ticks=1)
    ctrl = DobotHandoverController(
        mode="mock",
        vel_scale=0.3,
        acc_scale=0.3,
        poll_interval_s=0.01,
        transport=transport,
        sleep_fn=lambda _: None,
    )
    ctrl.initialize()
    assert transport.connected is True
    assert transport.alarms_cleared == 1
    assert transport.homed_count == 1
    assert transport.vel_scale == 0.3

    stages = []
    res_load = ctrl.execute_handover("LOAD_TO_AMR", "SLOT_A", feedback_cb=lambda s, p: stages.append((s, p)))
    assert res_load.success is True
    assert res_load.fail_code == "NONE"
    assert stages[0][0] == "APPROACH_PICK"
    assert stages[-1][0] == "DONE"

    res_ret = ctrl.execute_handover("RETURN_TO_SLOT", "SLOT_A")
    assert res_ret.success is True
    ctrl.shutdown()
    assert transport.connected is False


def test_dobot_estop_aborts_immediately() -> None:
    class HangingTransport(MockDobotTransport):
        def get_current_queued_index(self) -> int:
            return 0  # never advances

    transport = HangingTransport()
    ctrl = DobotHandoverController(
        mode="mock",
        poll_interval_s=0.01,
        handover_timeout_s=5.0,
        transport=transport,
    )
    ctrl.initialize()

    result_box = []
    t = threading.Thread(
        target=lambda: result_box.append(ctrl.execute_handover("LOAD_TO_AMR", "SLOT_B")),
        daemon=True,
    )
    t.start()
    threading.Event().wait(0.03)
    ctrl.set_estop(True)
    t.join(timeout=1.0)

    assert len(result_box) == 1
    assert result_box[0].success is False
    assert result_box[0].cancelled is True
    assert transport.force_stopped >= 1
