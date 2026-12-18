"""Unit tests for DobotHandoverController (F-B10~F-B13)."""

from __future__ import annotations

import threading

from bearing_logistics_py.dobot_adapter import (
    DobotHandoverController,
    GazeboTrajectoryDobotTransport,
    MockDobotTransport,
    PyDobotPlusTransport,
    calc_dobot_fk_mm,
    calc_dobot_ik_rad,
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


def test_dobot_analytical_ik_fk_accuracy_on_cell_waypoints() -> None:
    targets = [
        (195.0, -70.0, 210.0),   # SLOT_A pick/place
        (195.0, -70.0, 250.0),   # SLOT_A approach +40mm
        (195.0, 70.0, 210.0),    # SLOT_B pick/place
        (-30.0, 245.0, 230.0),   # TB3 deck release
        (-30.0, 245.0, 270.0),   # TB3 deck approach +40mm
    ]
    for tx, ty, tz in targets:
        j1, j2, j3, j4 = calc_dobot_ik_rad(tx, ty, tz)
        assert abs((j2 + j3 + j4) - (3.141592653589793 * 0.5)) < 1e-6
        fx, fy, fz = calc_dobot_fk_mm(j1, j2, j3)
        assert abs(fx - tx) < 0.05
        assert abs(fy - ty) < 0.05
        assert abs(fz - tz) < 0.05


def test_gazebo_trajectory_transport_executes_load_and_cancels_on_estop() -> None:
    dispatched = []
    grip_events = []
    cancelled = [0]

    def _send_traj(positions, duration_s, on_done) -> None:
        dispatched.append((list(positions), duration_s))
        on_done(True)

    transport = GazeboTrajectoryDobotTransport(
        send_traj_fn=_send_traj,
        cancel_traj_fn=lambda: cancelled.__setitem__(0, cancelled[0] + 1),
        on_grip_fn=lambda closed: grip_events.append(closed),
    )
    ctrl = DobotHandoverController(
        mode="sim",
        vel_scale=0.3,
        acc_scale=0.3,
        poll_interval_s=0.01,
        transport=transport,
        sleep_fn=lambda _: None,
    )
    ctrl.initialize()
    res = ctrl.execute_handover("LOAD_TO_AMR", "SLOT_A")
    assert res.success is True
    assert grip_events == [True, False]
    # 1 init home + 6 PTP moves + 2 suction commands + 1 final FOV-clear home return = 10 points (4-DOF)
    assert len(dispatched) == 10
    assert all(len(pos) == 4 for pos, _ in dispatched)

    ctrl.set_estop(True)
    assert cancelled[0] >= 1


def test_real_transport_routes_suction_and_gripper_commands() -> None:
    calls = []

    class _FakeDev:
        def suck(self, enable: bool, wait: bool = True) -> int:
            calls.append(("suck", enable, wait))
            return 1

        def grip(self, enable: bool, wait: bool = True) -> int:
            calls.append(("grip", enable, wait))
            return 2

    t_suc = PyDobotPlusTransport(end_effector="suction")
    t_suc._device = _FakeDev()
    assert t_suc.enqueue_grip(True) == 1
    assert t_suc.enqueue_grip(False) == 1

    t_grp = PyDobotPlusTransport(end_effector="gripper")
    t_grp._device = _FakeDev()
    assert t_grp.enqueue_grip(True) == 2

    assert calls == [
        ("suck", True, False),
        ("suck", False, False),
        ("grip", True, False),
    ]


