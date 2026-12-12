"""Unit tests for 4-stage PrecisionDockController (F-B18, F-B19)."""

from __future__ import annotations

from typing import List, Optional

from bearing_logistics_py.precision_dock_core import (
    MarkerObservation,
    PrecisionDockController,
)


class ScriptedDockProvider:
    def __init__(self, observations: List[Optional[MarkerObservation]]) -> None:
        self._obs = list(observations)
        self.cmd_history = []
        self.stops = 0

    def read_marker(self) -> Optional[MarkerObservation]:
        if len(self._obs) > 1:
            return self._obs.pop(0)
        return self._obs[0]

    def send_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        self.cmd_history.append((linear_x, angular_z))

    def stop(self) -> None:
        self.stops += 1


class StepClock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t

    def sleep(self, sec: float) -> None:
        self.t += sec


def test_precision_dock_four_stages_success() -> None:
    clock = StepClock()
    ctrl = PrecisionDockController(
        approach_vel_mps=0.08,
        max_retries=3,
        pos_tol_mm=10.0,
        yaw_tol_deg=3.0,
        settle_ms=100,
        tick_s=0.05,
        monotonic_fn=clock,
        sleep_fn=clock.sleep,
    )
    provider = ScriptedDockProvider(
        [
            MarkerObservation(True, 200.0, 5.0, 2.0),  # APPROACH step 1
            MarkerObservation(True, 100.0, 4.0, 1.5),  # APPROACH done (<=120mm)
            MarkerObservation(True, 14.0, 4.0, 1.5),   # MARKER_ALIGN attempt 0 (out of tol)
            MarkerObservation(True, 4.0, 2.0, 0.8),    # MARKER_ALIGN attempt 1 (within tol)
            MarkerObservation(True, 4.0, 2.0, 0.8),    # GUIDE_ENGAGE + SETTLE_CHECK
        ]
    )
    stages = []
    res = ctrl.execute(provider, feedback_cb=lambda st, dx, dy, dyaw: stages.append(st))
    assert res.success is True
    assert res.fail_code == "NONE"
    assert res.retries_used == 1
    assert res.dock_pos_err_mm <= 10.0
    assert res.dock_yaw_err_deg <= 3.0
    assert "APPROACH" in stages
    assert "MARKER_ALIGN" in stages
    assert "GUIDE_ENGAGE" in stages
    assert "SETTLE_CHECK" in stages


def test_precision_dock_tol_exceed() -> None:
    clock = StepClock()
    ctrl = PrecisionDockController(
        max_retries=2,
        pos_tol_mm=10.0,
        yaw_tol_deg=3.0,
        settle_ms=100,
        tick_s=0.05,
        monotonic_fn=clock,
        sleep_fn=clock.sleep,
    )
    provider = ScriptedDockProvider(
        [
            MarkerObservation(True, 80.0, 20.0, 6.0),  # stays out of tol
        ]
    )
    res = ctrl.execute(provider)
    assert res.success is False
    assert res.fail_code == "DOCK_TOL_EXCEED"
    assert res.retries_used == 2
