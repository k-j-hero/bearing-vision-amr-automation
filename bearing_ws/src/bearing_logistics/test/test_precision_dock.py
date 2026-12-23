"""Unit tests for 4-stage PrecisionDockController (F-B18, F-B19)."""

from __future__ import annotations

import math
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


class KinematicDockProvider:
    """2D differential-drive simulator verifying curved Stanley convergence."""

    def __init__(self, x0: float, y0: float, yaw0_deg: float, dt: float = 0.05) -> None:
        self.x = x0
        self.y = y0
        self.yaw = math.radians(yaw0_deg)
        self.dt = dt
        self.target_x = 0.70
        self.target_dx = 0.30

    def read_marker(self) -> Optional[MarkerObservation]:
        cam_x = self.x + 0.073 * math.cos(self.yaw)
        cam_y = self.y + 0.073 * math.sin(self.yaw)
        wx = self.target_x - cam_x
        wy = 0.0 - cam_y
        tz = wx * math.cos(self.yaw) + wy * math.sin(self.yaw)
        dy_m = -wx * math.sin(self.yaw) + wy * math.cos(self.yaw)
        return MarkerObservation(
            visible=True,
            dx_mm=(tz - self.target_dx) * 1000.0,
            dy_mm=dy_m * 1000.0,
            dyaw_deg=math.degrees(-self.yaw),
        )

    def send_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        self.x += linear_x * math.cos(self.yaw) * self.dt
        self.y += linear_x * math.sin(self.yaw) * self.dt
        self.yaw += angular_z * self.dt

    def stop(self) -> None:
        pass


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
            MarkerObservation(True, 90.0, 4.0, 1.5),   # APPROACH done (<=100mm)
            MarkerObservation(True, 14.0, 4.0, 1.5),   # MARKER_ALIGN converges
            MarkerObservation(True, 4.0, 2.0, 0.8),    # within tol
            MarkerObservation(True, 4.0, 2.0, 0.8),    # GUIDE_ENGAGE + SETTLE_CHECK
        ]
    )
    stages = []
    res = ctrl.execute(provider, feedback_cb=lambda st, dx, dy, dyaw: stages.append(st))
    assert res.success is True
    assert res.fail_code == "NONE"
    assert res.dock_pos_err_mm <= 10.0
    assert res.dock_yaw_err_deg <= 3.0
    assert "APPROACH" in stages
    assert "MARKER_ALIGN" in stages
    assert "GUIDE_ENGAGE" in stages
    assert "SETTLE_CHECK" in stages


def test_precision_dock_kinematic_stanley_converges() -> None:
    clock = StepClock()
    ctrl = PrecisionDockController(
        approach_vel_mps=0.08,
        max_retries=3,
        pos_tol_mm=10.0,
        yaw_tol_deg=3.0,
        settle_ms=400,
        timeout_s=25.0,
        tick_s=0.05,
        align_timeout_s=10.0,
        monotonic_fn=clock,
        sleep_fn=clock.sleep,
    )
    provider = KinematicDockProvider(x0=0.0, y0=0.03, yaw0_deg=4.58)
    res = ctrl.execute(provider)
    assert res.success is True
    assert res.fail_code == "NONE"
    assert res.dock_pos_err_mm <= 10.0
    assert res.dock_yaw_err_deg <= 3.0


def test_precision_dock_tol_exceed() -> None:
    clock = StepClock()
    ctrl = PrecisionDockController(
        max_retries=2,
        pos_tol_mm=10.0,
        yaw_tol_deg=3.0,
        settle_ms=100,
        tick_s=0.05,
        align_timeout_s=0.25,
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


def test_precision_dock_stops_immediately_when_marker_missing() -> None:
    clock = StepClock()
    ctrl = PrecisionDockController(
        approach_vel_mps=0.08,
        max_retries=2,
        pos_tol_mm=10.0,
        yaw_tol_deg=3.0,
        settle_ms=100,
        tick_s=0.05,
        blind_abort_s=0.25,
        monotonic_fn=clock,
        sleep_fn=clock.sleep,
    )
    provider = ScriptedDockProvider([None])
    res = ctrl.execute(provider)
    assert res.success is False
    assert res.fail_code == "DOCK_TOL_EXCEED"
    # Never sends positive forward motion when marker is invisible
    assert all(lin <= 0.0 for lin, _ang in provider.cmd_history)
    assert provider.stops >= 1


def test_two_stage_wheel_frame_math_and_visual_trim_bounds() -> None:
    from bearing_logistics_py.precision_dock_core import (
        TwoStageDockConfig,
        compute_goal_axle_pose,
        compute_visual_trim_omega,
        plan_stage1_maneuver,
        wheel_lat_err_m,
    )

    cfg = TwoStageDockConfig()
    # Verified live parked & -220mm straight-reverse points (2026-12-22):
    assert abs(wheel_lat_err_m(0.00042, -0.00296, cfg) * 1000.0) < 0.2
    assert abs(wheel_lat_err_m(0.22003, -0.00913, cfg) * 1000.0) < 0.2

    # At ideal Stage S pose (dx=pre_guide_dx_m, dy=ref_dy - dx*slope, dyaw=ref_dyaw), goal delta = ~0
    dy_s = cfg.ref_dy_m - cfg.pre_guide_dx_m * cfg.slope
    gx, gy, psi = compute_goal_axle_pose(cfg.pre_guide_dx_m, dy_s, cfg.ref_dyaw_deg, cfg.pre_guide_dx_m, cfg)
    assert abs(gx) < 1e-4 and abs(gy) < 1e-4 and abs(psi) < 1e-6

    # Left offset (+40mm) -> marker appears shifted right (-40mm) -> turn right first (t1 < 0) then left (t2 > 0)
    t1, d, t2 = plan_stage1_maneuver(0.340, cfg.ref_dy_m - 0.340 * cfg.slope - 0.040, cfg.ref_dyaw_deg, cfg)
    assert d > 0.15 and t1 < 0.0 and t2 > 0.0

    # Stage 2 visual trim stays strictly bounded within ±visual_trim_max_radps
    assert compute_visual_trim_omega(0.10, +0.050, 0.5, cfg) == cfg.visual_trim_max_radps
    assert compute_visual_trim_omega(0.10, -0.050, -0.5, cfg) == -cfg.visual_trim_max_radps
    # Positive lat_err (marker LEFT) -> positive omega (steer LEFT)
    assert compute_visual_trim_omega(0.10, cfg.ref_dy_m - 0.10 * cfg.slope + 0.005, 0.0, cfg) > 0.0
