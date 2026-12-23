"""4-stage TurtleBot3 Waffle Pi precision docking loop (F-B18, F-B19).

Uses Stanley centerline cross-track steering + EMA noise smoothing + Slew-rate limiting
and Back-up Re-align retries to prevent differential-drive S-curve oscillation:
1. APPROACH: Curved centerline approach (dx > 100mm) steering onto marker centerline.
2. MARKER_ALIGN: Up to max_retries alignment/back-up passes (up to align_timeout_s per pass)
   to bring (dx, dy, dyaw) within (pos_tol_mm, yaw_tol_deg).
3. GUIDE_ENGAGE: Final forward seating check into physical alignment guide.
4. SETTLE_CHECK: Hold within tolerance for settle_ms -> DOCKED, else DOCK_TOL_EXCEED.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional, Protocol


@dataclass(frozen=True)
class MarkerObservation:
    visible: bool
    dx_mm: float
    dy_mm: float
    dyaw_deg: float

    @property
    def pos_err_mm(self) -> float:
        return math.hypot(self.dx_mm, self.dy_mm)

    @property
    def yaw_err_deg(self) -> float:
        return abs(self.dyaw_deg)


@dataclass(frozen=True)
class PrecisionDockOutcome:
    success: bool
    dock_pos_err_mm: float
    dock_yaw_err_deg: float
    retries_used: int
    step_ms: int
    fail_code: str


class DockPoseProvider(Protocol):
    """Provides current relative marker pose and executes bounded velocity commands."""

    def read_marker(self) -> Optional[MarkerObservation]: ...
    def send_cmd_vel(self, linear_x: float, angular_z: float) -> None: ...
    def stop(self) -> None: ...


class PrecisionDockController:
    """Smart differential-drive 4-stage precision docking controller."""

    def __init__(
        self,
        approach_vel_mps: float = 0.08,
        max_retries: int = 3,
        pos_tol_mm: float = 10.0,
        yaw_tol_deg: float = 3.0,
        settle_ms: int = 800,
        timeout_s: float = 30.0,
        tick_s: float = 0.05,
        target_dx_m: float = 0.30,
        align_timeout_s: float = 4.0,
        blind_abort_s: float = 0.5,
        ema_alpha: float = 0.55,
        monotonic_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
    ) -> None:
        self.approach_vel_mps = max(0.01, float(approach_vel_mps))
        self.max_retries = max(0, int(max_retries))
        self.pos_tol_mm = float(pos_tol_mm)
        self.yaw_tol_deg = float(yaw_tol_deg)
        self.settle_ms = max(0, int(settle_ms))
        self.timeout_s = float(timeout_s)
        self.tick_s = max(0.01, float(tick_s))
        self.target_dx_m = float(target_dx_m)
        self.align_timeout_s = max(0.2, float(align_timeout_s))
        self.blind_abort_s = max(0.0, float(blind_abort_s))
        self.ema_alpha = max(0.1, min(1.0, float(ema_alpha)))
        self._monotonic = monotonic_fn or time.monotonic
        self._sleep = sleep_fn or time.sleep
        self._cancel_event = threading.Event()

    def request_cancel(self) -> None:
        self._cancel_event.set()

    def _within_tolerance(self, obs: MarkerObservation) -> bool:
        return obs.pos_err_mm <= self.pos_tol_mm and obs.yaw_err_deg <= self.yaw_tol_deg

    def _compute_stanley_cmd(
        self,
        obs: MarkerObservation,
        prev_ang: float,
    ) -> tuple[float, float]:
        """Compute smooth differential-drive (linear_x, angular_z) using Stanley centerline tracking."""
        dx_m = obs.dx_mm / 1000.0
        dy_m = obs.dy_mm / 1000.0
        dyaw_rad = math.radians(obs.dyaw_deg)
        tz = dx_m + self.target_dx_m

        # Camera perpendicular offset from marker centerline (+ = robot is LEFT of centerline)
        e_lat = -(dy_m * math.cos(dyaw_rad) - tz * math.sin(dyaw_rad))

        if dx_m > 0.02:
            lin_x = min(self.approach_vel_mps, max(0.03, 0.25 * dx_m))
            cross_track = math.atan2(-3.2 * e_lat, max(0.08, dx_m))
            cross_track = max(-0.55, min(0.55, cross_track))
            desired_w = 2.2 * (dyaw_rad + cross_track)
        else:
            # Final pose polish at target_dx: adjust small dx and square up yaw
            lin_x = max(-0.04, min(0.04, 0.4 * dx_m)) if abs(obs.dx_mm) > 2.5 else 0.0
            desired_w = 2.0 * dyaw_rad if abs(obs.dyaw_deg) > 0.8 else 0.0

        desired_w = max(-0.35, min(0.35, desired_w))
        # Slew-rate limit angular velocity to prevent sudden snap oscillations
        max_dw = 0.08
        ang_z = max(prev_ang - max_dw, min(prev_ang + max_dw, desired_w))
        return lin_x, ang_z

    def execute(
        self,
        provider: DockPoseProvider,
        feedback_cb: Optional[Callable[[str, float, float, float], None]] = None,
    ) -> PrecisionDockOutcome:
        """Run the 4-stage docking loop and return PrecisionDockOutcome."""
        self._cancel_event.clear()
        started = self._monotonic()
        deadline = started + self.timeout_s
        retries_used = 0
        last_obs = MarkerObservation(visible=False, dx_mm=999.0, dy_mm=999.0, dyaw_deg=180.0)
        ema_obs: Optional[MarkerObservation] = None
        prev_ang = 0.0

        def _smooth(obs: MarkerObservation) -> MarkerObservation:
            nonlocal ema_obs
            if ema_obs is None:
                ema_obs = obs
            else:
                a = self.ema_alpha
                ema_obs = MarkerObservation(
                    visible=True,
                    dx_mm=a * obs.dx_mm + (1.0 - a) * ema_obs.dx_mm,
                    dy_mm=a * obs.dy_mm + (1.0 - a) * ema_obs.dy_mm,
                    dyaw_deg=a * obs.dyaw_deg + (1.0 - a) * ema_obs.dyaw_deg,
                )
            return ema_obs

        def _emit(stage: str, obs: MarkerObservation) -> None:
            if feedback_cb is not None:
                feedback_cb(stage, obs.dx_mm, obs.dy_mm, obs.dyaw_deg)

        def _elapsed_ms() -> int:
            return max(0, int(round((self._monotonic() - started) * 1000.0)))

        try:
            # Stage 1: APPROACH (curved centerline tracking down to dx_mm <= 100mm)
            missed_approach = 0
            max_blind_ticks = max(1, int(round(self.blind_abort_s / self.tick_s)))
            while True:
                if self._cancel_event.is_set() or self._monotonic() >= deadline:
                    provider.stop()
                    return PrecisionDockOutcome(
                        False, last_obs.pos_err_mm, last_obs.yaw_err_deg, retries_used, _elapsed_ms(), "COM_TIMEOUT"
                    )
                obs = provider.read_marker()
                if obs is not None and obs.visible:
                    missed_approach = 0
                    last_obs = obs
                    filt = _smooth(obs)
                    _emit("APPROACH", obs)
                    if obs.dx_mm <= 100.0:
                        break
                    lin_x, prev_ang = self._compute_stanley_cmd(filt, prev_ang)
                    provider.send_cmd_vel(lin_x, prev_ang)
                else:
                    # Never drive forward blindly when marker is lost; hold stationary then abort safely.
                    prev_ang = 0.0
                    provider.stop()
                    missed_approach += 1
                    if missed_approach > max_blind_ticks:
                        return PrecisionDockOutcome(
                            False,
                            last_obs.pos_err_mm,
                            last_obs.yaw_err_deg,
                            retries_used,
                            _elapsed_ms(),
                            "DOCK_TOL_EXCEED",
                        )
                self._sleep(self.tick_s)

            # Stage 2: MARKER_ALIGN (closed-loop align + back-up re-align retries)
            for attempt in range(self.max_retries + 1):
                pass_deadline = min(deadline, self._monotonic() + self.align_timeout_s)
                aligned = False
                align_streak = 0
                missed_ticks = 0
                while self._monotonic() < pass_deadline:
                    if self._cancel_event.is_set() or self._monotonic() >= deadline:
                        provider.stop()
                        return PrecisionDockOutcome(
                            False, last_obs.pos_err_mm, last_obs.yaw_err_deg, retries_used, _elapsed_ms(), "COM_TIMEOUT"
                        )
                    obs = provider.read_marker()
                    if obs is None or not obs.visible:
                        missed_ticks += 1
                        provider.stop()
                        if missed_ticks > 20:
                            return PrecisionDockOutcome(
                                False, last_obs.pos_err_mm, last_obs.yaw_err_deg, retries_used, _elapsed_ms(), "DOCK_TOL_EXCEED"
                            )
                        self._sleep(self.tick_s)
                        continue
                    missed_ticks = 0
                    last_obs = obs
                    filt = _smooth(obs)
                    _emit("MARKER_ALIGN", obs)
                    if filt.pos_err_mm <= (self.pos_tol_mm * 0.80) and filt.yaw_err_deg <= (self.yaw_tol_deg * 0.80):
                        align_streak += 1
                        if align_streak >= 3:
                            aligned = True
                            break
                    else:
                        align_streak = 0
                    lin_x, prev_ang = self._compute_stanley_cmd(filt, prev_ang)
                    provider.send_cmd_vel(lin_x, prev_ang)
                    self._sleep(self.tick_s)

                provider.stop()
                prev_ang = 0.0
                if aligned or attempt == self.max_retries:
                    break

                retries_used += 1
                # Back-up re-align if robot is close to wall with excessive lateral offset
                if last_obs.dx_mm < 50.0 and abs(last_obs.dy_mm) > self.pos_tol_mm:
                    backup_end = min(deadline, self._monotonic() + 1.5)
                    while self._monotonic() < backup_end:
                        if self._cancel_event.is_set():
                            break
                        obs_b = provider.read_marker()
                        if obs_b is not None and obs_b.visible:
                            last_obs = obs_b
                            if obs_b.dx_mm >= 180.0:
                                break
                        provider.send_cmd_vel(-0.06, 0.0)
                        self._sleep(self.tick_s)
                    provider.stop()

            # Stage 3: GUIDE_ENGAGE
            obs = provider.read_marker()
            if obs is not None and obs.visible:
                last_obs = obs
            _emit("GUIDE_ENGAGE", last_obs)
            if not self._within_tolerance(last_obs):
                provider.send_cmd_vel(self.approach_vel_mps * 0.5, 0.0)
                self._sleep(self.tick_s)
                provider.stop()

            # Stage 4: SETTLE_CHECK (must hold smoothed pose within tolerance for settle_ms)
            settle_start = self._monotonic()
            settle_target_s = self.settle_ms / 1000.0
            settle_missed = 0
            while True:
                if self._cancel_event.is_set() or self._monotonic() >= deadline:
                    provider.stop()
                    return PrecisionDockOutcome(
                        False, last_obs.pos_err_mm, last_obs.yaw_err_deg, retries_used, _elapsed_ms(), "COM_TIMEOUT"
                    )
                obs = provider.read_marker()
                if obs is None or not obs.visible:
                    settle_missed += 1
                    if settle_missed > 10:
                        return PrecisionDockOutcome(
                            False, last_obs.pos_err_mm, last_obs.yaw_err_deg, retries_used, _elapsed_ms(), "DOCK_TOL_EXCEED"
                        )
                    self._sleep(self.tick_s)
                    continue
                settle_missed = 0
                last_obs = obs
                filt = _smooth(obs)
                _emit("SETTLE_CHECK", filt)
                if not self._within_tolerance(filt):
                    return PrecisionDockOutcome(
                        False, filt.pos_err_mm, filt.yaw_err_deg, retries_used, _elapsed_ms(), "DOCK_TOL_EXCEED"
                    )
                if (self._monotonic() - settle_start) >= settle_target_s:
                    return PrecisionDockOutcome(
                        True, filt.pos_err_mm, filt.yaw_err_deg, retries_used, _elapsed_ms(), "NONE"
                    )
                self._sleep(self.tick_s)
        finally:
            provider.stop()


# ------------------------------------------------------------------------------
# Verified Real-TB3 Hybrid 2-Stage Wheel-Frame Geometric Docking (imp1, 2026-12-22)
# - Avoids in-place rotation inside 03a/03b wheel-flank guides by aligning at
#   open-floor staging point S (pre_guide_dx_m = 0.180m, +14mm clear at ±25°).
# - Compensates measured camera-to-wheel yaw slope (alpha = asin(slope)).
# - Stage 2 drives straight into guide with gentle live lateral visual trim
#   (max ±0.045 rad/s, ZERO in-place rotation).
# - Live result (5/5, 1 pass): err_ref mean=1.02mm max=1.61mm yaw=0.81°.
# ------------------------------------------------------------------------------


@dataclass(frozen=True)
class TwoStageDockConfig:
    l_cam_m: float = 0.076
    target_dx_m: float = 0.19869     # 2026-12-23 coupled watermark with Dobot TB3_DOCK [12.51,210.50,131.43] (n=20)
    ref_dy_m: float = -0.00310       # 2026-12-23 coupled watermark (std=0.022mm)
    ref_dyaw_deg: float = -1.19      # 2026-12-23 coupled watermark (std=0.201deg)
    slope: float = 0.02830           # d(dy_cam)/d(forward_m) = sin(alpha)
    pre_guide_dx_m: float = 0.180
    stage_dx_tol_mm: float = 12.0
    stage_dy_tol_mm: float = 5.0
    stage_yaw_tol_deg: float = 2.0
    final_pos_tol_mm: float = 10.0
    final_yaw_tol_deg: float = 3.0
    max_stage_passes: int = 3
    turn_deadband_deg: float = 0.25
    visual_trim_max_radps: float = 0.045
    visual_trim_k_lat: float = 4.0
    visual_trim_k_hdg: float = 0.8


def wheel_lat_err_m(dx_m: float, dy_cam_m: float, cfg: TwoStageDockConfig) -> float:
    """Lateral error (m) relative to straight-in wheel path toward (dx=0, dy=ref_dy_m)."""
    return dy_cam_m - (cfg.ref_dy_m - dx_m * cfg.slope)


def compute_goal_axle_pose(
    dx_m: float,
    dy_cam_m: float,
    dyaw_cam_deg: float,
    goal_dx_from_park_m: float,
    cfg: TwoStageDockConfig,
) -> tuple[float, float, float]:
    """Compute exact (gx, gy, g_yaw_rad) of base_footprint in robot wheel frame."""
    alpha = math.asin(max(-0.5, min(0.5, cfg.slope)))
    ca, sa = math.cos(alpha), math.sin(alpha)
    psi = math.radians(dyaw_cam_deg - cfg.ref_dyaw_deg)

    tz = cfg.target_dx_m + dx_m
    mx_w = cfg.l_cam_m + tz * ca - dy_cam_m * sa
    my_w = tz * sa + dy_cam_m * ca

    goal_tz = cfg.target_dx_m + goal_dx_from_park_m
    goal_dy_cam = cfg.ref_dy_m - goal_dx_from_park_m * cfg.slope
    g_mx_w = cfg.l_cam_m + goal_tz * ca - goal_dy_cam * sa
    g_my_w = goal_tz * sa + goal_dy_cam * ca

    gx = mx_w - (g_mx_w * math.cos(psi) - g_my_w * math.sin(psi))
    gy = my_w - (g_mx_w * math.sin(psi) + g_my_w * math.cos(psi))
    return gx, gy, psi


def compute_visual_trim_omega(
    dx_m: float,
    dy_cam_m: float,
    heading_err_rad: float,
    cfg: TwoStageDockConfig,
) -> float:
    """Compute bounded steering trim during Stage 2 straight-in drive (zero in-place spin)."""
    lat_err = wheel_lat_err_m(dx_m, dy_cam_m, cfg)
    w = cfg.visual_trim_k_lat * lat_err + cfg.visual_trim_k_hdg * heading_err_rad
    lim = abs(cfg.visual_trim_max_radps)
    return max(-lim, min(lim, w))


def plan_stage1_maneuver(
    dx_m: float,
    dy_cam_m: float,
    dyaw_cam_deg: float,
    cfg: TwoStageDockConfig,
) -> tuple[float, float, float]:
    """Return (turn1_rad, drive_m, turn2_rad) for Stage 1 open-floor alignment at pre_guide_dx_m."""
    gx, gy, g_yaw = compute_goal_axle_pose(dx_m, dy_cam_m, dyaw_cam_deg, cfg.pre_guide_dx_m, cfg)
    drive_m = math.hypot(gx, gy)
    turn1 = math.atan2(gy, gx)
    turn2 = math.atan2(math.sin(g_yaw - turn1), math.cos(g_yaw - turn1))
    return turn1, drive_m, turn2
