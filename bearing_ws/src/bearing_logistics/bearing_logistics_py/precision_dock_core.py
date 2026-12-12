"""4-stage TurtleBot3 Waffle Pi precision docking loop (F-B18, F-B19).

Stages (matching PrecisionDock.action):
1. APPROACH: Decelerated approach up to dock_approach_vel (0.08 m/s) until marker visible.
2. MARKER_ALIGN: Up to max_retries (3) relative pose corrections using front-camera ArUco (dx, dy, dyaw).
3. GUIDE_ENGAGE: Final forward engagement into physical alignment guide / chamfer.
4. SETTLE_CHECK: Confirm |pos_err| <= pos_tol_mm (10.0mm) and |yaw_err| <= yaw_tol_deg (3.0deg)
   for settle_ms (800ms) -> DOCKED, else DOCK_TOL_EXCEED.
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
    """Deterministic 4-stage precision docking controller (ROS-independent core)."""

    def __init__(
        self,
        approach_vel_mps: float = 0.08,
        max_retries: int = 3,
        pos_tol_mm: float = 10.0,
        yaw_tol_deg: float = 3.0,
        settle_ms: int = 800,
        timeout_s: float = 30.0,
        tick_s: float = 0.05,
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
        self._monotonic = monotonic_fn or time.monotonic
        self._sleep = sleep_fn or time.sleep
        self._cancel_event = threading.Event()

    def request_cancel(self) -> None:
        self._cancel_event.set()

    def _within_tolerance(self, obs: MarkerObservation) -> bool:
        return obs.pos_err_mm <= self.pos_tol_mm and obs.yaw_err_deg <= self.yaw_tol_deg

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

        def _emit(stage: str, obs: MarkerObservation) -> None:
            if feedback_cb is not None:
                feedback_cb(stage, obs.dx_mm, obs.dy_mm, obs.dyaw_deg)

        def _elapsed_ms() -> int:
            return max(0, int(round((self._monotonic() - started) * 1000.0)))

        try:
            # Stage 1: APPROACH
            while True:
                if self._cancel_event.is_set() or self._monotonic() >= deadline:
                    provider.stop()
                    return PrecisionDockOutcome(
                        False, last_obs.pos_err_mm, last_obs.yaw_err_deg, retries_used, _elapsed_ms(), "COM_TIMEOUT"
                    )
                obs = provider.read_marker()
                if obs is not None and obs.visible:
                    last_obs = obs
                    _emit("APPROACH", obs)
                    if obs.dx_mm <= 120.0:
                        provider.stop()
                        break
                    provider.send_cmd_vel(self.approach_vel_mps, 0.0)
                else:
                    provider.send_cmd_vel(self.approach_vel_mps * 0.5, 0.0)
                self._sleep(self.tick_s)

            # Stage 2: MARKER_ALIGN (up to max_retries corrections)
            for attempt in range(self.max_retries + 1):
                if self._cancel_event.is_set() or self._monotonic() >= deadline:
                    provider.stop()
                    return PrecisionDockOutcome(
                        False, last_obs.pos_err_mm, last_obs.yaw_err_deg, retries_used, _elapsed_ms(), "COM_TIMEOUT"
                    )
                obs = provider.read_marker()
                if obs is None or not obs.visible:
                    provider.stop()
                    return PrecisionDockOutcome(
                        False, last_obs.pos_err_mm, last_obs.yaw_err_deg, retries_used, _elapsed_ms(), "DOCK_TOL_EXCEED"
                    )
                last_obs = obs
                _emit("MARKER_ALIGN", obs)
                if self._within_tolerance(obs):
                    break
                if attempt == self.max_retries:
                    break
                retries_used += 1
                # Proportional bounded correction
                lin_x = max(-self.approach_vel_mps, min(self.approach_vel_mps, obs.dx_mm * 0.001))
                ang_z = max(-0.35, min(0.35, math.radians(obs.dyaw_deg) * 1.2 + obs.dy_mm * 0.002))
                provider.send_cmd_vel(lin_x, ang_z)
                self._sleep(self.tick_s)
            provider.stop()

            # Stage 3: GUIDE_ENGAGE
            obs = provider.read_marker()
            if obs is not None and obs.visible:
                last_obs = obs
            _emit("GUIDE_ENGAGE", last_obs)
            if not self._within_tolerance(last_obs):
                # Gentle final push into chamfered physical guide
                provider.send_cmd_vel(self.approach_vel_mps * 0.5, 0.0)
                self._sleep(self.tick_s)
                provider.stop()

            # Stage 4: SETTLE_CHECK (must stay within tolerance for settle_ms)
            settle_start = self._monotonic()
            settle_target_s = self.settle_ms / 1000.0
            while True:
                if self._cancel_event.is_set() or self._monotonic() >= deadline:
                    provider.stop()
                    return PrecisionDockOutcome(
                        False, last_obs.pos_err_mm, last_obs.yaw_err_deg, retries_used, _elapsed_ms(), "COM_TIMEOUT"
                    )
                obs = provider.read_marker()
                if obs is None or not obs.visible:
                    return PrecisionDockOutcome(
                        False, last_obs.pos_err_mm, last_obs.yaw_err_deg, retries_used, _elapsed_ms(), "DOCK_TOL_EXCEED"
                    )
                last_obs = obs
                _emit("SETTLE_CHECK", obs)
                if not self._within_tolerance(obs):
                    return PrecisionDockOutcome(
                        False, obs.pos_err_mm, obs.yaw_err_deg, retries_used, _elapsed_ms(), "DOCK_TOL_EXCEED"
                    )
                if (self._monotonic() - settle_start) >= settle_target_s:
                    return PrecisionDockOutcome(
                        True, obs.pos_err_mm, obs.yaw_err_deg, retries_used, _elapsed_ms(), "NONE"
                    )
                self._sleep(self.tick_s)
        finally:
            provider.stop()
