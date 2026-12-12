"""Pure-Python priority arbiter & velocity clamper for Waffle Pi /cmd_vel (F-B15b)."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional, Tuple


@dataclass(frozen=True)
class TwistCmd:
    linear_x: float = 0.0
    angular_z: float = 0.0


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, float(value)))


class TwistMuxCore:
    """Enforces priority: /cell/emergency_stop (lock) > /cmd_vel_dock > /cmd_vel_nav."""

    def __init__(
        self,
        max_linear_vel: float = 0.15,
        max_angular_vel: float = 0.50,
        source_timeout_s: float = 0.50,
        monotonic_fn: Optional[Callable[[], float]] = None,
    ) -> None:
        if max_linear_vel <= 0 or max_angular_vel <= 0:
            raise ValueError("Velocity limits must be positive")
        self._lock = threading.Lock()
        self._max_lin = float(max_linear_vel)
        self._max_ang = float(max_angular_vel)
        self._timeout_s = float(source_timeout_s)
        self._monotonic = monotonic_fn or time.monotonic

        self._estop_locked: bool = False
        self._dock_cmd: Optional[Tuple[TwistCmd, float]] = None
        self._nav_cmd: Optional[Tuple[TwistCmd, float]] = None

    def set_estop(self, active: bool) -> None:
        with self._lock:
            self._estop_locked = bool(active)

    @property
    def estop_locked(self) -> bool:
        with self._lock:
            return self._estop_locked

    def update_dock_cmd(self, linear_x: float, angular_z: float) -> None:
        with self._lock:
            self._dock_cmd = (TwistCmd(linear_x, angular_z), self._monotonic())

    def update_nav_cmd(self, linear_x: float, angular_z: float) -> None:
        with self._lock:
            self._nav_cmd = (TwistCmd(linear_x, angular_z), self._monotonic())

    def compute_output(self) -> Tuple[TwistCmd, str]:
        """Return (clamped_cmd, active_source_label) for publishing on /cmd_vel."""
        with self._lock:
            if self._estop_locked:
                return TwistCmd(0.0, 0.0), "ESTOP_LOCK"

            now = self._monotonic()
            if self._dock_cmd is not None:
                cmd, ts = self._dock_cmd
                if (now - ts) <= self._timeout_s:
                    return self._apply_limits(cmd), "DOCK"

            if self._nav_cmd is not None:
                cmd, ts = self._nav_cmd
                if (now - ts) <= self._timeout_s:
                    return self._apply_limits(cmd), "NAV"

            return TwistCmd(0.0, 0.0), "IDLE_ZERO"

    def _apply_limits(self, cmd: TwistCmd) -> TwistCmd:
        return TwistCmd(
            linear_x=_clamp(cmd.linear_x, self._max_lin),
            angular_z=_clamp(cmd.angular_z, self._max_ang),
        )
