"""Shared tray-only release policy. No motor, clock or calibration side effects on import."""
from math import isfinite
from time import monotonic, sleep

from .settings import BENCH


def _positive(value):
    return type(value) in (int, float) and isfinite(value) and value > 0


HOLD_MS = BENCH['tray_control']['pre_release_hold_ms']
MAX_XY_ERROR_MM = BENCH['tray_control']['max_xy_error_mm']
if type(HOLD_MS) is not int or HOLD_MS <= 0 or not _positive(MAX_XY_ERROR_MM):
    raise ValueError('Invalid tray release profile')


def check_xy_error_mm(value):
    """Measured upper bound including uncertainty. Zero is not a field measurement."""
    if not _positive(value) or value > MAX_XY_ERROR_MM:
        raise ValueError(f'Tray radial error must be in (0, {MAX_XY_ERROR_MM}] mm')
    return float(value)


def wait_for_release(check, deadline, *, clock=monotonic, pause=sleep):
    """Hold the confirmed low pose. Poll the live interlock until the last instant."""
    check()
    end = clock() + HOLD_MS / 1000
    if not end < deadline:
        raise TimeoutError('Insufficient action time for tray release')
    while True:
        check()
        now = clock()
        if not now < deadline:
            raise TimeoutError('Action expired before tray release')
        if now >= end:
            return
        # Short slices keep cancellation responsive even on a stationary arm.
        pause(min(end-now, HOLD_MS/10000))


def release_steps(step_s):
    """Translate the same release hold to integral steps without rounding down."""
    from math import ceil
    if not _positive(step_s):
        raise ValueError('Invalid physics step')
    return ceil(HOLD_MS / (1000 * step_s))
