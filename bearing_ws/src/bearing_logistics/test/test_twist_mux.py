"""Unit tests for TwistMuxCore (F-B15b): priority E-Stop > dock > nav & velocity clamping."""

from __future__ import annotations

from bearing_logistics_py.twist_mux_core import TwistMuxCore


def test_priority_estop_over_dock_over_nav_and_clamping() -> None:
    now = [10.0]
    mux = TwistMuxCore(
        max_linear_vel=0.15,
        max_angular_vel=0.50,
        source_timeout_s=0.50,
        monotonic_fn=lambda: now[0],
    )

    # Idle -> zero
    cmd, src = mux.compute_output()
    assert src == "IDLE_ZERO"
    assert cmd.linear_x == 0.0 and cmd.angular_z == 0.0

    # Nav2 command clamped to 0.15 m/s and 0.50 rad/s
    mux.update_nav_cmd(0.40, -1.20)
    cmd, src = mux.compute_output()
    assert src == "NAV"
    assert cmd.linear_x == 0.15 and cmd.angular_z == -0.50

    # Docking command preempts Nav2
    mux.update_dock_cmd(0.06, 0.20)
    cmd, src = mux.compute_output()
    assert src == "DOCK"
    assert cmd.linear_x == 0.06 and cmd.angular_z == 0.20

    # Global E-Stop overrides both dock and nav immediately
    mux.set_estop(True)
    mux.update_dock_cmd(0.08, 0.10)
    cmd, src = mux.compute_output()
    assert src == "ESTOP_LOCK"
    assert cmd.linear_x == 0.0 and cmd.angular_z == 0.0

    # Release E-Stop + advance time past source timeout -> safe zero
    mux.set_estop(False)
    now[0] += 0.60
    cmd, src = mux.compute_output()
    assert src == "IDLE_ZERO"
    assert cmd.linear_x == 0.0 and cmd.angular_z == 0.0
