"""Unit tests for TB3-to-Dobot rigid-body parking compensation."""

from __future__ import annotations

import math

from bearing_logistics_py.dobot_dock_comp import (
    DockCompensationConfig,
    compute_dobot_dock_compensation,
)


def test_zero_error_at_calibrated_reference() -> None:
    cfg = DockCompensationConfig()
    res = compute_dobot_dock_compensation(0.0, cfg.ref_dy_m * 1000.0, cfg.ref_dyaw_deg, cfg)
    assert res.safe is True
    assert abs(res.dx_dobot_mm) < 1e-6
    assert abs(res.dy_dobot_mm) < 1e-6
    assert abs(res.dr_deg) < 1e-6


def test_pure_back_shift_maps_along_minus_tb3_forward() -> None:
    cfg = DockCompensationConfig(slope=0.0, tb3_to_dobot_yaw_deg=0.0, ref_dy_m=0.0, ref_dyaw_deg=0.0)
    # TB3 stopped 4mm farther back from marker -> deck shifts -4mm in TB3 +X -> -4mm in Dobot X
    res = compute_dobot_dock_compensation(4.0, 0.0, 0.0, cfg)
    assert res.safe is True
    assert math.isclose(res.deck_shift_x_tb3_mm, -4.0, abs_tol=1e-6)
    assert math.isclose(res.deck_shift_y_tb3_mm, 0.0, abs_tol=1e-6)
    assert math.isclose(res.dx_dobot_mm, -4.0, abs_tol=1e-6)
    assert math.isclose(res.dy_dobot_mm, 0.0, abs_tol=1e-6)

    # Also verify rotation helper works for non-zero mounting angles (e.g. -90 deg)
    cfg90 = DockCompensationConfig(slope=0.0, tb3_to_dobot_yaw_deg=-90.0, ref_dy_m=0.0, ref_dyaw_deg=0.0)
    res90 = compute_dobot_dock_compensation(4.0, 0.0, 0.0, cfg90)
    assert math.isclose(res90.dx_dobot_mm, 0.0, abs_tol=1e-6)
    assert math.isclose(res90.dy_dobot_mm, 4.0, abs_tol=1e-6)


def test_yaw_lever_arm_shifts_deck_center() -> None:
    cfg = DockCompensationConfig(slope=0.0, tb3_to_dobot_yaw_deg=0.0, ref_dy_m=0.0, ref_dyaw_deg=0.0, lever_gain=1.0)
    # Distance from deck center (0.0042) to marker (0.076 + 0.19808 = 0.27408) is ~0.26988m
    res = compute_dobot_dock_compensation(0.0, 0.0, 1.0, cfg)
    assert res.safe is True
    assert math.isclose(res.dr_deg, 1.0, abs_tol=1e-6)
    expected_y_mm = -((cfg.l_cam_m + cfg.target_dx_m - cfg.deck_center_x_m) * math.sin(math.radians(1.0)) * 1000.0)
    assert math.isclose(res.deck_shift_y_tb3_mm, expected_y_mm, abs_tol=0.05)


def test_default_linear_mode_avoids_lever_amplification() -> None:
    # Real 2026-12-23 demo_full_6slot RETURN pose: raw=(-0.69, -1.67mm, -2.04deg)
    # Default lever_gain=0.0 tracks safe linear dx/dy without +/-7mm PnP yaw lever spikes.
    cfg = DockCompensationConfig()
    res = compute_dobot_dock_compensation(-0.69, -1.67, -2.04, cfg)
    assert res.safe is True
    assert abs(res.dy_dobot_mm) < 2.0
    assert math.isclose(res.dr_deg, -0.85, abs_tol=1e-6)

    # Also verify lever_gain=1.0 applies full rigid-body lever arm when explicitly enabled
    cfg_lev = DockCompensationConfig(tb3_to_dobot_yaw_deg=180.0, lever_gain=1.0)
    res_lev = compute_dobot_dock_compensation(-0.69, -1.67, -2.04, cfg_lev)
    assert abs(res_lev.dy_dobot_mm) > 2.5


def test_yesterday_real_int5_pose_compensation() -> None:
    # Yesterday int5_20261222_180543: dx=-0.45mm, dy=0.01mm, yaw_err=0.94deg
    cfg = DockCompensationConfig()
    res = compute_dobot_dock_compensation(-0.45, 0.01, cfg.ref_dyaw_deg + 0.94, cfg)
    assert res.safe is True
    assert abs(res.dx_dobot_mm) < cfg.max_xy_comp_mm
    assert abs(res.dy_dobot_mm) < cfg.max_xy_comp_mm
    assert math.isclose(res.dr_deg, 0.94, abs_tol=1e-6)


def test_safety_clamp_rejects_excessive_xy_and_yaw() -> None:
    cfg = DockCompensationConfig(max_xy_comp_mm=12.0, max_yaw_comp_deg=5.0, lever_gain=1.0)
    bad_xy = compute_dobot_dock_compensation(20.0, 0.0, cfg.ref_dyaw_deg, cfg)
    assert bad_xy.safe is False
    assert "XY compensation" in bad_xy.reason

    bad_yaw = compute_dobot_dock_compensation(0.0, cfg.ref_dy_m * 1000.0, cfg.ref_dyaw_deg + 8.0, cfg)
    assert bad_yaw.safe is False
    assert "Yaw compensation" in bad_yaw.reason
