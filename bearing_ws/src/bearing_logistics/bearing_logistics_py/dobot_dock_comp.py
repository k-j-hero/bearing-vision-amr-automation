"""Pure-Python TB3-to-Dobot rigid-body parking compensation (zero hardware/ROS deps).

When TB3 Waffle Pi stops at the docking bay with a small residual marker error
(dx_mm, dy_mm, dyaw_deg) relative to the calibrated parked reference, this module
computes the exact shift of the **tray deck center** (not just the front camera!)
and maps it into Dobot Magician base-frame offsets (dX_mm, dY_mm, dR_deg).

Physical motivation (DEC-068 / 2026-12-23):
  - Printed deck insert clearance fails when yaw ~1 deg combines with ~0.75 mm offset.
  - TB3 wheel/castor repeatability is ~1.5-3.0 mm / ~0.9-1.5 deg, whereas its front
    ArUco measurement repeatability is std 0.02-0.03 mm / 0.15 deg and Dobot
    Magician repeatability is +/-0.2 mm.
  - Compensating (dX, dY, dR) on Dobot absorbs TB3 parking residual on both
    LOAD_TO_AMR (place onto TB3) and RETURN_TO_SLOT (pick from TB3).
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class DockCompensationConfig:
    """Calibration & safety bounds for TB3-to-Dobot deck-center compensation."""

    # Proven wheel-frame geometry (matches precision_dock_core.TwoStageDockConfig)
    l_cam_m: float = 0.076
    deck_center_x_m: float = 0.0042  # deck center relative to TB3 axle (+forward)
    target_dx_m: float = 0.19808     # 2026-12-22 recalibrated parked ref (n=20)
    ref_dy_m: float = -0.00300       # 2026-12-22 recalibrated parked ref (n=20)
    ref_dyaw_deg: float = -0.83      # 2026-12-22 recalibrated parked ref (n=20)
    slope: float = 0.02830           # camera-to-wheel tilt sin(alpha)

    # Rigid-body rotation mapping TB3 reference +X (forward toward marker) -> Dobot base XY.
    # Matches digital_twin/index.html real alignment (tb3.rotation.z = ref_dyaw_deg = -0.83 deg).
    # Verify once with a +30mm hover check on real hardware.
    tb3_to_dobot_yaw_deg: float = 0.0
    # Sign mapping TB3 yaw residual psi (CCW+) to Dobot R/j4 delta deg.
    r_sign: float = 1.0
    # Optional XY polarity multiplier (keep +1.0 for standard right-handed frames).
    xy_scale: float = 1.0

    # Hard safety clamps: refuse Dobot motion outside these bounds (return DOCK_TOL_EXCEED).
    max_xy_comp_mm: float = 12.0
    max_yaw_comp_deg: float = 5.0


@dataclass(frozen=True)
class DockCompensationResult:
    dx_dobot_mm: float
    dy_dobot_mm: float
    dr_deg: float
    deck_shift_x_tb3_mm: float
    deck_shift_y_tb3_mm: float
    psi_deg: float
    safe: bool
    reason: str


def _marker_from_deck_in_wheel_frame(
    dx_m: float,
    dy_cam_m: float,
    cfg: DockCompensationConfig,
) -> tuple[float, float]:
    """Return vector from TB3 deck center to fixed marker in TB3 wheel frame (m)."""
    alpha = math.asin(max(-0.5, min(0.5, cfg.slope)))
    ca, sa = math.cos(alpha), math.sin(alpha)
    tz = cfg.target_dx_m + dx_m
    mx_w = cfg.l_cam_m + tz * ca - dy_cam_m * sa
    my_w = tz * sa + dy_cam_m * ca
    return mx_w - cfg.deck_center_x_m, my_w


def compute_dobot_dock_compensation(
    dx_mm: float,
    dy_cam_mm: float,
    dyaw_deg: float,
    cfg: DockCompensationConfig = DockCompensationConfig(),
) -> DockCompensationResult:
    """Compute Dobot (dX, dY, dR) offset to hit the parked TB3 tray deck center.

    Convention (matches aruco_pose_core.MarkerPoseEstimate & precision_dock_core):
      - dx_mm: tz - target_dx_m (>0 means TB3 stopped farther back from marker).
      - dy_cam_mm: -tx (>0 means marker appears left of camera -> TB3 shifted right).
      - dyaw_deg: marker normal angle in camera frame; psi = dyaw_deg - ref_dyaw_deg.
    """
    dx_m = float(dx_mm) / 1000.0
    dy_m = float(dy_cam_mm) / 1000.0
    psi_deg = float(dyaw_deg) - cfg.ref_dyaw_deg
    # Normalize angle difference into [-180, 180)
    psi_deg = ((psi_deg + 180.0) % 360.0) - 180.0
    psi_rad = math.radians(psi_deg)

    # Marker position relative to deck center in CURRENT TB3 wheel frame
    cur_vx, cur_vy = _marker_from_deck_in_wheel_frame(dx_m, dy_m, cfg)
    # Rotate into FIXED reference-parked TB3 frame (TB3 rotated CCW by +psi_rad).
    cp, sp = math.cos(psi_rad), math.sin(psi_rad)
    cur_m_in_ref_x = cur_vx * cp - cur_vy * sp
    cur_m_in_ref_y = cur_vx * sp + cur_vy * cp
    # Deck center relative to fixed marker in reference TB3 frame = -marker_from_deck
    cur_deck_x, cur_deck_y = -cur_m_in_ref_x, -cur_m_in_ref_y

    # Reference parked deck center relative to fixed marker (psi == 0)
    ref_vx, ref_vy = _marker_from_deck_in_wheel_frame(0.0, cfg.ref_dy_m, cfg)
    ref_deck_x, ref_deck_y = -ref_vx, -ref_vy

    # Exact physical shift of the deck center in reference TB3 frame (mm)
    shift_x_mm = (cur_deck_x - ref_deck_x) * 1000.0 * cfg.xy_scale
    shift_y_mm = (cur_deck_y - ref_deck_y) * 1000.0 * cfg.xy_scale

    # Rotate shift vector into Dobot base XY frame
    th = math.radians(cfg.tb3_to_dobot_yaw_deg)
    ct, st = math.cos(th), math.sin(th)
    dx_dobot_mm = shift_x_mm * ct - shift_y_mm * st
    dy_dobot_mm = shift_x_mm * st + shift_y_mm * ct
    dr_deg = cfg.r_sign * psi_deg

    # Safety clamp check (check yaw first since even a few degrees swings the deck center!)
    if abs(dr_deg) > cfg.max_yaw_comp_deg:
        return DockCompensationResult(
            dx_dobot_mm=dx_dobot_mm,
            dy_dobot_mm=dy_dobot_mm,
            dr_deg=dr_deg,
            deck_shift_x_tb3_mm=shift_x_mm,
            deck_shift_y_tb3_mm=shift_y_mm,
            psi_deg=psi_deg,
            safe=False,
            reason=f"Yaw compensation {dr_deg:+.2f}deg exceeds max +/-{cfg.max_yaw_comp_deg:.1f}deg",
        )
    xy_mag = math.hypot(dx_dobot_mm, dy_dobot_mm)
    if xy_mag > cfg.max_xy_comp_mm:
        return DockCompensationResult(
            dx_dobot_mm=dx_dobot_mm,
            dy_dobot_mm=dy_dobot_mm,
            dr_deg=dr_deg,
            deck_shift_x_tb3_mm=shift_x_mm,
            deck_shift_y_tb3_mm=shift_y_mm,
            psi_deg=psi_deg,
            safe=False,
            reason=f"XY compensation {xy_mag:.2f}mm exceeds max {cfg.max_xy_comp_mm:.1f}mm",
        )

    return DockCompensationResult(
        dx_dobot_mm=dx_dobot_mm,
        dy_dobot_mm=dy_dobot_mm,
        dr_deg=dr_deg,
        deck_shift_x_tb3_mm=shift_x_mm,
        deck_shift_y_tb3_mm=shift_y_mm,
        psi_deg=psi_deg,
        safe=True,
        reason="OK",
    )
