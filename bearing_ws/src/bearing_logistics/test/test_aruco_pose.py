"""Unit tests for ArUco solvePnP pose estimator (F-B17) using synthetic camera projection."""

from __future__ import annotations

import math

import cv2
import numpy as np

from bearing_logistics_py.aruco_pose_core import estimate_marker_pose


def _render_synthetic_aruco(
    marker_id: int,
    marker_size_m: float,
    tx_m: float,
    ty_m: float,
    tz_m: float,
    yaw_deg: float,
    width: int = 640,
    height: int = 480,
):
    fx = fy = 600.0
    cx, cy = width * 0.5, height * 0.5
    K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.zeros((5, 1), dtype=np.float64)

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker_px = 200
    if hasattr(cv2.aruco, "generateImageMarker"):
        tag = cv2.aruco.generateImageMarker(dictionary, marker_id, marker_px)
    else:
        tag = cv2.aruco.drawMarker(dictionary, marker_id, marker_px)

    # Place white border around tag so detector sees clear quiet zone
    pad = 30
    tag_padded = cv2.copyMakeBorder(tag, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    total_px = tag_padded.shape[0]
    src_pts = np.array(
        [[pad, pad], [total_px - pad, pad], [total_px - pad, total_px - pad], [pad, total_px - pad]],
        dtype=np.float32,
    )

    half = marker_size_m * 0.5
    obj_pts = np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=np.float64,
    )

    # Head-on upright orientation is diag(1, -1, -1), rotated around camera Y by yaw_deg
    yaw_rad = math.radians(yaw_deg)
    rot_y = np.array(
        [
            [math.cos(yaw_rad), 0.0, math.sin(yaw_rad)],
            [0.0, 1.0, 0.0],
            [-math.sin(yaw_rad), 0.0, math.cos(yaw_rad)],
        ],
        dtype=np.float64,
    )
    R = rot_y @ np.diag([1.0, -1.0, -1.0])
    rvec, _ = cv2.Rodrigues(R)
    tvec = np.array([[tx_m], [ty_m], [tz_m]], dtype=np.float64)

    proj_pts, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, D)
    dst_pts = proj_pts.reshape(4, 2).astype(np.float32)

    canvas = np.full((height, width), 220, dtype=np.uint8)
    # Warp white-padded tag using homography onto white background
    full_src = np.array(
        [[0, 0], [total_px, 0], [total_px, total_px], [0, total_px]],
        dtype=np.float32,
    )
    # Compute homography from tag inner corners -> dst_pts
    H = cv2.getPerspectiveTransform(src_pts, dst_pts)
    warped = cv2.warpPerspective(tag_padded, H, (width, height), borderValue=220)
    mask = cv2.warpPerspective(np.full_like(tag_padded, 255), H, (width, height), borderValue=0)
    canvas[mask > 0] = warped[mask > 0]
    bgr = cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)
    return bgr, K, D


def test_aruco_pose_accuracy_within_3mm_and_1deg() -> None:
    bgr, K, D = _render_synthetic_aruco(
        marker_id=10,
        marker_size_m=0.06,
        tx_m=-0.025,   # marker 25mm left of center -> dy_m = +0.025m
        ty_m=0.0,
        tz_m=0.500,    # 0.50m away; target_dx_m=0.30m -> dx_m = +0.200m
        yaw_deg=6.0,
    )
    est = estimate_marker_pose(bgr, K, D, marker_id=10, marker_size_m=0.06, target_dx_m=0.30)
    assert est is not None
    assert abs(est.raw_distance_m - 0.500) < 0.003
    assert abs(est.dx_m - 0.200) < 0.003
    assert abs(est.dy_m - 0.025) < 0.003
    assert abs(abs(est.dyaw_deg) - 6.0) < 1.0


def test_aruco_pose_returns_none_on_blank_image() -> None:
    blank = np.full((480, 640, 3), 200, dtype=np.uint8)
    K = np.array([[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.zeros((5, 1), dtype=np.float64)
    assert estimate_marker_pose(blank, K, D) is None
