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

    # Also verify consistent iterative PnP mode (used on real TB3 camera_ros)
    est_it = estimate_marker_pose(
        bgr, K, D, marker_id=10, marker_size_m=0.06, target_dx_m=0.30, pnp_mode="iterative"
    )
    assert est_it is not None
    assert abs(est_it.raw_distance_m - 0.500) < 0.005
    assert abs(est_it.dy_m - 0.025) < 0.005


def test_aruco_pose_returns_none_on_blank_image() -> None:
    blank = np.full((480, 640, 3), 200, dtype=np.uint8)
    K = np.array([[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.zeros((5, 1), dtype=np.float64)
    assert estimate_marker_pose(blank, K, D) is None


def test_camera_calibration_yaml_roundtrip_and_checkerboard_cli(tmp_path) -> None:
    import importlib.util
    from pathlib import Path
    from bearing_logistics_py.aruco_pose_core import (
        load_camera_calibration_yaml,
        save_camera_calibration_yaml,
    )

    K_true = np.array([[610.0, 0.0, 320.0], [0.0, 610.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D_true = np.zeros((5, 1), dtype=np.float64)

    # Render synthetic 6x4 inner-corner (7x5 squares) checkerboard views from varied poses
    cols, rows, sq_m = 6, 4, 0.03
    sq_px = 50
    board_w, board_h = (cols + 1) * sq_px, (rows + 1) * sq_px
    board = np.full((board_h, board_w), 255, dtype=np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                board[r * sq_px : (r + 1) * sq_px, c * sq_px : (c + 1) * sq_px] = 0

    src_quad = np.array([[0, 0], [board_w, 0], [board_w, board_h], [0, board_h]], dtype=np.float32)
    obj_quad = np.array(
        [
            [-0.5 * board_w / sq_px * sq_m, -0.5 * board_h / sq_px * sq_m, 0.0],
            [0.5 * board_w / sq_px * sq_m, -0.5 * board_h / sq_px * sq_m, 0.0],
            [0.5 * board_w / sq_px * sq_m, 0.5 * board_h / sq_px * sq_m, 0.0],
            [-0.5 * board_w / sq_px * sq_m, 0.5 * board_h / sq_px * sq_m, 0.0],
        ],
        dtype=np.float64,
    )
    img_dir = tmp_path / "calib_imgs"
    img_dir.mkdir()
    poses = [
        ((0.0, 0.0, 0.45), (0.05, -0.05, 0.0)),
        ((0.04, -0.02, 0.42), (-0.18, 0.12, 0.15)),
        ((-0.04, 0.02, 0.48), (0.20, -0.15, -0.12)),
        ((0.02, 0.03, 0.40), (-0.12, -0.18, 0.22)),
        ((-0.03, -0.02, 0.50), (0.14, 0.16, -0.20)),
    ]
    for idx, (t, euler) in enumerate(poses):
        R, _ = cv2.Rodrigues(np.array(euler, dtype=np.float64))
        rvec, _ = cv2.Rodrigues(R)
        tvec = np.array(t, dtype=np.float64).reshape(3, 1)
        proj, _ = cv2.projectPoints(obj_quad, rvec, tvec, K_true, D_true)
        H = cv2.getPerspectiveTransform(src_quad, proj.reshape(4, 2).astype(np.float32))
        warped = cv2.warpPerspective(board, H, (640, 480), borderValue=210)
        cv2.imwrite(str(img_dir / f"img_{idx}.png"), cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR))

    cli_path = Path(__file__).resolve().parents[1] / "scripts" / "tb3_cam_calibrate.py"
    spec = importlib.util.spec_from_file_location("tb3_cam_calibrate", cli_path)
    mod = importlib.util.module_from_spec(spec)
    assert spec and spec.loader
    spec.loader.exec_module(mod)

    out_yaml = tmp_path / "tb3_front_camera_calib.yaml"
    rc = mod.run_cli(
        [
            "--image-dir",
            str(img_dir),
            "--cols",
            str(cols),
            "--rows",
            str(rows),
            "--square-size-m",
            str(sq_m),
            "--output-yaml",
            str(out_yaml),
        ]
    )
    assert rc == 0
    K_loaded, D_loaded = load_camera_calibration_yaml(out_yaml)
    assert K_loaded.shape == (3, 3)
    assert abs(K_loaded[0, 0] - 610.0) < 25.0
    assert D_loaded.shape[0] >= 4

    yaml_p = save_camera_calibration_yaml(tmp_path / "manual.yaml", K_true, D_true, 640, 480)
    K2, _D2 = load_camera_calibration_yaml(yaml_p)
    assert abs(K2[0, 0] - 610.0) < 1e-6

