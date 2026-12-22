"""Pure-Python + OpenCV ArUco solvePnP pose estimator for Waffle Pi docking (F-B17)."""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np
import yaml


@dataclass(frozen=True)
class MarkerPoseEstimate:
    dx_m: float
    dy_m: float
    dyaw_deg: float
    raw_distance_m: float


def _detect_markers(gray: np.ndarray, dictionary: "cv2.aruco.Dictionary"):
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        return detector.detectMarkers(gray)
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


def estimate_marker_pose(
    bgr_image: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    marker_id: int = 10,
    marker_size_m: float = 0.06,
    target_dx_m: float = 0.30,
    pnp_mode: str = "hybrid",
) -> Optional[MarkerPoseEstimate]:
    """Detect target ArUco marker (DICT_4X4_50) and return robot-frame docking errors.

    Camera optical frame: +X right, +Y down, +Z forward.
    Robot base_link error convention:
      - dx_m: remaining forward distance (tz - target_dx_m)
      - dy_m: lateral offset (+ left, - right) = -tx
      - dyaw_deg: horizontal yaw misalignment between camera optical axis and marker normal
    """
    if bgr_image is None or bgr_image.size == 0:
        return None
    if camera_matrix.shape != (3, 3) or float(camera_matrix[0, 0]) <= 0.0:
        return None

    gray = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2GRAY) if bgr_image.ndim == 3 else bgr_image
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    corners, ids, _ = _detect_markers(gray, dictionary)
    if ids is None:
        return None

    flat_ids = ids.flatten().tolist()
    if marker_id not in flat_ids:
        return None

    idx = flat_ids.index(marker_id)
    img_pts = corners[idx].reshape(4, 2).astype(np.float64)

    half = float(marker_size_m) * 0.5
    obj_pts = np.array(
        [
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float64,
    )

    # Hybrid PnP: SOLVEPNP_IPPE_SQUARE is accurate at oblique mid-range (e.g. 0.5m, 6 deg),
    # while SOLVEPNP_ITERATIVE avoids head-on planar ambiguity flips (±8 deg) at close docking range.
    flag_ippe = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
    ok_iter, rvec_iter, tvec_iter = cv2.solvePnP(
        obj_pts, img_pts, camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_ITERATIVE
    )
    ok_ippe, rvec_ippe, tvec_ippe = cv2.solvePnP(
        obj_pts, img_pts, camera_matrix, dist_coeffs, flags=flag_ippe
    )
    if not ok_iter and not ok_ippe:
        return None
    if pnp_mode == "iterative":
        # Consistent SOLVEPNP_ITERATIVE avoids the 0.25m IPPE/ITERATIVE mirror flip cliff
        # observed on real TB3 camera_ros (narrow ~27.7° hFOV).
        if ok_iter:
            rvec, tvec = rvec_iter, tvec_iter
        else:
            rvec, tvec = rvec_ippe, tvec_ippe
    elif ok_iter and float(tvec_iter[2, 0]) < 0.25:
        rvec, tvec = rvec_iter, tvec_iter
    elif ok_ippe:
        rvec, tvec = rvec_ippe, tvec_ippe
    else:
        rvec, tvec = rvec_iter, tvec_iter

    tx, _ty, tz = float(tvec[0, 0]), float(tvec[1, 0]), float(tvec[2, 0])
    if tz <= 0.0:
        return None

    rot_mat, _ = cv2.Rodrigues(rvec)
    # Marker +Z axis points out of marker face toward camera (-Z in optical frame when head-on)
    normal_cam = rot_mat[:, 2]
    dyaw_deg = math.degrees(math.atan2(float(normal_cam[0]), float(-normal_cam[2])))

    return MarkerPoseEstimate(
        dx_m=tz - float(target_dx_m),
        dy_m=-tx,
        dyaw_deg=dyaw_deg,
        raw_distance_m=tz,
    )


def load_camera_calibration_yaml(yaml_path: str | Path) -> Tuple[np.ndarray, np.ndarray]:
    """Load (K, D) from standard ROS camera_calibration YAML (or flat K/D keys)."""
    path = Path(yaml_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"Camera calibration YAML not found: {path}")
    raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(raw, dict):
        raise ValueError(f"Invalid calibration YAML format: {path}")

    if isinstance(raw.get("camera_matrix"), dict) and "data" in raw["camera_matrix"]:
        k_data = raw["camera_matrix"]["data"]
    elif "K" in raw:
        k_data = raw["K"]
    else:
        raise ValueError(f"Missing camera_matrix.data in {path}")
    K = np.array(k_data, dtype=np.float64).reshape(3, 3)
    if float(K[0, 0]) <= 0.0:
        raise ValueError(f"Invalid camera_matrix fx<=0 in {path}")

    if isinstance(raw.get("distortion_coefficients"), dict) and "data" in raw["distortion_coefficients"]:
        d_data = raw["distortion_coefficients"]["data"]
    elif "D" in raw:
        d_data = raw["D"]
    else:
        d_data = [0.0, 0.0, 0.0, 0.0, 0.0]
    D = np.array(d_data, dtype=np.float64).reshape(-1, 1)
    return K, D


def save_camera_calibration_yaml(
    yaml_path: str | Path,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    image_width: int,
    image_height: int,
    camera_name: str = "tb3_front_camera",
) -> Path:
    """Save (K, D) in standard ROS camera_calibration YAML format (LF line endings)."""
    path = Path(yaml_path).expanduser().resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    K = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    D = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    payload = {
        "image_width": int(image_width),
        "image_height": int(image_height),
        "camera_name": camera_name,
        "camera_matrix": {
            "rows": 3,
            "cols": 3,
            "data": [float(v) for v in K.reshape(-1)],
        },
        "distortion_model": "plumb_bob",
        "distortion_coefficients": {
            "rows": 1,
            "cols": int(D.size),
            "data": [float(v) for v in D],
        },
    }
    tmp = path.with_suffix(".yaml.tmp")
    text = yaml.safe_dump(payload, sort_keys=False, default_flow_style=False)
    tmp.write_text(text.replace("\r\n", "\n"), encoding="utf-8", newline="\n")
    os.replace(tmp, path)
    return path
