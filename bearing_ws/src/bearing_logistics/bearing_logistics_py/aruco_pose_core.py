"""Pure-Python + OpenCV ArUco solvePnP pose estimator for Waffle Pi docking (F-B17)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np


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

    flag = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, camera_matrix, dist_coeffs, flags=flag)
    if not ok:
        return None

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
