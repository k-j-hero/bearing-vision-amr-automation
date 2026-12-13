"""Overhead marker pose and metric ray intersections in worktable_marker_frame."""
from dataclasses import dataclass

import cv2
import numpy as np

from .overhead import marker_dictionary
from .settings import BENCH, CFG


class CalibrationError(ValueError):
    """A fresh frame cannot supply a usable worktable pose."""


def marker_corners(image):
    """Return canonical TL, TR, BR, BL pixel centres of the configured marker."""
    dictionary = marker_dictionary()
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    # Suppress noise during the simulation search only. Keep the original image
    # for cornerSubPix, calibration and all subsequent inspection measurements.
    profile = CFG['system']
    search = image
    if profile['mode'] == 'sim' and profile['exp_tag'] == 'dev_test':
        search = cv2.medianBlur(image, 3)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        corners, ids, _ = cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(search)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(search, dictionary, parameters=params)
    matches = [] if ids is None else np.flatnonzero(ids.ravel() == BENCH['marker_id'])
    if len(matches) != 1:
        raise CalibrationError('Expected exactly one visible worktable marker')
    # Refine on the outer black border, staying inside one marker module
    # so the inner bit pattern cannot pull a corner inward.
    points = corners[matches[0]].reshape(4, 2).copy()
    shortest = np.min(np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1))
    radius = max(1, min(5, int(shortest / 12)))
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    cv2.cornerSubPix(gray, points, (radius, radius), (-1, -1),
                     (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, .001))
    return points.astype(np.float64)


@dataclass
class Calibration:
    camera_matrix: np.ndarray
    distortion: np.ndarray
    rvec: np.ndarray
    tvec: np.ndarray
    rotation: np.ndarray
    origin: np.ndarray
    rms_px: float
    marker_pixels: np.ndarray | None = None

    @classmethod
    def from_frame(cls, image, info):
        if image.shape[:2] != (info.height, info.width):
            raise CalibrationError('Image and CameraInfo dimensions differ')
        return cls.from_corners(marker_corners(image), info)

    @classmethod
    def from_corners(cls, pixels, info):
        k = np.asarray(info.k, dtype=np.float64)
        d = np.asarray(getattr(info, 'd', ()), dtype=np.float64)
        model = getattr(info, 'distortion_model', '') or 'plumb_bob'
        if (model not in ('plumb_bob', 'rational_polynomial')
                or d.ndim != 1 or d.size not in (0, 4, 5, 8, 12, 14)
                or k.size != 9 or not np.isfinite(k).all() or not np.isfinite(d).all()):
            raise CalibrationError('Unsupported or invalid camera intrinsics')
        k = k.reshape(3, 3)
        if min(k[0, 0], k[1, 1]) <= 0 or not np.allclose(k[2], [0, 0, 1]):
            raise CalibrationError('Uncalibrated CameraInfo')
        pixels = np.asarray(pixels, dtype=np.float64)
        if (pixels.shape != (4, 2) or not np.isfinite(pixels).all()
                or not cv2.isContourConvex(pixels.astype(np.float32))
                or cv2.contourArea(pixels.astype(np.float32), oriented=True) <= 0):
            raise CalibrationError('Invalid marker quadrilateral')
        h = BENCH['marker_side_m'] / 2
        z = BENCH['marker_surface_z_m']
        # add_overhead lays out the ArUco rows along +X and columns along +Y.
        marker = np.array([[-h,-h,z], [-h,h,z], [h,h,z], [h,-h,z]], dtype=np.float64)
        try:
            ok, rvec, tvec = cv2.solvePnP(marker, pixels, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok:
                raise CalibrationError('Marker pose fit failed')
            rotation = cv2.Rodrigues(rvec)[0]
            origin = (-rotation.T @ tvec).ravel()
            fitted = cv2.projectPoints(marker, rvec, tvec, k, d)[0].reshape(4, 2)
        except cv2.error as error:
            raise CalibrationError('OpenCV could not fit marker pose') from error
        rms = float(np.sqrt(np.mean(np.sum((fitted - pixels)**2, axis=1))))
        depth = (marker @ rotation.T + tvec.ravel())[:, 2]
        if not np.isfinite(rms) or rms > BENCH['inspection']['marker_max_rms_px'] or min(depth) <= 0 or origin[2] <= z:
            raise CalibrationError('Marker pose is not consistent with an overhead camera')
        return cls(k, d, rvec, tvec, rotation, origin, rms, pixels.copy())

    def project(self, points):
        """Project worktable points (m) to distorted source pixels."""
        points = np.asarray(points, dtype=np.float64)
        flat = points.reshape(-1, 3)
        if not np.isfinite(points).all() or np.any((flat @ self.rotation.T)[:, 2] + self.tvec[2, 0] <= 0):
            raise CalibrationError('Target is outside the forward camera half-space')
        image_points = cv2.projectPoints(flat, self.rvec, self.tvec, self.camera_matrix, self.distortion)[0]
        return image_points.reshape(points.shape[:-1] + (2,))

    def intersect(self, pixels, height_m):
        """Intersect distorted image rays with a table-relative Z plane (m)."""
        pixels = np.asarray(pixels, dtype=np.float64)
        if not np.isfinite(pixels).all() or not np.isfinite(height_m):
            raise CalibrationError('Invalid pixel or plane')
        optical = cv2.undistortPoints(pixels.reshape(-1, 1, 2), self.camera_matrix, self.distortion)
        rays = np.column_stack((optical.reshape(-1, 2), np.ones(optical.size // 2))) @ self.rotation
        if np.any(np.abs(rays[:, 2]) < 1e-8):
            raise CalibrationError('Viewing ray is parallel to the requested plane')
        distance = (height_m - self.origin[2]) / rays[:, 2]
        if not np.isfinite(distance).all() or np.any(distance <= 0):
            raise CalibrationError('Requested plane is behind the camera')
        return (self.origin + distance[:, None] * rays).reshape(pixels.shape[:-1] + (3,))

    def scale_at(self, xyz):
        """Largest local image scale (pixels/m) for the inspection window."""
        xyz = np.asarray(xyz, dtype=np.float64)
        delta = .0001
        probes = self.project(xyz + np.array([[delta,0,0], [-delta,0,0], [0,delta,0], [0,-delta,0]]))
        jacobian = np.stack((probes[0]-probes[1], probes[2]-probes[3])) / (2*delta)
        return float(np.linalg.svd(jacobian, compute_uv=False)[0])
