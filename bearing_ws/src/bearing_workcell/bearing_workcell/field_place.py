"""Verify new annular material against the pre-pick frame on a surveyed seat plane."""
from dataclasses import dataclass
from math import isfinite

import cv2
import numpy as np

from .calibration import CalibrationError
from .settings import BENCH, VISION


@dataclass(frozen=True)
class Placement:
    placed: bool = False
    place_err_mm: float = 0.
    fail_code: str = 'JIG_GRASP_FAIL'


def _rectify(image, pose, xyz, scale, half):
    # Inverse sampling retains the K/D distortion model. No new resolution is assumed.
    yy, xx = np.mgrid[-half:half+1, -half:half+1]
    pts = np.stack((xx/scale, yy/scale, np.zeros_like(xx)), axis=-1)+xyz
    uv = pose.project(pts)
    if not np.isfinite(uv).all() or np.any(uv < 0) or np.any(uv >= np.array(image.shape[1::-1])-1):
        raise CalibrationError('Pocket window outside view')
    return cv2.remap(image, uv.astype(np.float32), None, cv2.INTER_LINEAR)


def measure_place(before, after, pocket, part, height_m, uncertainty_m, *,
                  bore_mm=None, max_od_mm=None):
    """Measure XY only. An effective pocket ID and lot OD can only tighten the fit.

    Dimensions supplied in millimetres must include their respective measurement
    errors. The position uncertainty is a radial bound in metres. Neither a
    passing fit nor a detected ring establishes depth, tilt or retention.
    """
    if part == 'DUMMY_608':
        part = '608ZZ'
    bore, outer = BENCH['bearings'][part][:2]
    pocket_mm = BENCH['tray']['pocket_diameter_m']*1000
    outer_mm = outer*1000
    for dimension in (bore_mm, max_od_mm):
        if dimension is None:
            continue
        if (type(dimension) not in (int, float) or not isfinite(dimension)
                or not bore*1000 < dimension < BENCH['pocket_pitch_m']*1000):
            raise CalibrationError('Expected physical diameters in millimetres')
    if bore_mm is not None:
        pocket_mm = min(pocket_mm, bore_mm)
    if max_od_mm is not None:
        if abs(max_od_mm-outer_mm) > BENCH['inspection']['diameter_tolerance_m']*1000:
            raise CalibrationError('Maximum OD does not match the bearing type')
        outer_mm = max(outer_mm, max_od_mm)
    xyz = np.asarray(pocket, dtype=float)+[0., 0., height_m]
    if (not isfinite(uncertainty_m) or uncertainty_m <= 0 or not isfinite(height_m)
            or height_m <= 0 or xyz.shape != (3,) or not np.isfinite(xyz).all()):
        raise CalibrationError('Invalid measured height or position uncertainty')
    scale = min(pose.scale_at(xyz) for image, pose in (before, after))
    half = int(scale*BENCH['pocket_pitch_m']/2)
    if half <= 0 or bore*scale < 3:
        raise CalibrationError('Bore unresolved')
    ref, current = [_rectify(im, pose, xyz, scale, half) for im, pose in (before, after)]
    cfg = BENCH['inspection']
    hsv = cv2.cvtColor(current, cv2.COLOR_BGR2HSV)
    hot = (hsv[..., 2] >= cfg['saturated_value']) & (hsv[..., 1] <= cfg['max_saturation'])
    y, x = np.indices(hot.shape)
    if hot[np.hypot(y-half, x-half) <= outer*scale/2].mean() > VISION['glare_threshold']:
        return Placement(fail_code='VIS_GLARE_FAIL')
    delta = cv2.cvtColor(cv2.absdiff(ref, current), cv2.COLOR_BGR2GRAY)
    if not delta.any():
        return Placement()
    _, mask = cv2.threshold(delta, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    matches = []
    for contour, (_, _, hole, parent) in zip(contours, hierarchy[0] if contours else []):
        if parent >= 0 or hole < 0 or len(contour) < 5 or len(contours[hole]) < 5:
            continue
        center, axes, _ = cv2.fitEllipse(contour)
        inner, diameters, _ = cv2.fitEllipse(contours[hole])
        # Allow one raster pixel on a diameter. Both boundaries must match.
        if ((max_od_mm is not None and max(axes) > max_od_mm/1000*scale+1)
                or max(abs(np.asarray(axes)-outer*scale)) > 1+cfg['diameter_tolerance_m']*scale
                or max(abs(np.asarray(diameters)-bore*scale)) > 1+cfg['diameter_tolerance_m']*scale
                or np.linalg.norm(np.subtract(center, inner)) > 1+uncertainty_m*scale):
            continue
        radius = np.hypot(x-center[0], y-center[1])
        band = mask[(radius > bore*scale/2+1) & (radius < outer*scale/2-1)]
        if not band.size or np.quantile(band, .1) == 0:
            continue
        matches.append(float(np.linalg.norm(np.subtract(center, half))/scale))
    if len(matches) != 1:
        return Placement()
    error, = matches
    # A tangent fit has no reserve. Keep the original threshold for legacy calls.
    if bore_mm is None and max_od_mm is None:
        fits = error + uncertainty_m < (BENCH['tray']['pocket_diameter_m']-outer)/2
    else:
        fits = (error+uncertainty_m)*1000 + 1e-9 < (pocket_mm-outer_mm)/2
    return Placement(fits, error*1000, 'NONE' if fits else 'JIG_GRASP_FAIL')
