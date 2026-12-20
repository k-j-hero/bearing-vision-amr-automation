"""Inspection of the simulated stop station only. Real acceptance is deliberately disabled."""
from dataclasses import dataclass
from time import monotonic

import cv2
import numpy as np

from .calibration import Calibration, CalibrationError
from .overhead import marker_dictionary
from .settings import BENCH, CFG, OFFSETS, VISION, entry_error_m, is_belt_frame, sim_entry_window
from .surface_guard import (FOCUS_HOLD, FOCUS_RECOVERY, RIM_HOLD, RIM_RECOVERY,
                            SURFACE_RMS_LIMIT, focus_pair_error, guard_surface,
                            marker_focus, optical_profile, rim_focus)

P = BENCH['inspection']
# F-A09 performance target. The configured service timeout remains the hard limit.
INSPECT_TARGET_MS = 500


@dataclass
class Inspection:
    part_type: str = 'UNKNOWN'
    verdict: str = 'NONE'
    glare_pixel_ratio: float = 0.
    pick_x_m: float = 0.
    pick_y_m: float = 0.
    pick_z_m: float = 0.
    step_ms: int = 0
    fail_code: str = 'NONE'


def marker_center(bgr):
    dictionary = marker_dictionary()
    if hasattr(cv2.aruco, 'ArucoDetector'):
        corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(bgr)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(bgr, dictionary)
    selected = [] if ids is None else np.flatnonzero(ids.flatten() == BENCH['marker_id'])
    return None if len(selected) != 1 else corners[selected[0]][0].mean(axis=0)


def native_frame(info):
    return is_belt_frame(info) or (info.width, info.height) == (VISION['image_width'], VISION['image_height'])


def estimate(bgr, info, trace=None):
    """Measure the visible ring independently of the part selected in the launch file."""
    try:
        camera = Calibration.from_frame(bgr, info)
        if trace is not None:
            trace['calibration'] = dict(method='aruco_solvepnp', marker_rms_px=camera.rms_px,
                                        camera_xyz_m=camera.origin.tolist())
            native = native_frame(info)
            pixels = getattr(camera, 'marker_pixels', None)
            if optical_profile(native) and pixels is not None:
                trace['marker_pixels'] = pixels.tolist()
                trace['marker_focus'] = marker_focus(bgr, cv2.boundingRect(pixels.astype(np.float32)))
        return measure_ring(bgr, camera, trace, belt=is_belt_frame(info))
    except CalibrationError as error:
        if trace is not None:
            trace['calibration_error'] = str(error)
        return Inspection(fail_code='CAL_MARKER_MISS'), None


def surface_band(radius_m, inner, outer):
    """Use the middle half of the material, clear of the bore and outer rim."""
    margin = (outer - inner) / 8
    return (radius_m >= inner / 2 + margin) & (radius_m <= outer / 2 - margin)


def dummy_material(hsv, band, trace):
    """Recognise the simulated printed ring, whose diameter equals the steel 608."""
    pixels = hsv[band]
    if len(pixels) == 0:
        return False
    # geometry.add_bearing renders the dummy as warm yellow and steel as cool grey.
    hue, saturation, value = pixels.T
    yellow = (hue >= 18) & (hue <= 38) & (saturation >= 40) & (value >= 30)
    coverage = float(yellow.mean())
    if trace is not None:
        trace['dummy_colour_fraction'] = coverage
    return coverage >= 0.6


def mark_component(mask, outer_px, pixels):
    """Reject isolated pixels and tiny flecks even when their contrast is high."""
    if not mask.any():
        return False
    count, _, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    for i in range(1, count):
        width, height, area = stats[i, 2:5]
        if max(width, height) >= outer_px * 0.2 and area >= pixels * 0.01:
            return True
    return False


def surface_contrast(gray, band, outer_px, dummy, *, native=False, trace=None):
    """Look for connected, high-contrast marks before subpixel centring or resizing."""
    values = gray[band]
    if not len(values):
        return 'NONE'
    if dummy:
        low = high = float(np.median(values))
    else:
        # The steel rim and shield have different normal intensities.
        low, high = np.percentile(values, [10, 90])
    anomalies = band & ((gray < 0.8*low) | (gray > 1.2*high))
    if mark_component(anomalies, outer_px, len(values)):
        return 'NG'
    if native and CFG['system']['mode'] in ('sim', 'mock'):
        # A narrow mark must stand out against both the material's bright
        # surfaces and its neighbours. A uniformly bright rim alone is normal.
        local = cv2.medianBlur(gray, 3)
        thin = band & (gray > 1.1*high) & (gray > 1.1*local)
        if mark_component(thin, outer_px, len(values)):
            if trace is not None:
                trace['local_contrast_mark'] = True
            return 'NG'
    # Isolated anomalous pixels are insufficient to approve an uncertain surface.
    return 'NONE' if anomalies.any() else 'OK'


def _ring_mask(gray, glare, *, sample_half=None):
    # A bright sector can make Otsu separate white from steel instead of
    # steel from the belt. Exclude highlights from the histogram only.
    if sample_half is None:
        samples = gray[~glare] if glare.any() else gray
    else:
        # A widened view contains a bright chute and gate. Estimate the
        # belt/steel threshold on the original stop window, not the fixtures.
        center = len(gray) // 2
        box = slice(center - sample_half, center + sample_half)
        samples = gray[box, box][~glare[box, box]]
    if not samples.size or samples.min() == samples.max():
        return glare.astype(np.uint8)
    threshold, _ = cv2.threshold(samples, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    return ((gray > threshold) | glare).astype(np.uint8)


def _geometry_hold(ratio, trace):
    if trace is not None:
        trace['hold_reason'] = 'glare' if ratio > VISION['glare_threshold'] else 'geometry_uncertain'
    return Inspection(glare_pixel_ratio=ratio, fail_code='VIS_GLARE_FAIL'), None


def classify_outer_diameter(od_m):
    """Classify an unrounded, calibrated ring diameter. Both cutoffs belong to 607ZZ."""
    if not np.isfinite(od_m) or od_m <= 0:
        raise ValueError('Expected a finite, positive outer diameter in metres')
    lower, upper = P['diameter_607_range_m']
    if od_m < lower:
        return '606ZZ'
    if od_m > upper:
        return '608ZZ'
    return '607ZZ'


def _subpixel_outline(gray, contour):
    """Estimate edge crossings from fractional coverage in adjacent pixels."""
    silhouette = np.zeros_like(gray)
    cv2.drawContours(silhouette, [contour], -1, 1, cv2.FILLED)
    crossings = []
    for axis in (0, 1):
        # Scan both axes. Take two samples inside and two outside each edge.
        row, col = np.nonzero(np.diff(silhouette, axis=axis))
        points = np.column_stack((col, row))
        inward = silhouette[row, col] == 0
        points[inward, 1-axis] += 1
        step = np.zeros_like(points)
        step[:, 1-axis] = np.where(inward, -1, 1)
        pixels = points[:, None, :] + step[:, None, :]*np.arange(-1, 3)[None, :, None]
        valid = ((pixels >= 0) & (pixels < gray.shape[::-1])).all(axis=(1, 2))
        x, y = pixels[valid].T
        inside, first, second, outside = gray[y, x].astype(float)
        contrast = inside - outside
        # Ignore tangencies, dark occlusions and weak local transitions.
        if not len(contrast):
            continue
        good = (contrast > 0) & (contrast >= np.median(contrast)/2)
        # Sum the two fractional pixels, measured from the inner pixel's left edge.
        coverage = (np.stack((first, second))[:, good] - outside[good])/contrast[good]
        offset = np.clip(coverage, 0., 1.).sum(axis=0) - .5
        crossings.append(points[valid][good] + step[valid][good]*offset[:, None])
    return np.concatenate(crossings) if crossings else np.empty((0, 2))


def _silhouette_diameter(gray, contour, camera, corner, plane_z, scale):
    """Fit the projected cylinder, keeping its apparent thickness independent of OD."""
    pixels = _subpixel_outline(gray, contour)
    if len(pixels) < max(5, len(contour)//2):
        return None
    points = camera.intersect(pixels + corner, plane_z)[:, :2]
    if not np.isfinite(points).all():
        return None
    # On the work plane an oblique view of a short cylinder is approximately
    # two half circles joined by straight sides in the direction of the view.
    axis = points.mean(axis=0) - camera.origin[:2]
    length = np.linalg.norm(axis)
    if length == 0:
        return None
    ux, uy = axis/length
    xy = points @ np.array([[ux, -uy], [uy, ux]])
    centre = (xy.max(axis=0) + xy.min(axis=0))/2
    major, radius = np.ptp(xy, axis=0)/2
    extent = max(0., major-radius)
    # A boundary point's distance to the segment [-extent, extent] is the
    # radius. Jointly refine the centre, half-segment and radius by least squares.
    for _ in range(4):
        delta = xy - centre
        delta[:, 0] -= np.clip(delta[:, 0], -extent, extent)
        distance = np.linalg.norm(delta, axis=1)
        if np.any(distance == 0):
            return None
        normals = delta / distance[:, None]
        design = np.column_stack((normals, abs(normals[:, 0]), np.ones(len(xy))))
        try:
            change, _, rank, _ = np.linalg.lstsq(design, distance-radius, rcond=None)
        except np.linalg.LinAlgError:
            return None
        if rank < 4 or not np.isfinite(change).all():
            return None
        centre += change[:2]
        extent = max(0., extent + change[2])
        radius += change[3]
    # Keep the original ellipse measurement for a poor fit (over half a pixel RMS).
    dx, dy = (xy-centre).T
    distance = np.hypot(np.maximum(np.abs(dx)-extent, 0.), dy)
    if np.sqrt(np.mean((distance-radius)**2))*scale > .5:
        return None
    return 2*radius


def belt_top_face(bgr, camera, center, size, bore, diameter):
    """Rectify only the measured top plane for the simulated surface model.

    The visible cylinder side and bore wall are outside the model's training
    distribution. Retain the native image for contour, focus and glare checks.
    """
    pixel_size = P['roi_m'] / size
    corners = np.float32([[0, 0], [size-1, 0], [size-1, size-1], [0, size-1]])
    xyz = np.tile(np.asarray(center, dtype=float), (4, 1))
    xyz[:, :2] += (corners[:, ::-1] - (size-1)/2) * pixel_size
    source = camera.project(xyz).astype(np.float32)
    if (source < 0).any() or (source >= np.array(bgr.shape[1::-1])-1).any():
        raise CalibrationError('Clipped top face')
    transform = cv2.getPerspectiveTransform(source, corners)
    top = cv2.warpPerspective(bgr, transform, (size, size))
    offset = (np.arange(size) - (size-1)/2) * pixel_size
    radius = np.hypot(offset[:, None], offset)
    background = np.median(top[radius > .75*diameter], axis=0)
    top[(radius > diameter/2) | (radius < bore/2)] = background
    return top


def measure_ring(bgr, camera, trace=None, *, field_pick=None, belt=False):
    x, y, z = OFFSETS['conveyor_pick_zone'] if field_pick is None else field_pick
    # A side silhouette spans both faces. Recover its centre on the midplane,
    # then translate vertically to return the top-face pick datum.
    estimate_z = z + BENCH['bearings']['608ZZ'][2]/2
    scale = camera.scale_at((x, y, estimate_z))
    origin = camera.project((x, y, estimate_z))
    u, v = np.rint(origin).astype(int)
    # Enlarge only the search in the opt-in bench. The calibrated classifier
    # crop and rim focus radius must retain their original physical scale.
    window = sim_entry_window() if field_pick is None else (0., 0.)
    crop_half = round(P['roi_m'] * scale / 2)
    half = crop_half + int(np.ceil(np.hypot(*window) * scale))
    if min(u, v, bgr.shape[1]-u, bgr.shape[0]-v) < half:
        return Inspection(fail_code='CAL_MARKER_MISS'), None
    roi = bgr[v-half:v+half, u-half:u+half]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    yy, xx = np.indices(gray.shape)
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    glare = (hsv[..., 2] >= P['saturated_value']) & (hsv[..., 1] <= P['max_saturation'])
    mask = _ring_mask(gray, glare, sample_half=crop_half if any(window) else None)
    edges, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    native = belt or bgr.shape[:2] == (VISION['image_height'], VISION['image_width'])
    margin = P['diameter_tolerance_m']
    lower, upper = BENCH['bearings']['606ZZ'][1]-margin, BENCH['bearings']['608ZZ'][1]+margin
    for contour in sorted(edges, key=cv2.contourArea, reverse=True):
        if len(contour) < 5:
            continue
        # Fit in the original coordinate system. OpenCV returns float32
        # centres, so even integer padding can change subpixel interpolation.
        pad = half - crop_half
        (a, b), axes, _ = cv2.fitEllipse(contour - pad if pad else contour)
        a, b = a + pad, b + pad
        if min(axes) < max(axes)*0.70:
            continue
        row, col = round(b), round(a)
        if not (0 <= row < mask.shape[0] and 0 <= col < mask.shape[1]):
            continue
        ellipse_od = min(axes)/scale
        # Keep the outer contour sanity check without creating gaps between sizes.
        if not lower <= ellipse_od <= upper:
            continue
        # Preserve the original pick centre and classifier crop. Only refine size
        # when full-resolution pixels and calibrated world rays are available.
        diameter = None
        if native and isinstance(camera, Calibration):
            diameter = _silhouette_diameter(gray, contour, camera, (u-half, v-half), estimate_z, scale)
        od = ellipse_od if diameter is None else diameter
        if not lower <= od <= upper:
            continue
        spec = classify_outer_diameter(od)
        inner, expected_od, height, _ = BENCH['bearings'][spec]
        # The denominator is the whole OD disk at the fitted centre, even
        # if glare covers the bore. Never use the launch-time part label.
        radius = np.hypot(xx-a, yy-b) / scale
        ratio = float(glare[radius <= expected_od/2].mean())
        if trace is not None:
            trace['ellipse_od_mm'] = float(ellipse_od * 1000)
            trace['diameter_method'] = 'ellipse' if diameter is None else 'cylinder'
            trace['measured_od_mm'] = float(od * 1000)
            trace['glare_roi_diameter_mm'] = round(expected_od * 1000, 3)
        if ratio > VISION['glare_threshold'] or mask[row, col]:
            return _geometry_hold(ratio, trace)
        band = surface_band(radius, inner, expected_od)
        if (field_pick is None and spec == '608ZZ' and CFG['system']['mode'] in ('sim', 'mock')
                and dummy_material(hsv, band, trace)):
            spec = 'DUMMY_608'
        px = np.array([a+u-half, b+v-half])
        measured_xyz = camera.intersect(px, z+height/2)
        px_m, py_m = measured_xyz[:2]
        center_error = float(np.hypot(px_m-x, py_m-y))
        if trace is not None:
            trace['pick_center_offset_mm'] = round(1000 * center_error, 3)
            if 'marker_pixels' in trace:
                trace['ring_center_px'] = px.tolist()
        miss = entry_error_m(px_m-x, py_m-y) if any(window) else center_error
        if trace is not None and any(window):
            trace['entry_miss_mm'] = round(1000 * miss, 3)
        if not np.isfinite(miss) or miss > BENCH['pick_tolerance_m']:
            if trace is not None:
                trace['hold_reason'] = 'pick_center_outside_tolerance'
            return Inspection(part_type=spec, glare_pixel_ratio=ratio, fail_code='VIS_GLARE_FAIL'), None
        if trace is not None:
            if optical_profile(native) and 'marker_focus' in trace:
                trace['rim_focus'] = rim_focus(gray, (a, b), crop_half*expected_od/P['roi_m'])
            trace['surface_contrast'] = surface_contrast(
                gray, band, expected_od*scale, spec == 'DUMMY_608', native=native, trace=trace)
        # Align the classifier crop to the subpixel centre, never the nominal belt stop.
        if belt:
            centred = belt_top_face(bgr, camera, (px_m, py_m, z+height), crop_half*2, inner, od)
            if trace is not None:
                trace['surface_projection'] = 'belt_top_plane'
        else:
            centred = cv2.getRectSubPix(bgr, (crop_half*2, crop_half*2), tuple(map(float, px)))
        return Inspection(spec, 'NONE', ratio, float(px_m), float(py_m), z+height), centred
    # Without a usable contour there is no reliable diameter. A coherent
    # foreground patch in the stop zone is not evidence of an empty belt.
    diameter_px = max(d[1] for d in BENCH['bearings'].values()) * scale
    region = np.hypot(xx-half, yy-half) <= diameter_px/2
    if any(window):
        # An off-centre, occluded ring is not an empty stop. Restrict this
        # fallback to the projected entry rectangle to exclude the fixed gate.
        dx, dy = window
        corners = camera.project([(x+i, y+j, estimate_z)
                                  for i, j in ((-dx, -dy), (dx, -dy), (dx, dy), (-dx, dy))])
        bounds = np.rint(corners - (u-half, v-half)).astype(np.int32)
        region |= cv2.fillConvexPoly(np.zeros_like(mask), bounds, 1).astype(bool)
    ratio = float(glare[region].mean())
    if (ratio > VISION['glare_threshold']
            or mark_component(region & (mask != 0), diameter_px, region.sum())):
        return _geometry_hold(ratio, trace)
    return Inspection(glare_pixel_ratio=ratio), None


class SimulationModel:
    """Only a known, locally trained synthetic model may issue bench verdicts."""
    def __init__(self, path):
        from ultralytics import YOLO
        self.model = YOLO(str(path), task='detect')
        if self.model.names != {0: 'sim_ring', 1: 'sim_visible_mark'}:
            raise ValueError('Wrong model labels for the simulated inspection')
        self.scores = []
        self.classify(np.zeros((44, 44, 3), dtype=np.uint8))

    def classify(self, roi):
        size = P['model_pixels']
        image = cv2.resize(roi, (size, size))
        pred = self.model.predict(image, imgsz=size, device=0, verbose=False,
                                  conf=min(0.05, P['min_confidence']))[0]
        self.scores = [(int(box.cls.item()), float(box.conf.item())) for box in pred.boxes]
        accepted = [c for c, score in self.scores if score >= P['min_confidence']]
        if len(accepted) != 1:
            return 'NONE'
        return 'NG' if accepted[0] == 1 else 'OK'


def model_crop(part, roi):
    scale = BENCH['bearings'][part][1] / BENCH['bearings']['608ZZ'][1]
    border = round((1 - scale) * roi.shape[0] / 2)
    return (roi[border:-border, border:-border] if border else roi), border


def scaled_surface(part, roi):
    crop, border = model_crop(part, roi)
    return cv2.GaussianBlur(crop, (3, 3), 0.8), border


def confirm_weak_surface(trace, classifier):
    """Permit one new exposure, never a pick, on conflicting weak small-ring scores."""
    scores = trace.get('candidates', [])
    if (trace.get('hold_reason') != 'surface_uncertain'
            or trace.get('surface_method') != 'sim_yolo'
            or trace.get('surface_contrast') != 'OK'
            or [label for label, _ in scores] != [1, 0]
            or not 0 <= scores[1][1] < scores[0][1] < P['min_confidence']):
        return False
    crop, border = scaled_surface(trace['geometry']['part_type'], trace['roi'])
    if not border:
        return False
    verdict = classifier.classify(crop)
    trace.update(confirm_candidates=classifier.scores, confirm_border_px=border)
    return verdict == 'OK'


def same_stop(first, second):
    """Compare native captures at the same stop within one pixel on the part plane."""
    a, b = first['geometry'], second['geometry']
    roi, other = first['roi'], second['roi']
    if (other is None or roi.shape != other.shape or np.array_equal(roi, other)
            or a['part_type'] != b['part_type']):
        return False
    delta = np.array([a[k] - b[k] for k in ('pick_x_m', 'pick_y_m', 'pick_z_m')])
    return bool(np.linalg.norm(delta) <= min(P['roi_m']/len(roi), BENCH['pick_tolerance_m']))


def near_diameter_cutoff(trace):
    """Keep the raw size, but defer decisions within the simulated fit error."""
    if 'measured_od_mm' not in trace:
        return False
    distance = min(abs(trace['measured_od_mm'] - cutoff * 1000)
                   for cutoff in P['diameter_607_range_m'])
    guard = P['diameter_guard_m'][trace['diameter_method']] * 1000
    trace.update(cutoff_distance_mm=distance, diameter_guard_mm=guard)
    return not distance > guard + 1e-9


def optical_retry(trace):
    """Only retry measured, native simulated rings inside a single service call."""
    # The focus measurement is emitted only for the native simulation profile.
    return (optical_profile('marker_focus' in trace) and trace.get('roi') is not None
            and trace.get('hold_reason') in
            ('focus_uncertain', 'reflection_uncertain', 'diameter_uncertain'))


def common_pose_stop(first, second, original, info):
    """Check motion in pixels, then measure both at the sharp frame's calibration.

    Defocus shifts ArUco edges and biases the scale of a separate pose fit.
    Neither frame may fail its own geometry checks. This remeasurement never
    supplies the actuator coordinates or changes either classification.
    """
    keys = ('marker_pixels', 'ring_center_px')
    if any(k not in t for k in keys for t in (first, second)):
        return False
    a, b = (np.asarray(t['marker_pixels']) for t in (first, second))
    shift = np.subtract(first['ring_center_px'], second['ring_center_px'])
    if (np.max(np.linalg.norm(a-b, axis=1)) > 1. or np.linalg.norm(shift) > 1.
            or np.linalg.norm(shift - (a-b).mean(axis=0)) > 1.):
        return False
    try:
        sharp_pose = Calibration.from_corners(b, info)
        options = {'belt': True} if is_belt_frame(info) else {}
        measured, roi = measure_ring(original, sharp_pose, **options)
    except CalibrationError:
        return False
    if (roi is None or measured.fail_code != 'NONE'
            or measured.part_type != first['geometry']['part_type']):
        return False
    return same_stop(dict(geometry=vars(measured), roi=roi), second)


def recapture_block(first, second, candidate, original, info, new_image):
    """Return a diagnostic reason, or None if this second exposure is conclusive."""
    if candidate.fail_code != 'NONE' or candidate.verdict not in ('OK', 'NG'):
        return 'second_uncertain'
    # A simultaneous focus, reflection or weak-score hold must not bypass OD checks.
    if first.get('diameter_uncertain'):
        if first['before_diameter'] != candidate.verdict:
            return 'conflicting_mark'
        if second.get('diameter_method') != first['diameter_method'] or 'measured_od_mm' not in second:
            return 'diameter_mismatch'
        # Both observations must be consistent with the same physical OD.
        drift = abs(first['measured_od_mm'] - second['measured_od_mm'])
        if not drift <= 2 * first['diameter_guard_mm']:
            return 'diameter_mismatch'
    if not optical_retry(first):
        if candidate.verdict == second.get('surface_contrast') == 'OK' and same_stop(first, second):
            return None
        return 'weak_retry'
    if not (second.get('marker_focus', 0.) >= FOCUS_RECOVERY):
        return 'focus_not_restored'
    if 'rim_focus' in first and not (second.get('rim_focus', 0.) >= RIM_RECOVERY):
        return 'rim_not_restored'
    if first['hold_reason'] == 'focus_uncertain':
        if not common_pose_stop(first, second, original, info):
            return 'stop_mismatch'
    elif not same_stop(first, second):
        return 'stop_mismatch'
    if second.get('surface_contrast') != candidate.verdict:
        return 'contrast_disagrees'
    if first.get('before_focus') == 'NG' and candidate.verdict == 'OK':
        return 'conflicting_mark'
    if first['hold_reason'] in ('focus_uncertain', 'diameter_uncertain'):
        part = '608ZZ' if candidate.part_type == 'DUMMY_608' else candidate.part_type
        radius = len(second['roi'])*BENCH['bearings'][part][1]/(2*P['roi_m'])
        error = focus_pair_error(original, new_image, second['ring_center_px'], radius)
        first['surface_rms'] = error
        if error is None or not error <= SURFACE_RMS_LIMIT:
            return 'surface_mismatch'
    return None


def classify_surface(part, roi, classifier, native, trace):
    if part == 'DUMMY_608':
        # The steel-only model was never trained on flat yellow plastic.
        trace.update(surface_method='sim_dummy_contrast', candidates=[])
        return trace['surface_contrast']
    # Match the 608 image scale using only the measured class. Keep the
    # unfiltered original for all optical and contrast checks.
    model_roi = roi
    if (trace.get('surface_projection') == 'belt_top_plane'
            or (optical_profile(native) and part == '606ZZ'
                and trace.get('diameter_method') == 'cylinder')):
        model_roi, trace['model_border_px'] = model_crop(part, roi)
    verdict = classifier.classify(model_roi)
    trace.update(surface_method='sim_yolo', candidates=classifier.scores)
    if not native or verdict == 'NG':
        return verdict
    if trace['surface_contrast'] == 'NG':
        trace['surface_method'] = 'sim_yolo_and_contrast'
        return 'NG'
    if verdict != 'NONE' or trace['surface_contrast'] != 'OK':
        return verdict
    candidates = classifier.scores
    if (not candidates or candidates[0][0] != 0
            or any(score >= P['min_confidence'] for _, score in candidates)):
        return 'NONE'
    # Give small rings the same sampling scale as the 608. Suppress jagged
    # simulation edges only after checking for a mark on the unfiltered image.
    retry, border = scaled_surface(part, roi)
    verdict = classifier.classify(retry)
    trace.update(surface_method='sim_yolo_resampled', initial_candidates=candidates,
                 candidates=classifier.scores, retry_border_px=border)
    return verdict


def inspect(bgr, info, classifier, trace=None):
    started = monotonic()
    if CFG['system']['mode'] not in ('sim', 'mock'):
        raise RuntimeError('This inspection model only accepts the simulated workcell')
    if trace is None:
        trace = {}
    result, roi = estimate(bgr, info, trace)
    trace.update(geometry=vars(result).copy(), roi=roi)
    if roi is not None:
        native = native_frame(info)
        proposed = classify_surface(result.part_type, roi, classifier, native, trace)
        result.verdict = guard_surface(result.part_type, roi, proposed, native, trace)
        if optical_profile(native) and near_diameter_cutoff(trace):
            trace.update(diameter_uncertain=True, before_diameter=result.verdict)
        if optical_profile(native) and (trace.get('marker_focus', 1.) < FOCUS_HOLD
                                        or trace.get('rim_focus', 1.) < RIM_HOLD):
            trace.update(hold_reason='focus_uncertain', before_focus=result.verdict,
                         focus_reason='marker' if trace.get('marker_focus', 1.) < FOCUS_HOLD else 'rim')
            result.verdict = 'NONE'
        elif trace.get('diameter_uncertain') and result.verdict in ('OK', 'NG'):
            trace.update(hold_reason='diameter_uncertain')
            result.verdict = 'NONE'
        if result.verdict == 'NONE':
            trace.setdefault('hold_reason', 'surface_uncertain')
            result = Inspection(part_type=result.part_type, glare_pixel_ratio=result.glare_pixel_ratio,
                                fail_code='VIS_GLARE_FAIL')
    result.step_ms = round((monotonic()-started)*1000)
    return result
