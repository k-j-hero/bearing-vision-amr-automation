"""F-C08 / F-A09. Single stopped belt ROI. Never load a mock classifier."""
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path

import numpy as np

from .calibration import CalibrationError
from .field_calibration import VISION_LIMIT, field_pose
from .inspection import Inspection, measure_ring
from .settings import BENCH, VISION

LABELS = ('608ZZ', '606ZZ', '607ZZ', 'DUMMY_608', 'NG')
REHEARSAL_LABELS = tuple('REHEARSAL_'+label for label in LABELS)
P = BENCH['inspection']


def checked_pose(bgr, info, serial, survey):
    """Require the surveyed sensor, calibration and marker placement on every capture."""
    try:
        expected = survey['camera']
        if (not isinstance(serial, str) or not serial.strip() or serial != survey['serial']
                or info.header.frame_id != expected['frame_id']
                or (info.width, info.height) != (expected['width'], expected['height'])
                or info.distortion_model != expected['distortion_model']
                or not np.array_equal(info.k, expected['k']) or not np.array_equal(info.d, expected['d'])):
            raise CalibrationError('Camera or calibration changed')
        pose = field_pose(bgr, info, **survey['marker'])
        original = np.asarray(survey['marker_pixels'], dtype=float)
        if original.shape != (4, 2) or not np.isfinite(original).all():
            raise CalibrationError('Invalid reference corners')
        current = pose.intersect(original, survey['marker']['marker_surface_z_m'])
        reference = pose.intersect(pose.marker_pixels, survey['marker']['marker_surface_z_m'])
        shift = np.max(np.linalg.norm(current-reference, axis=1))
        uncertainty = float(survey['measurement_uncertainty_m'])
        if not (0 <= uncertainty and shift+uncertainty < VISION_LIMIT):
            raise CalibrationError('Reference marker moved. Check independent control points again')
        return pose
    except (KeyError, AttributeError, TypeError) as exc:
        raise CalibrationError('Incomplete survey or CameraInfo') from exc


def crop(bgr, pose, pick):
    if bgr.shape != (VISION['image_height'], VISION['image_width'], 3) or bgr.dtype != np.uint8:
        raise CalibrationError('Expected native D435i colour')
    mid = np.array(pick, dtype=float)
    if mid.shape != (3,) or not np.isfinite(mid).all() or mid[2] <= 0:
        raise CalibrationError('Expected measured XYZ of the belt surface')
    mid[2] += BENCH['bearings']['608ZZ'][2]/2
    u, v = np.rint(pose.project(mid)).astype(int)
    half = round(P['roi_m'] * pose.scale_at(mid) / 2)
    if half < 1 or min(u, v, bgr.shape[1]-u, bgr.shape[0]-v) < half:
        raise CalibrationError('Inspection window clipped')
    return bgr[v-half:v+half, u-half:u+half].copy()


def digest(path):
    return sha256(Path(path).read_bytes()).hexdigest()


def survey_digest(survey):
    """Bind an evaluation to the calibration content, independent of JSON whitespace."""
    raw = json.dumps(survey, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return sha256(raw.encode()).hexdigest()


def evaluation_failures(metrics, weights_sha256, survey):
    """Shared acceptance checks for the offline report and the field host."""
    if not isinstance(metrics, dict) or not isinstance(survey, dict):
        raise ValueError('Field evaluation and survey must be JSON objects')

    def number(x):
        return type(x) in (int, float) and isfinite(x)

    def checksum(x):
        return isinstance(x, str) and len(x) == 64 and all(c in '0123456789abcdef' for c in x)

    failures = []
    if metrics.get('source') != 'd435i' or survey.get('rehearsal'):
        failures.append('source')
    if not checksum(weights_sha256) or metrics.get('sha256') != weights_sha256:
        failures.append('weights')
    if metrics.get('survey_sha256') != survey_digest(survey):
        failures.append('survey')
    for key in ('manifest_sha256', 'samples_sha256'):
        if not checksum(metrics.get(key)):
            failures.append(key)
    for key in ('accuracy', 'bearing_accuracy'):
        if not number(metrics.get(key)) or not .95 <= metrics[key] <= 1:
            failures.append(key)
    for key in ('wrong_size_rate', 'similar_confusion_rate'):
        if not number(metrics.get(key)) or not 0 <= metrics[key] < .03:
            failures.append(key)
    for key in ('ng_missed_as_ok', 'empty_false_detections'):
        if type(metrics.get(key)) is not int or metrics[key] != 0:
            failures.append(key)
    for key in ('ap50', 'val_ap50'):
        result = metrics.get(key)
        if (not isinstance(result, dict) or set(result) != set(LABELS)
                or any(not number(x) or not .9 <= x <= 1 for x in result.values())):
            failures.append(key)
    if not number(metrics.get('od_uncertainty_mm')) or metrics['od_uncertainty_mm'] <= 0:
        failures.append('od_uncertainty_mm')
    return failures


def validate_evaluation(metrics, weights_sha256, survey):
    failures = evaluation_failures(metrics, weights_sha256, survey)
    if failures:
        raise ValueError('Field evaluation not accepted: '+', '.join(failures))


class Detector:
    labels = LABELS

    def __init__(self, weights, approved_sha256, device=0):
        weights = Path(weights)
        if (not weights.is_file() or weights.suffix != '.pt' or weights.name.startswith('sim-')
                or digest(weights) != approved_sha256):
            raise ValueError('Use the reviewed field detector and its recorded SHA256')
        from ultralytics import YOLO
        self.model = YOLO(str(weights), task='detect')
        self.device = device
        if self.model.task != 'detect' or self.model.names != dict(enumerate(self.labels)):
            raise ValueError('Unexpected model task or F-C08 class order')

    def __call__(self, image):
        out, = self.model.predict(image, imgsz=P['model_pixels'], device=self.device, verbose=False)
        detections = []
        for c, score, box in zip(out.boxes.cls.cpu(), out.boxes.conf.cpu(),
                                 out.boxes.xywhn.cpu(), strict=True):
            if not float(c).is_integer() or not 0 <= float(c) < len(LABELS):
                raise ValueError('Unrecognized field detector class')
            detections.append((LABELS[int(c)], float(score), box.tolist()))
        return detections


def inspect_field(bgr, pose, pick, detector, uncertainty_mm, trace):
    if type(uncertainty_mm) not in (int, float) or not isfinite(uncertainty_mm) or uncertainty_mm <= 0:
        raise CalibrationError('Measure OD error on independent physical samples first')
    roi = crop(bgr, pose, pick)
    geometry, ring = measure_ring(bgr, pose, trace, field_pick=pick)
    trace['geometry'] = vars(geometry).copy()
    if geometry.fail_code != 'NONE':
        return geometry

    def hold(reason):
        trace['hold_reason'] = reason
        return Inspection(glare_pixel_ratio=geometry.glare_pixel_ratio, fail_code='VIS_GLARE_FAIL')

    objects = detector(roi)
    trace['detections'] = objects
    if ring is None:
        return hold('unconfirmed_geometry') if objects else geometry
    if len(objects) != 1:
        return hold('missing_or_multiple_detections')
    try:
        label, confidence, box = objects[0]
        box = np.asarray(box, dtype=float)
    except (ValueError, TypeError):
        return hold('detector_uncertain')
    if (label not in LABELS or type(confidence) not in (int, float)
            or not P['min_confidence'] <= confidence <= 1 or box.shape != (4,)
            or not np.isfinite(box).all() or np.any(box[2:] <= 0)
            or np.any(box[:2]-box[2:]/2 < 0) or np.any(box[:2]+box[2:]/2 > 1)):
        return hold('detector_uncertain')
    # A detection on the edge of the ROI must not be assigned to another ring.
    xyz = (geometry.pick_x_m, geometry.pick_y_m, (geometry.pick_z_m + pick[2])/2)
    if (not np.isfinite(xyz).all() or geometry.part_type not in BENCH['bearings']
            or not isfinite(trace.get('measured_od_mm', float('nan')))):
        return hold('invalid_ring')
    xy = pose.project(xyz)
    centre = pose.project([pick[0], pick[1], pick[2]+BENCH['bearings']['608ZZ'][2]/2])
    xy_norm = (xy-np.rint(centre))/roi.shape[0]+.5
    if np.any(abs(xy_norm-box[:2]) >= np.asarray(box[2:])/2):
        return hold('box_and_ring_disagree')
    if any(abs(trace['measured_od_mm']-cut*1000) <= uncertainty_mm+1e-9
           for cut in P['diameter_607_range_m']):
        return hold('od_uncertain')
    if label == 'DUMMY_608' and geometry.part_type == '608ZZ':
        geometry.part_type = label
    if label not in ('NG', geometry.part_type):
        return hold('od_and_model_disagree')
    # Reproject the measured centre onto the actual mid-plane for this type.
    if 'pick_top_z_m' in trace:
        top = trace['pick_top_z_m'].get(geometry.part_type)
        if type(top) not in (int, float) or not isfinite(top) or not pick[2] < top < pose.origin[2]:
            raise CalibrationError('Measured part height unavailable')
        measured = pose.intersect(xy, (pick[2]+top)/2)
        if np.linalg.norm(measured[:2]-pick[:2]) > BENCH['pick_tolerance_m']:
            return hold('corrected_centre_outside_stop')
        geometry.pick_x_m, geometry.pick_y_m = map(float, measured[:2])
        geometry.pick_z_m = top
    geometry.verdict = 'NG' if label == 'NG' else 'OK'
    return geometry
