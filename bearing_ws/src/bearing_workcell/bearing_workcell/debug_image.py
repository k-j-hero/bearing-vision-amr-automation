"""Render ROS-TOP-04 from the captured frame and its own inspection trace."""
from copy import deepcopy

import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage

from .calibration import Calibration, CalibrationError, marker_corners
from .settings import BENCH, OFFSETS


CYAN = (250, 218, 72)
GOLD = (45, 196, 255)
WHITE = (248, 248, 248)
STATUS = {'OK': (125, 243, 95), 'NG': (88, 85, 255), 'HOLD': GOLD, 'EMPTY': WHITE}


def draw_geometry(image, info, geometry):
    """The cyan box is the stop measurement window, never a YOLO prediction."""
    width = image.shape[1]
    stroke = max(1, width // 540)
    try:
        corners = marker_corners(image)
        cv2.polylines(image, [np.rint(corners).astype(np.int32)], True, CYAN, stroke, cv2.LINE_AA)
    except (CalibrationError, cv2.error):
        return 'ArUco unavailable', None
    try:
        camera = Calibration.from_corners(corners, info)
        x, y, z = OFFSETS['conveyor_pick_zone']
        nominal = (x, y, z + BENCH['bearings']['608ZZ'][2]/2)
        half = round(BENCH['inspection']['roi_m'] * camera.scale_at(nominal) / 2)
        u, v = np.rint(camera.project(nominal)).astype(int)
        if half < 1 or min(u, v, width-u, image.shape[0]-v) < half:
            raise CalibrationError('Inspection window off screen')
        cv2.rectangle(image, (u-half, v-half), (u+half-1, v+half-1), CYAN, stroke, cv2.LINE_AA)
        cv2.drawMarker(image, (u, v), CYAN, cv2.MARKER_CROSS, max(7, half//2), stroke)
        measured = None
        # The service returns the top Z, but fits the silhouette on the midplane.
        if geometry.get('pick_z_m', 0.) > z:
            point = (geometry['pick_x_m'], geometry['pick_y_m'], (geometry['pick_z_m'] + z)/2)
            measured = tuple(np.rint(camera.project(point)).astype(int))
            cv2.circle(image, measured, max(3, half//6), GOLD, stroke, cv2.LINE_AA)
            cv2.circle(image, measured, stroke, GOLD, -1)
        return f"ArUco {BENCH['marker_id']}   RMS {camera.rms_px:.2f} px", measured
    except (CalibrationError, cv2.error):
        return 'ArUco visible / ROI unavailable', None


def draw_panel(image, trace, marker, measured):
    result = trace.get('result') or {}
    part = result.get('part_type', 'UNKNOWN')
    fail = result.get('fail_code', 'NONE')
    verdict = result.get('verdict', 'NONE')
    reason = trace.get('hold_reason', '')
    if fail != 'NONE' or reason or not result:
        verdict = 'HOLD'
    elif verdict == 'NONE':
        verdict = 'EMPTY' if part == 'UNKNOWN' else 'HOLD'
    offset = trace.get('pick_center_offset_mm')
    error = 'n/a' if offset is None else f'{offset:.3f} mm'
    model = trace.get('model_sha256', '')[:10] or 'n/a'
    labels = {0: 'ring', 1: 'mark'}
    scores = [f"{labels.get(i, i)} {p:.2f}" for i, p in trace.get('candidates', [])[:2]]
    lines = [
        (f'SIM   {verdict}   {part}', STATUS[verdict]),
        (f'{fail}  {reason}' if verdict == 'HOLD' else f"{result.get('step_ms', 0)} ms", WHITE),
        (marker, CYAN),
        ('+ Measure ROI / stop centre', CYAN),
        ('o Ring centre' if measured is not None else 'Ring centre unavailable', GOLD),
        (f'Pick offset {error}   Place n/a', WHITE),
        (trace.get('surface_method', 'No surface check'), WHITE),
        (f"YOLO  {'   '.join(scores) or 'n/a'}", WHITE),
        (f'Weights  {model}', WHITE),
    ]
    height, width = image.shape[:2]
    line = max(1, min(height // 12, width // 36))
    left = width * 3 // 5
    panel = image[:line*(len(lines)+1), left:]
    panel[:] = cv2.addWeighted(panel, .12, np.full_like(panel, (29, 20, 14)), .88, 0.)
    for index, (text, colour) in enumerate(lines, 1):
        font = cv2.FONT_HERSHEY_SIMPLEX
        extent = cv2.getTextSize(text, font, 1., 1)[0][0]
        size = min(line / 47, (width-left-line) / max(1, extent))
        cv2.putText(image, text, (left+line//2, line*index), font, size, colour, 1, cv2.LINE_AA)


def make_debug_image(pair, trace) -> CompressedImage:
    """Do not reclassify the part or consume any mutable evidence from the writer."""
    source, info = pair
    data = np.frombuffer(source.data, np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
    if image is None or image.shape[:2] != (info.height, info.width):
        raise ValueError('Missing debug frame or CameraInfo size mismatch')
    if trace.get('discarded') is True:
        # The captured geometry belongs to the rejected inference, not the final response.
        trace = dict(result=trace['result'], model_sha256=trace.get('model_sha256', ''),
                     hold_reason=f"DISCARDED  {trace.get('error', '')}")
    marker, measured = draw_geometry(image, info, trace.get('geometry') or {})
    draw_panel(image, trace, marker, measured)
    ok, output = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise ValueError('Could not encode inspection debug JPEG')
    return CompressedImage(header=deepcopy(source.header), format='jpeg', data=output.tobytes())
