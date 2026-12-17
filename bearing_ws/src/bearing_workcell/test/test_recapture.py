"""Single-request native camera recapture. No camera, CUDA or ROS graph needed."""
from hashlib import sha256
import json
from time import monotonic
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, CompressedImage

from bearing_workcell import inspection
from bearing_workcell.camera import Camera
from bearing_workcell.evidence import Evidence
from bearing_workcell.jetson import InspectionWorker
from bearing_workcell.settings import resolution


class Scores:
    def __init__(self, outputs):
        self.outputs = iter(outputs)

    def classify(self, crop):
        self.scores = next(self.outputs)
        kept = [c for c, p in self.scores if p >= inspection.P['min_confidence']]
        return ('OK' if kept[0] == 0 else 'NG') if len(kept) == 1 else 'NONE'


def exposure(stamp, value):
    w, h = resolution(False)
    info = CameraInfo(width=w, height=h, k=[931., 0., w/2, 0., 931., h/2, 0., 0., 1.])
    info.header.frame_id = 'camera_d435i_optical_frame'
    info.header.stamp.sec = stamp
    ok, png = cv2.imencode('.png', np.full((h, w, 3), value, np.uint8))
    assert ok
    return CompressedImage(header=info.header, format='png', data=png.tobytes()), info


@pytest.fixture
def station(monkeypatch):
    first, next_frame = exposure(1, 90), exposure(2, 91)
    camera = Camera(Mock(), compressed=True, native_png=True)
    state = dict(part='606ZZ', x=.195, contrast='OK')

    def estimate(image, info, trace):
        first_image = info.header.stamp.sec == 1
        trace['surface_contrast'] = 'OK' if first_image else state['contrast']
        result = inspection.Inspection(part_type='606ZZ' if first_image else state['part'],
                                       pick_x_m=.195 if first_image else state['x'],
                                       pick_y_m=-.01, pick_z_m=.066)
        return result, image[:86, :86].copy()

    monkeypatch.setattr(inspection, 'estimate', estimate)
    worker = object.__new__(InspectionWorker)
    worker.classifier = Scores([[(1, .518), (0, .217)], [(0, .945)],
                                [(0, .414), (1, .307)], [(0, .943)]])
    camera.pair = Mock(side_effect=[first, next_frame])
    return worker, camera, first, next_frame, state


def test_reinspection_keeps_two_raw_captures_for_one_response(station, tmp_path):
    worker, camera, first, second, _ = station
    result, pair, trace = worker.capture(camera, monotonic())
    assert result.verdict == 'OK' and pair is second and trace['recapture'] == 'confirmed'
    assert camera.pair.call_count == 2 and camera.pair.call_args.kwargs['fresh']
    assert trace['alternate']['result']['pick_x_m'] == 0.
    errors = []
    writer = Evidence(tmp_path, errors.append)
    trace.update(received_ns=100, result=vars(result))
    writer.submit(trace, pair, trace.pop('roi'))
    writer.close()
    assert not errors
    files = list(writer.root.glob('*/inspection.json'))
    assert len(files) == 1
    stored = json.loads(files[0].read_text())
    for frame, record, name in [(first, stored['alternate'], 'alternate.png'),
                                (second, stored, 'source.png')]:
        payload = files[0].with_name(name).read_bytes()
        assert payload == bytes(frame[0].data) and sha256(payload).hexdigest() == record['sha256']
        assert record['frame_wait_ms'] >= 0
    assert stored['alternate']['confirm_candidates'] == [[0, .945]]


@pytest.mark.parametrize('case', ['same', 'old', 'calibration', 'moved', 'changed_size',
                                  'mark', 'ng', 'uncertain', 'timeout', 'expired'])
def test_unconfirmed_recapture_keeps_pick_blocked(station, case):
    worker, camera, first, second, state = station
    if case == 'same':
        second[0].data = first[0].data
    elif case == 'old':
        camera.pair.side_effect = [first, first]
    elif case == 'calibration':
        second[1].k[0] += 1.
    elif case == 'moved':
        state['x'] += .001
    elif case == 'changed_size':
        state['part'] = '607ZZ'
    elif case == 'mark':
        state['contrast'] = 'NG'
    elif case in ('ng', 'uncertain'):
        worker.classifier = Scores([[(1, .518), (0, .217)], [(0, .945)],
                                    [(1, .95)] if case == 'ng' else []])
    elif case == 'timeout':
        camera.pair.side_effect = [first, TimeoutError('missing frame')]
    start = monotonic() - (1. if case == 'expired' else 0.)
    result, pair, trace = worker.capture(camera, start)
    assert camera.pair.call_count == (1 if case == 'expired' else 2)
    assert pair is first and 'error' not in trace
    assert (result.verdict, result.fail_code) == ('NONE', 'VIS_GLARE_FAIL')
    assert (result.pick_x_m, result.pick_y_m, result.pick_z_m) == (0., 0., 0.)


@pytest.mark.parametrize('scores,verdict', [
    ([[(1, .55), (0, .2)]], 'NG'), ([[(1, .56), (0, .88)]], 'NONE'),
    ([[(1, .52)]], 'NONE'), ([[]], 'NONE'),
    ([[(1, .52), (0, .22)], [(1, .96)]], 'NONE'),
    ([[(1, .52), (0, .22)], [(0, .52)]], 'NONE'),
])
def test_no_further_exposure_for_defect_or_missing_confirmation(station, scores, verdict):
    worker, camera, first, _, _ = station
    worker.classifier = Scores(scores)
    result, pair, trace = worker.capture(camera, monotonic())
    assert result.verdict == verdict and pair is first and 'error' not in trace
    camera.pair.assert_called_once_with(fresh=True)
