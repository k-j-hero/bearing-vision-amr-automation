"""One additional native exposure within a single simulated inspection request."""
import json
from time import monotonic
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, CompressedImage

from bearing_workcell import inspection
from bearing_workcell.camera import Camera
from bearing_workcell.jetson import InspectionWorker
from bearing_workcell.review import advice
from bearing_workcell.settings import CFG, resolution
from bearing_workcell.surface_guard import (FOCUS_HOLD, FOCUS_RECOVERY, RIM_HOLD, RIM_RECOVERY,
                                           SURFACE_RMS_LIMIT, focus_pair_error, marker_focus, rim_focus)


def test_marker_focus_responds_to_defocus_and_ignores_background():
    original = np.zeros((160, 160, 3), np.uint8)
    pixels = np.indices((120, 120)) // 20
    original[20:140, 20:140] = (pixels.sum(axis=0) % 2 * 180)[:, :, None]
    box = (20, 20, 120, 120)
    sharp = marker_focus(original, box)
    blurred = cv2.GaussianBlur(original, (0, 0), 1.8)
    assert marker_focus(blurred, box) < FOCUS_HOLD < FOCUS_RECOVERY < sharp
    assert marker_focus(original // 2, box) == pytest.approx(sharp)
    original[:20] = 255
    assert marker_focus(original, box) == pytest.approx(sharp)
    assert marker_focus(original, (0, 0, 10, 10)) == 0
    assert marker_focus(original, (-1, 0, 5, 5)) == 0


def test_rim_focus_requires_visible_outer_edges():
    raw = np.full((88, 88), 40, np.uint8)
    centre = (44, 44)
    assert rim_focus(raw, centre, 22) == 0
    cv2.circle(raw, centre, 22, 160, -1)
    cv2.circle(raw, centre, 8, 40, -1)
    assert rim_focus(raw, centre, 22) >= RIM_RECOVERY
    assert rim_focus(cv2.GaussianBlur(raw, (0, 0), 1.8), centre, 22) < RIM_HOLD
    assert rim_focus(raw, (20, 44), 22) == 0
    assert rim_focus(raw, centre, np.nan) == 0


@pytest.mark.parametrize('motion', [False, True])
def test_same_location_changed_surface_rejected(motion):
    raw = np.full((90, 90, 3), 30, np.uint8)
    centre = (45, 45)
    cv2.circle(raw, centre, 22, (150,)*3, -1)
    cv2.circle(raw, centre, 8, (30,)*3, -1)
    first = cv2.blur(raw, (7, 1)) if motion else cv2.GaussianBlur(raw, (0, 0), 1.8)
    assert focus_pair_error(first, raw, centre, 22) <= SURFACE_RMS_LIMIT
    cv2.line(raw, (38, 31), (52, 31), (255,)*3, 2)
    assert focus_pair_error(first, raw, centre, 22) > SURFACE_RMS_LIMIT
    assert focus_pair_error(first, raw, (11, 45), 22) is None
    assert focus_pair_error(first, raw[:-1], centre, 22) is None


def native(stamp, pixel):
    width, height = resolution(False)
    info = CameraInfo(width=width, height=height, k=[931., 0., width/2, 0., 931., height/2, 0., 0., 1.])
    info.header.frame_id = 'camera_d435i_optical_frame'
    info.header.stamp.sec = stamp
    ok, blob = cv2.imencode('.png', np.full((height, width, 3), pixel, dtype=np.uint8))
    assert ok
    return CompressedImage(header=info.header, data=blob.tobytes(), format='png'), info


@pytest.fixture
def bench(monkeypatch):
    pairs = [native(1, 98), native(2, 102)]
    camera = Camera(Mock(), compressed=True, native_png=True)
    camera.pair = Mock(side_effect=pairs)
    worker = object.__new__(InspectionWorker)
    worker.classifier = Mock(scores=[(0, .90)])
    worker.classifier.classify.side_effect = ['OK', 'OK']
    settings = dict(first=.15, second=.6, contrast='OK', delta=0., reflection=False)

    def estimate(image, info, trace):
        initial = info.header.stamp.sec == 1
        trace.update(marker_pixels=[[5., 5.], [105., 5.], [105., 105.], [5., 105.]],
                     ring_center_px=[600., 360.])
        trace.update(marker_focus=settings['first' if initial else 'second'],
                     surface_contrast='OK' if initial else settings['contrast'])
        if 'rim' in settings:
            value = settings['rim'][int(not initial)]
            if value is not None:
                trace['rim_focus'] = value
        roi = image[:88, :88].copy()
        if initial and settings['reflection']:
            cv2.ellipse(roi, (44, 29), (10, 2), 0, 0, 360, (175, 160, 145), -1)
        x = .195 if initial else .195 + settings['delta']
        return inspection.Inspection('608ZZ', 'NONE', .01, x, -.01, .067), roi

    monkeypatch.setattr(inspection, 'estimate', estimate)
    monkeypatch.setattr(inspection.Calibration, 'from_corners', lambda *_: object())
    monkeypatch.setattr(inspection, 'measure_ring', lambda image, camera: (
        inspection.Inspection('608ZZ', 'NONE', .01, .195, -.01, .067), image[:88, :88].copy()))
    return worker, camera, pairs, settings


@pytest.mark.parametrize('later,changed,block', [
    (RIM_RECOVERY, False, None), (RIM_HOLD, False, 'rim_not_restored'),
    (.12, False, 'second_uncertain'), (None, False, 'rim_not_restored'),
    (.45, True, 'surface_mismatch')])
def test_sharp_marker_does_not_clear_blurred_ring(bench, later, changed, block):
    worker, camera, pairs, state = bench
    state.update(first=.6, rim=(.18, later))
    if changed:
        pairs[1] = native(2, 125)
    result, chosen, trace = worker.capture(camera, monotonic())
    assert camera.pair.call_count == 2
    assert (trace if block else trace['alternate'])['focus_reason'] == 'rim'
    if block:
        assert trace['recapture_block'] == block
        assert result.verdict == 'NONE' and result.fail_code == 'VIS_GLARE_FAIL'
        assert (result.pick_x_m, result.pick_y_m, result.pick_z_m) == (0., 0., 0.)
        assert chosen is pairs[0]
    else:
        assert chosen is pairs[1] and trace['recapture'] == 'confirmed' and result.verdict == 'OK'


@pytest.mark.parametrize('reflection', [False, True])
@pytest.mark.parametrize('verdict', ['NG', 'OK'])
def test_second_capture_requires_fresh_measurement_and_agreement(bench, reflection, verdict):
    worker, camera, pairs, state = bench
    state.update(first=.65 if reflection else .15, reflection=reflection,
                 contrast=verdict, delta=.0002)
    worker.classifier.classify.side_effect = ['NG' if reflection else 'OK', verdict]
    result, chosen, trace = worker.capture(camera, monotonic())
    assert (result.verdict, result.fail_code) == (verdict, 'NONE')
    assert result.pick_x_m == pytest.approx(.1952)
    assert trace['recapture'] == 'confirmed'
    assert chosen is pairs[1] and trace['_alternate_pair'] is pairs[0]
    assert camera.pair.call_count == 2 and camera.pair.call_args.kwargs['fresh']
    options = camera.pair.call_args.kwargs
    assert 0 < options['since'] < options['deadline']
    first = trace['alternate']
    assert first['hold_reason'] == ('reflection_uncertain' if reflection else 'focus_uncertain')
    assert first['result']['pick_x_m'] == 0. and first['result']['verdict'] == 'NONE'
    assert '확인' in advice(first) or '재촬영' in advice(first)
    json.dumps(first['result'], allow_nan=False)


@pytest.mark.parametrize('failure', ['same_roi', 'moved', 'late', 'old_stamp', 'different_info',
                                     'low_focus', 'still_blurred', 'missing', 'contrast',
                                     'first_ng', 'second_ng', 'second_unknown', 'no_budget'])
def test_uncertain_exposure_never_releases_the_pick(bench, failure, monkeypatch):
    worker, camera, pairs, state = bench
    t = monotonic()
    if failure == 'same_roi':
        pairs[1][0].data = pairs[0][0].data
    elif failure == 'moved':
        state['delta'] = .0006
    elif failure == 'late':
        # Force the check after the second inference beyond the request budget.
        def classify(_):
            if worker.classifier.classify.call_count == 2:
                monkeypatch.setattr('bearing_workcell.jetson.monotonic', lambda: t + 1.)
            return 'OK'
        worker.classifier.classify.side_effect = classify
    elif failure == 'old_stamp':
        camera.pair.side_effect = [pairs[0], pairs[0]]
    elif failure == 'different_info':
        pairs[1][1].k[0] += 1.
    elif failure == 'low_focus':
        state['second'] = .28
    elif failure == 'still_blurred':
        state['second'] = .15
    elif failure == 'missing':
        camera.pair.side_effect = [pairs[0], TimeoutError('COM_TIMEOUT')]
    elif failure == 'contrast':
        state['contrast'] = 'NONE'
    elif failure == 'first_ng':
        worker.classifier.classify.side_effect = ['NG', 'OK']
    elif failure == 'second_ng':
        worker.classifier.classify.side_effect = ['OK', 'NG']
    elif failure == 'second_unknown':
        worker.classifier.classify.side_effect = ['OK', 'NONE']
    elif failure == 'no_budget':
        t -= 1
    result, chosen, trace = worker.capture(camera, t)
    assert chosen is pairs[0] and trace['hold_reason'] == 'focus_uncertain'
    assert camera.pair.call_count == (1 if failure == 'no_budget' else 2)
    assert trace['recapture'] != 'confirmed' and 'error' not in trace
    assert (result.verdict, result.fail_code) == ('NONE', 'VIS_GLARE_FAIL')
    assert (result.pick_x_m, result.pick_y_m, result.pick_z_m) == (0., 0., 0.)


@pytest.mark.parametrize('mode, tag', [('mock', 'dev_test'), ('sim', 'baseline_sim')])
def test_optical_policy_is_disabled_outside_development(bench, monkeypatch, mode, tag):
    worker, camera, pairs, _ = bench
    monkeypatch.setitem(CFG['system'], 'mode', mode)
    monkeypatch.setitem(CFG['system'], 'exp_tag', tag)
    result, chosen, trace = worker.capture(camera, monotonic())
    assert chosen is pairs[0] and result.verdict == 'OK'
    assert 'recapture' not in trace and camera.pair.call_count == 1


@pytest.mark.parametrize('movement', ['marker', 'centre', 'relative', 'no_marker', 'different_part'])
def test_sharp_pose_must_not_hide_motion(bench, monkeypatch, movement):
    worker, camera, pairs, state = bench
    estimate = inspection.estimate

    def moving(image, info, trace):
        geometry, roi = estimate(image, info, trace)
        if info.header.stamp.sec == 2:
            if movement == 'marker':
                trace['marker_pixels'][1][0] += 1.01
            elif movement == 'centre':
                trace['ring_center_px'][1] += 1.01
            elif movement == 'relative':
                for corner in trace['marker_pixels']:
                    corner[0] -= .7
                trace['ring_center_px'][0] += .7
            elif movement == 'no_marker':
                del trace['marker_pixels']
            elif movement == 'different_part':
                geometry.part_type = '607ZZ'
        return geometry, roi

    monkeypatch.setattr(inspection, 'estimate', moving)
    result, chosen, trace = worker.capture(camera, monotonic())
    assert trace['recapture_block'] == 'stop_mismatch'
    assert chosen is pairs[0] and result.verdict == 'NONE'
    assert (result.pick_x_m, result.pick_y_m, result.pick_z_m) == (0., 0., 0.)


def test_sharp_pose_requires_a_second_valid_measurement(bench, monkeypatch):
    worker, camera, pairs, _ = bench
    monkeypatch.setattr(inspection, 'measure_ring', lambda *_: (
        inspection.Inspection(fail_code='VIS_GLARE_FAIL'), None))
    result, chosen, trace = worker.capture(camera, monotonic())
    assert chosen is pairs[0] and result.fail_code == 'VIS_GLARE_FAIL'
    assert trace['recapture_block'] == 'stop_mismatch'


@pytest.mark.parametrize('second,method,verdict,block', [
    (20.48, 'cylinder', 'OK', 'second_uncertain'),
    (20.55, 'cylinder', 'OK', None),
    (20.90, 'ellipse', 'OK', 'diameter_mismatch'),
    (21.90, 'cylinder', 'OK', 'diameter_mismatch'),
    (20.55, 'cylinder', 'NG', 'conflicting_mark'),
])
@pytest.mark.parametrize('blurred', [False, True])
def test_size_boundary_needs_consistent_fresh_measurement(bench, monkeypatch, second, method,
                                                          verdict, block, blurred):
    worker, camera, pairs, state = bench
    state.update(first=.15 if blurred else .6, rim=(.5, .5))
    worker.classifier.classify.side_effect = [verdict, 'OK']
    estimate = inspection.estimate

    def measure(image, info, trace):
        first = info.header.stamp.sec == 1
        trace.update(measured_od_mm=20.45 if first else second,
                     diameter_method='cylinder' if first else method)
        return estimate(image, info, trace)

    monkeypatch.setattr(inspection, 'estimate', measure)
    result, chosen, trace = worker.capture(camera, monotonic())
    assert camera.pair.call_count == 2
    first = trace if block else trace['alternate']
    assert first['hold_reason'] == ('focus_uncertain' if blurred else 'diameter_uncertain')
    assert first['diameter_uncertain']
    assert first['before_diameter'] == verdict
    if block:
        assert trace['recapture_block'] == block and chosen is pairs[0]
        assert result.fail_code == 'VIS_GLARE_FAIL' and result.verdict == 'NONE'
        assert (result.pick_x_m, result.pick_y_m, result.pick_z_m) == (0., 0., 0.)
        if not blurred:
            assert '외경' in advice(dict(trace, result=vars(result)))
    else:
        assert trace['recapture'] == 'confirmed' and chosen is pairs[1]
        assert result.verdict == 'OK' and result.fail_code == 'NONE'
