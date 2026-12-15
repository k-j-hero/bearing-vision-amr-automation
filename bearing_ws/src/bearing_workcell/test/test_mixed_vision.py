"""Regression checks for the simulated plastic ring and the 720p quality gate."""
from pathlib import Path
from runpy import run_path
from types import SimpleNamespace
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import pytest

from bearing_workcell.calibration import Calibration
from bearing_workcell.inspection import classify_surface, inspect, surface_contrast
from bearing_workcell.settings import BENCH, CFG, OFFSETS, resolution
from bearing_workcell.vision_score import disposition


def test_all_mixed_world_cameras_publish_lossless_rgb(tmp_path, monkeypatch):
    tool = Path(__file__).resolve().parents[1] / 'tools/check_mixed_vision.py'
    monkeypatch.chdir(tmp_path)
    folder = tmp_path / 'logs/dev/mixed'
    run_path(str(tool))['make'](folder)
    plugins = ET.parse(folder / 'mixed.world').findall(".//sensor[@type='camera']/plugin")
    assert len(plugins) == 20
    assert {p.findtext('ros/namespace') for p in plugins} == {f'/calibration_{i}' for i in range(20)}
    for plugin in plugins:
        assert plugin.findtext('camera_name') == 'rgb'
        assert plugin.findtext("ros/parameter[@name='.rgb.image_raw.format']") == 'png'
        assert plugin.find("ros/parameter[@name='.color.image_raw.format']") is None


def ring(monkeypatch, part='608ZZ', colour=(69, 103, 106), score=False):
    """Isolate the material and shape test from the separately tested marker fit."""
    width, height = resolution(False)
    info = SimpleNamespace(width=width, height=height)
    image = np.full((height, width, 3), 15, np.uint8)
    centre = (width // 2, height // 2)
    scale = 2000.
    inner, outer = BENCH['bearings'][part][:2]
    cv2.circle(image, centre, round(outer * scale / 2), colour, -1)
    cv2.circle(image, centre, round(inner * scale / 2), (15,) * 3, -1)
    if score:
        middle = centre[1] - round(scale * (inner + outer) / 4)
        cv2.line(image, (centre[0]-6, middle), (centre[0]+6, middle), (180,) * 3, 1)
    x, y, _ = OFFSETS['conveyor_pick_zone']
    camera = SimpleNamespace(
        rms_px=0.,
        origin=np.asarray(OFFSETS['camera_d435i']),
        scale_at=lambda xyz: scale,
        project=lambda xyz: np.array(centre),
        intersect=lambda pixel, plane: np.array([x, y, plane]),
    )
    monkeypatch.setattr(Calibration, 'from_frame', lambda image, info: camera)
    return image, info


@pytest.mark.parametrize('score, expected', [(False, 'OK'), (True, 'NG')])
def test_flat_yellow_dummy_uses_dedicated_surface_check(monkeypatch, score, expected):
    steel = Mock()
    trace = {}
    result = inspect(*ring(monkeypatch, score=score), steel, trace)
    assert (result.part_type, result.verdict, result.fail_code) == ('DUMMY_608', expected, 'NONE')
    assert trace['surface_method'] == 'sim_dummy_contrast'
    assert result.pick_z_m == pytest.approx(OFFSETS['conveyor_pick_zone'][2] + BENCH['bearings']['608ZZ'][2])
    steel.classify.assert_not_called()


@pytest.mark.parametrize('part,colour', [
    ('608ZZ', (73, 65, 56)), ('606ZZ', (69, 103, 106)), ('607ZZ', (69, 103, 106)),
])
def test_colour_alone_cannot_override_diameter(monkeypatch, part, colour):
    classifier = Mock(scores=[(0, .9)])
    classifier.classify.return_value = 'OK'
    result = inspect(*ring(monkeypatch, part, colour), classifier)
    assert (result.part_type, result.verdict) == (part, 'OK')
    classifier.classify.assert_called_once()


@pytest.mark.parametrize('native,method,contrast,expected', [
    (True, 'cylinder', 'OK', 'OK'), (True, 'cylinder', 'NG', 'NG'),
    (True, 'ellipse', 'OK', 'OK'), (False, 'ellipse', 'OK', 'OK')])
def test_small_ring_detector_scale_preserves_raw_surface(native, method, contrast, expected):
    roi = np.arange(86*86*3, dtype=np.uint8).reshape(86, 86, 3)
    before = roi.copy()
    classifier = Mock(scores=[(0, .89)])
    classifier.classify.return_value = 'OK'
    trace = dict(surface_contrast=contrast, diameter_method=method)
    assert classify_surface('606ZZ', roi, classifier, native, trace) == expected
    classifier.classify.assert_called_once()
    b = trace.get('model_border_px', 0)
    assert b == (10 if native and method == 'cylinder' else 0)
    np.testing.assert_array_equal(classifier.classify.call_args.args[0], before[b:86-b, b:86-b])
    np.testing.assert_array_equal(roi, before)


def test_mark_detected_on_unfiltered_image_prevents_false_ok(monkeypatch):
    classifier = Mock(scores=[(0, .83)])
    classifier.classify.return_value = 'OK'
    trace = {}
    result = inspect(*ring(monkeypatch, colour=(73, 65, 56), score=True), classifier, trace)
    assert (result.part_type, result.verdict) == ('608ZZ', 'NG')
    assert trace['surface_method'] == 'sim_yolo_and_contrast'
    classifier.classify.assert_called_once()


@pytest.mark.parametrize('mode,native,expected', [
    ('sim', True, 'NG'), ('mock', True, 'NG'), ('real', True, 'OK'), ('sim', False, 'OK'),
])
def test_local_contrast_check_is_limited_to_native_simulation(monkeypatch, mode, native, expected):
    monkeypatch.setitem(CFG['system'], 'mode', mode)
    gray = np.full((32, 32), 100, np.uint8)
    gray[10, 6:24] = 120
    band = np.ones_like(gray, dtype=bool)
    trace = {}
    assert surface_contrast(gray, band, 32, True, native=native, trace=trace) == expected
    assert bool(trace.get('local_contrast_mark')) == (expected == 'NG')


def test_local_contrast_rejects_isolated_noise_and_broad_lighting_changes():
    gray = np.full((32, 32), 100, np.uint8)
    gray[3:9, 6:24] = 119
    gray[20, ::3] = 120
    band = np.ones_like(gray, dtype=bool)
    assert surface_contrast(gray, band, 32, True, native=True) == 'OK'


def test_weak_mark_prevents_false_ok_on_simulated_dummy(monkeypatch):
    image, info = ring(monkeypatch)
    y, x = info.height // 2, info.width // 2
    image[y-15, x-6:x+7] = 120
    trace = {}
    result = inspect(image, info, Mock(), trace)
    assert (result.part_type, result.verdict) == ('DUMMY_608', 'NG')
    assert trace['local_contrast_mark']


def test_dummy_is_not_a_real_camera_model(monkeypatch):
    monkeypatch.setitem(CFG['system'], 'mode', 'real')
    with pytest.raises(RuntimeError, match='simulated'):
        inspect(*ring(monkeypatch), Mock())


def test_dummy_disposition_respects_work_order():
    assert disposition(('DUMMY_608', 'OK', 'NONE'), 'DUMMY_608') == 'ACCEPT'
    assert disposition(('DUMMY_608', 'NG', 'NONE'), 'DUMMY_608') == 'DEFECT'
    assert disposition(('DUMMY_608', 'OK', 'NONE'), '608ZZ') == 'WRONG_SIZE'


@pytest.mark.parametrize('scores,native,contrast', [
    ([], True, 'OK'),
    ([(1, .49)], True, 'OK'),
    ([(0, .75), (1, .66)], True, 'OK'),
    ([(0, .48)], False, 'OK'),
    ([(0, .48)], True, 'NONE'),
])
def test_no_retry_when_uncertain_or_low_resolution(scores, native, contrast):
    classifier = Mock(scores=scores)
    classifier.classify.return_value = 'NONE'
    crop = np.zeros((86, 86, 3), np.uint8)
    trace = {'surface_contrast': contrast}
    assert classify_surface('606ZZ', crop, classifier, native, trace) == 'NONE'
    classifier.classify.assert_called_once()


@pytest.mark.parametrize('second', ['NONE', 'OK', 'NG'])
def test_one_scale_retry_keeps_initial_scores_and_respects_second_verdict(second):
    classifier = Mock()
    scores = [[(0, .48), (1, .18)], [(0, .45)] if second == 'NONE' else [(int(second == 'NG'), .91)]]

    def classify(roi):
        first = roi.shape[0] == 86
        classifier.scores = scores[0 if first else 1]
        return 'NONE' if first else second

    classifier.classify.side_effect = classify
    trace = {'surface_contrast': 'OK'}
    crop = np.full((86, 86, 3), 70, np.uint8)
    assert classify_surface('606ZZ', crop, classifier, True, trace) == second
    assert classifier.classify.call_count == 2
    assert trace['initial_candidates'] == scores[0]
    assert trace['candidates'] == scores[1]
    assert trace['retry_border_px'] == 10
