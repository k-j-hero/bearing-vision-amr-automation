"""Synthetic ROI controls for the native dev_test guard. No GPU or camera."""
from dataclasses import asdict
import json
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from bearing_workcell import inspection
from bearing_workcell.review import advice
from bearing_workcell.settings import CFG, resolution
from bearing_workcell.surface_guard import guard_surface


def ring(glint=False, mark=False):
    roi = np.full((88, 88, 3), 98, np.uint8)
    if glint:
        cv2.ellipse(roi, (44, 29), (10, 2), 0, 0, 360, (175, 160, 145), -1)
    if mark:
        cv2.line(roi, (36, 59), (52, 59), (130,)*3, 2)
    return roi


@pytest.mark.parametrize('turns', range(4))
def test_low_contrast_mark_including_wraparound(turns):
    trace = dict(surface_method='sim_yolo')
    roi = np.rot90(ring(mark=True), turns).copy()
    assert guard_surface('608ZZ', roi, 'OK', True, trace) == 'NG'
    assert trace['surface_method'] == 'sim_angular_mark'
    assert trace['proposed_method'] == 'sim_yolo'
    assert trace['proposed_verdict'] == 'OK'
    assert trace['surface_evidence']['angular_ratio'] > 1.
    json.dumps(trace, allow_nan=False)


@pytest.mark.parametrize('proposed', ['OK', 'NG', 'NONE'])
def test_plateau_blocks_approval_and_separation(monkeypatch, proposed):
    def estimate(image, info, trace):
        trace['surface_contrast'] = 'OK'
        return inspection.Inspection('608ZZ', 'NONE', .02, .15, .06, .009), ring(glint=True)

    monkeypatch.setattr(inspection, 'estimate', estimate)
    model = Mock(scores=[(1, .45), (0, .35)])
    model.classify.return_value = proposed
    width, height = resolution(False)
    trace = {}
    answer = inspection.inspect(None, SimpleNamespace(width=width, height=height), model, trace)
    assert (answer.verdict, answer.fail_code) == ('NONE', 'VIS_GLARE_FAIL')
    assert (answer.pick_x_m, answer.pick_y_m, answer.pick_z_m) == (0., 0., 0.)
    assert answer.glare_pixel_ratio == .02
    assert trace['hold_reason'] == 'reflection_uncertain'
    assert trace['reflection_evidence']['area_fraction'] > 0.
    assert '재촬영' in advice(dict(trace, result=asdict(answer)))
    assert not inspection.confirm_weak_surface(trace, model)
    model.classify.assert_called_once()
    json.dumps(trace['reflection_evidence'], allow_nan=False)


def test_separate_mark_still_blocks_normal_tray():
    for original, expected in [('OK', 'NG'), ('NG', 'NG'), ('NONE', 'NONE')]:
        trace = {}
        assert guard_surface('608ZZ', ring(True, True), original, True, trace) == expected
        assert trace.get('hold_reason') is None


@pytest.mark.parametrize('value', [0, 80, 160, 255])
def test_no_new_verdict_on_flat_field_or_isolated_noise(value):
    roi = np.full_like(ring(), value)
    roi[30, 44] = 255
    for verdict in ('OK', 'NONE', 'NG'):
        assert guard_surface('608ZZ', roi, verdict, True, {}) == verdict


@pytest.mark.parametrize('mode, tag, native', [
    ('sim', 'dev_test', False), ('sim', 'baseline_sim', True),
    ('real', 'dev_test', True), ('mock', 'dev_test', True),
])
def test_no_effect_outside_native_sim_test(monkeypatch, mode, tag, native):
    monkeypatch.setitem(CFG['system'], 'mode', mode)
    monkeypatch.setitem(CFG['system'], 'exp_tag', tag)
    trace = {}
    assert guard_surface('608ZZ', ring(mark=True), 'OK', native, trace) == 'OK'
    assert guard_surface('608ZZ', ring(glint=True), 'NG', native, trace) == 'NG'
    assert trace == {}
