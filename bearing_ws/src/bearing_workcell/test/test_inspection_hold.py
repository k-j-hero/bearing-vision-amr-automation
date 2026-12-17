"""Synthetic frames exercise the inspection service decision without moving hardware."""
from math import tan
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from bearing_workcell.inspection import SimulationModel, inspect
from bearing_workcell.overhead import marker_dictionary, project
from bearing_workcell.review import advice
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.vision_score import disposition


def scene(offset_mm=(0, 0), empty=False, glare=False):
    width, height = 1920, 1080
    f = width / (2 * tan(BENCH['camera_hfov_rad'] / 2))
    info = SimpleNamespace(width=width, height=height, k=[f, 0, (width-1)/2, 0, f, (height-1)/2, 0, 0, 1])
    image = np.full((height, width, 3), 30, np.uint8)
    # Rasterize the physical 50 mm marker at its projected subpixel edges.
    # Rounding its side or centre before rendering would change the simulated pose.
    marker_fn = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    marker = marker_fn(marker_dictionary(), BENCH['marker_id'], 6)
    hside = BENCH['marker_side_m'] / 2
    corner = project((-hside, -hside, BENCH['marker_surface_z_m']), info)
    end = project((hside, hside, BENCH['marker_surface_z_m']), info)
    left, top = np.floor(corner - 12).astype(int)
    right, bottom = np.ceil(end + 12).astype(int)
    n = 8
    yy, xx = np.indices(((bottom-top)*n, (right-left)*n))
    cols = np.floor((left - .5 + (xx+.5)/n - corner[0]) * 6 / (end[0]-corner[0])).astype(int)
    rows = np.floor((top - .5 + (yy+.5)/n - corner[1]) * 6 / (end[1]-corner[1])).astype(int)
    paper = np.full(rows.shape, 255, np.uint8)
    inside = (cols >= 0) & (cols < 6) & (rows >= 0) & (rows < 6)
    paper[inside] = marker[rows[inside], cols[inside]]
    image[top:bottom, left:right] = cv2.resize(paper, (right-left,bottom-top), interpolation=cv2.INTER_AREA)[:, :, None]
    if not empty:
        inner, outer, thickness, _ = BENCH['bearings']['608ZZ']
        x, y, z = OFFSETS['conveyor_pick_zone']
        plane = z + thickness / 2
        scale = f / (OFFSETS['camera_d435i'][2] - plane)
        center = project((x + offset_mm[0]/1000, y + offset_mm[1]/1000, plane), info)
        pixel = tuple(np.rint(center * 256).astype(int))
        cv2.circle(image, pixel, round(outer * scale * 128), (180,)*3, -1, cv2.LINE_AA, 8)
        cv2.circle(image, pixel, round(inner * scale * 128), (30,)*3, -1, cv2.LINE_AA, 8)
        if glare:
            cv2.circle(image, pixel, round(outer * scale * 256 / 3), (255,)*3, -1, cv2.LINE_AA, 8)
    return image, info


def classifier_with(candidates):
    classifier = SimulationModel.__new__(SimulationModel)
    classifier.model = Mock()
    boxes = [SimpleNamespace(cls=np.array(cls), conf=np.array(score)) for cls, score in candidates]
    classifier.model.predict.return_value = [SimpleNamespace(boxes=boxes)]
    return classifier


def check_hold(result, part):
    response = (result.part_type, result.verdict, result.fail_code)
    assert response == (part, 'NONE', 'VIS_GLARE_FAIL')
    assert disposition(response, '608ZZ') == 'HOLD'
    assert (result.pick_x_m, result.pick_y_m, result.pick_z_m) == (0., 0., 0.)


@pytest.mark.parametrize('offset_mm', [(4, 0), (-4, 0), (0, 4), (0, -4)])
def test_visible_ring_outside_pick_tolerance(offset_mm):
    classifier = classifier_with([(0, 0.95)])
    trace = {}
    result = inspect(*scene(offset_mm), classifier, trace)
    check_hold(result, '608ZZ')
    classifier.model.predict.assert_not_called()
    assert trace['hold_reason'] == 'pick_center_outside_tolerance'
    assert trace['pick_center_offset_mm'] == pytest.approx(4, abs=0.3)
    assert '정지 위치' in advice(dict(trace, result=vars(result)))


@pytest.mark.parametrize('candidates', [[], [(0, 0.3)], [(0, 0.88), (1, 0.8)]])
def test_visible_ring_with_uncertain_surface(candidates):
    trace = {}
    result = inspect(*scene(), classifier_with(candidates), trace)
    check_hold(result, '608ZZ')
    assert trace['hold_reason'] == 'surface_uncertain'
    assert trace['geometry']['part_type'] == '608ZZ'
    assert trace['geometry']['pick_z_m'] > 0
    assert trace['candidates'] == candidates
    assert '후보' in advice(dict(trace, result=vars(result)))


def test_empty_belt_produces_no_part():
    classifier = classifier_with([(0, 0.95)])
    trace = {}
    result = inspect(*scene(empty=True), classifier, trace)
    assert (result.part_type, result.verdict, result.fail_code) == ('UNKNOWN', 'NONE', 'NONE')
    assert 'hold_reason' not in trace
    classifier.model.predict.assert_not_called()


def test_glare_prevents_inference():
    classifier = classifier_with([(0, 0.95)])
    trace = {}
    result = inspect(*scene(glare=True), classifier, trace)
    check_hold(result, 'UNKNOWN')
    assert trace['hold_reason'] == 'glare'
    assert '노출' in advice(dict(trace, result=vars(result)))
    classifier.model.predict.assert_not_called()


@pytest.mark.parametrize('label,verdict', [(0, 'OK'), (1, 'NG')])
def test_confident_ring_inside_pick_tolerance(label, verdict):
    trace = {}
    result = inspect(*scene((2, 0)), classifier_with([(label, 0.9)]), trace)
    assert (result.part_type, result.verdict, result.fail_code) == ('608ZZ', verdict, 'NONE')
    assert result.pick_x_m == pytest.approx(OFFSETS['conveyor_pick_zone'][0] + .002, abs=.0003)
    assert 'hold_reason' not in trace
