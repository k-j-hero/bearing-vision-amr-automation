"""Opt-in loose-feed geometry, with a synthetic camera and no hardware."""
import numpy as np
import pytest

from bearing_workcell.calibration import Calibration
from bearing_workcell.inspection import estimate, inspect, measure_ring
from bearing_workcell.overhead import project
from bearing_workcell.settings import BENCH, CFG, OFFSETS
from test_inspection_hold import classifier_with, scene


@pytest.fixture
def loose_feed(monkeypatch):
    monkeypatch.setenv('BEARING_SIM_RANDOM_ENTRY', '1')
    monkeypatch.setitem(CFG['system'], 'mode', 'sim')


@pytest.mark.parametrize('dx', [-15, 15])
@pytest.mark.parametrize('dy', [-8, 8])
def test_full_ring_at_entry_corners(loose_feed, dx, dy):
    image, info = scene((dx, dy))
    model = classifier_with([(0, .95)])
    trace = {}
    result = inspect(image, info, model, trace)
    assert (result.part_type, result.verdict, result.fail_code) == ('608ZZ', 'OK', 'NONE')
    x, y, _ = OFFSETS['conveyor_pick_zone']
    assert result.pick_x_m == pytest.approx(x + dx/1000, abs=.0004)
    assert result.pick_y_m == pytest.approx(y + dy/1000, abs=.0004)
    assert trace['entry_miss_mm'] < .4
    assert trace['measured_od_mm'] == pytest.approx(21.9, abs=.6)


@pytest.mark.parametrize('offset', [(19, 0), (-19, 0), (0, 12), (0, -12), (17.5, 10.5)])
def test_transport_miss_is_not_a_pick(loose_feed, offset):
    model = classifier_with([(0, .95)])
    trace = {}
    result = inspect(*scene(offset), model, trace)
    assert result.fail_code == 'VIS_GLARE_FAIL'
    assert result.pick_x_m == result.pick_y_m == result.pick_z_m == 0.
    assert trace['hold_reason'] == 'pick_center_outside_tolerance'
    assert trace['entry_miss_mm'] > BENCH['pick_tolerance_m']*1000
    model.model.predict.assert_not_called()


def test_bright_chute_does_not_change_threshold_or_model_crop(monkeypatch):
    image, info = scene()
    # Darker steel with a brighter chute just outside the nominal window.
    image[image == 180] = 90
    x, y, z = OFFSETS['conveyor_pick_zone']
    u, v = np.rint(project((x, y, z + BENCH['bearings']['608ZZ'][2]/2), info)).astype(int)
    image[v-110:v+110, u+76:u+110] = 220
    monkeypatch.delenv('BEARING_SIM_RANDOM_ENTRY', raising=False)
    original, crop = estimate(image, info)
    assert original.part_type == '608ZZ' and crop is not None
    monkeypatch.setenv('BEARING_SIM_RANDOM_ENTRY', '1')
    current, enlarged = estimate(image, info)
    assert current.part_type == original.part_type
    np.testing.assert_array_equal(enlarged, crop)


@pytest.mark.parametrize('mode,field,flag', [
    ('real', False, '1'), ('sim', True, '1'), ('sim', False, '0'), ('mock', False, 'yes'),
])
def test_nominal_and_field_guards_are_not_relaxed(monkeypatch, mode, field, flag):
    image, info = scene((5, 0))
    camera = Calibration.from_frame(image, info)
    monkeypatch.setenv('BEARING_SIM_RANDOM_ENTRY', flag)
    monkeypatch.setitem(CFG['system'], 'mode', mode)
    nominal = OFFSETS['conveyor_pick_zone'] if field else None
    trace = {}
    result, crop = measure_ring(image, camera, trace, field_pick=nominal)
    assert crop is None and result.fail_code == 'VIS_GLARE_FAIL'
    assert trace['hold_reason'] == 'pick_center_outside_tolerance'
    assert 'entry_miss_mm' not in trace


def test_off_axis_glare_and_empty_belt_skip_classifier(loose_feed):
    model = classifier_with([(0, .95)])
    glare = inspect(*scene((15, 8), glare=True), model)
    empty = inspect(*scene(empty=True), model)
    assert glare.fail_code == 'VIS_GLARE_FAIL'
    assert empty.part_type == 'UNKNOWN' and empty.fail_code == 'NONE'
    model.model.predict.assert_not_called()
