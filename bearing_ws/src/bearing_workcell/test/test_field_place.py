"""Synthetic pinhole checks, not claims about physical seating."""
import cv2
import numpy as np
import pytest

from bearing_workcell.calibration import CalibrationError
from bearing_workcell.field_place import measure_place
from bearing_workcell.settings import BENCH


class Project:
    def __init__(self, scale):
        self.pixels = scale

    def scale_at(self, point):
        return self.pixels

    def project(self, pts):
        return pts[..., :2]*self.pixels+160


def evaluate(part, scale, shift=0, failure='', uncertainty=.0001, *, oversize_px=0, **dimensions):
    blank = np.full((320, 320, 3), 35, np.uint8)
    last = blank.copy()
    bore, od, height, _ = BENCH['bearings']['608ZZ' if part == 'DUMMY_608' else part]
    center = (160+shift, 160)
    if failure != 'missing':
        cv2.circle(last, center, round(od*scale/2)+oversize_px, (165,)*3, -1)
    if failure != 'solid':
        cv2.circle(last, center, round(bore*scale/2)-1, (35,)*3, -1)
    if failure == 'glare':
        cv2.circle(last, center, round(od*scale/2), (255,)*3, -1)
    if failure == 'existing':
        blank = last
    pose = Project(scale)
    return measure_place((blank, pose), (last, pose), (0, 0, .0121), part, height, uncertainty,
                         **dimensions)


@pytest.mark.parametrize('part', BENCH['bearings'])
@pytest.mark.parametrize('scale', [1800, 3200])
def test_place(part, scale):
    result = evaluate(part, scale)
    assert result.placed and result.fail_code == 'NONE'
    assert result.place_err_mm < .1


@pytest.mark.parametrize('reason', ['solid', 'glare', 'existing', 'missing'])
def test_no_credit(reason):
    result = evaluate('608ZZ', 1800, failure=reason)
    assert not result.placed
    assert result.fail_code == ('VIS_GLARE_FAIL' if reason == 'glare' else 'JIG_GRASP_FAIL')


def test_offset_and_uncertainty():
    assert evaluate('608ZZ', 3200, 1).placed
    assert not evaluate('608ZZ', 3200, 1, uncertainty=.0003).placed
    offset = evaluate('608ZZ', 3200, 4)
    assert not offset.placed and offset.place_err_mm == pytest.approx(1.25, abs=.05)
    with pytest.raises(CalibrationError):
        evaluate('608ZZ', 1800, uncertainty=float('nan'))


@pytest.mark.parametrize('part', ['608ZZ', 'DUMMY_608'])
def test_effective_bore_and_lot_od_tighten_together(part):
    # The one-pixel shift and radial uncertainty total 0.4125 mm.
    assert evaluate(part, 3200, 1, bore_mm=22.8).placed
    assert evaluate(part, 3200, 1, max_od_mm=22.).placed
    result = evaluate(part, 3200, 1, bore_mm=22.8, max_od_mm=22.)
    assert not result.placed and result.fail_code == 'JIG_GRASP_FAIL'
    assert result.place_err_mm == pytest.approx(.3125, abs=.001)
    assert not evaluate(part, 3200, bore_mm=21.9, max_od_mm=22.).placed


def test_field_dimensions_never_relax_the_design_limit():
    original = evaluate('608ZZ', 3200, 1, uncertainty=.0003)
    assert not original.placed
    assert evaluate('608ZZ', 3200, 1, uncertainty=.0003,
                    bore_mm=23.5, max_od_mm=21.8) == original
    assert evaluate('608ZZ', 3200, uncertainty=.00049, max_od_mm=22.).placed
    assert not evaluate('608ZZ', 3200, uncertainty=.0005, max_od_mm=22.).placed
    assert not evaluate('608ZZ', 3200, uncertainty=.0004, bore_mm=22.8, max_od_mm=22.).placed


def test_visible_ring_larger_than_reviewed_lot_is_not_accepted():
    assert evaluate('608ZZ', 3200, oversize_px=2).placed
    result = evaluate('608ZZ', 3200, max_od_mm=22., oversize_px=2)
    assert not result.placed and result.fail_code == 'JIG_GRASP_FAIL'


@pytest.mark.parametrize('key', ['bore_mm', 'max_od_mm'])
@pytest.mark.parametrize('invalid', [True, '23', 0, -22., .022, 32., float('nan'), float('inf')])
def test_invalid_measurement_or_wrong_units(key, invalid):
    with pytest.raises(CalibrationError):
        evaluate('608ZZ', 3200, **{key: invalid})


@pytest.mark.parametrize('part', BENCH['bearings'])
def test_diameters_are_bound_to_the_requested_size(part):
    od_mm = BENCH['bearings'][part][1]*1000
    assert evaluate(part, 3200, bore_mm=23., max_od_mm=od_mm).placed
    with pytest.raises(CalibrationError):
        evaluate(part, 3200, max_od_mm=17. if part == '608ZZ' else 22.)
