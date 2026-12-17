"""Small offline probes only. No full sweep or simulator process."""
from copy import deepcopy
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from bearing_workcell.overhead import project
from bearing_workcell.settings import OFFSETS
from bearing_workcell.tray import TrayProfile

SPEC = importlib.util.spec_from_file_location(
    'placement_sweep', Path(__file__).resolve().parents[1]/'tools/placement_sweep.py')
sweep = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(sweep)


@pytest.fixture
def tiny(monkeypatch):
    # Exercise real IK/FK on one real pocket, never run the full cohort in pytest.
    pocket = TrayProfile.TEAM.pockets()[0]
    monkeypatch.setattr(TrayProfile, 'pockets', lambda self: [pocket])
    monkeypatch.setattr(sweep, 'SLOTS', ('slot_a_origin',))
    return sweep


def test_design_unique_per_signed_axis_and_nominal_projection():
    cases = list(sweep.cases())
    assert len(cases) == len(set(cases)) == 57
    for key, axis, value in cases[1:]:
        assert (key, axis, -value) in cases
    assert ('stop_mm', 'y', 5) in cases and ('camera_tilt_deg', 'x', -5) in cases
    info, render = sweep.camera()
    for point in [*sweep.marker(), sweep.BELT, sweep.BASE]:
        np.testing.assert_allclose(render(point), project(point, info), atol=1e-9)


def test_calibration_reprojects_a_held_out_target_and_checks_roi(tiny):
    case = tiny.evaluate('camera_height_mm', 'z', 30, step_px=0.)
    assert case['before']['pick_error_mm'] > tiny.CAL_MM
    assert 'calibration_residual' in case['before']['geometry_blocks']
    assert case['after']['pick_error_mm'] < .001
    assert case['after']['table_max_mm'] < .001
    assert case['after']['full_roi']


def test_tilt_and_signed_hold_margin(tiny):
    row = tiny.evaluate('camera_tilt_deg', 'x', -1, step_px=0.)
    assert row['before']['pick_error_mm'] > tiny.CAL_MM
    assert row['after']['pick_error_mm'] < .001
    assert row['after']['stop_margin_mm'] > 0
    with pytest.raises(ValueError):
        tiny.evaluate('stop_mm', 'z', 1)


def test_installation_does_not_relabel_stop_jitter_as_belt_translation(tiny):
    fixed = tiny.evaluate('conveyor_mm', 'x', 20, step_px=0.)
    assert not fixed['before']['full_roi']
    assert fixed['after']['full_roi'] and fixed['after']['stop_offset_mm'] < .001
    assert not fixed['after']['fixed_stop_window']
    assert fixed['after']['planner_offset_mm']['belt'][0] == pytest.approx(20., abs=.001)
    jitter = tiny.evaluate('stop_mm', 'y', -5, step_px=0.)
    for label in ('before', 'after'):
        assert jitter[label]['stop_offset_mm'] == pytest.approx(5., abs=.001)
        assert jitter[label]['stop_margin_mm'] < 0
        assert 'stop_window' in jitter[label]['geometry_blocks']


@pytest.mark.parametrize('factor, expected_mm', [('base_mm', 5), ('tray_mm', -5)])
def test_independent_teach_does_not_change_frozen_offsets(tiny, factor, expected_mm):
    snapshot = deepcopy(OFFSETS)
    case = tiny.evaluate(factor, 'x', 5, step_px=0.)
    assert case['before']['pockets'][0]['tcp_delta_mm'][0] == pytest.approx(expected_mm, abs=.01)
    assert 'insufficient_radial_clearance' in case['before']['geometry_blocks']
    assert case['after']['max_release_tcp_xy_mm'] < .01
    assert case['after']['fixed_grid_window'] == (factor != 'tray_mm')
    assert snapshot == OFFSETS


def test_bad_observation_and_unreachable_points_are_not_zero_errors(tiny, monkeypatch):
    invalid = np.array([-1., -1., 0.])
    record = tiny.tcp_check(invalid, invalid, tiny.BASE, tiny.BASE, tiny.H['lift_pose_m'])
    assert record['tcp_xy_mm'] is None and 'ik_error' in record
    monkeypatch.setattr(tiny, 'marker', lambda: np.zeros((4, 3)))
    row = tiny.evaluate('nominal', '-', 0)
    for label in ('before', 'after'):
        assert row[label]['geometry_blocks'] == ['missing_observation']


def test_single_record_uses_exclusive_dev_file(tiny, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(tiny, 'cases', lambda: iter([('nominal', '-', 0)]))
    with pytest.raises(ValueError):
        tiny.report(Path('logs/exp/sweep.json'), .25)
    path = Path('logs/dev/sweep.json')
    tiny.report(path, .25)
    data = json.loads(path.read_text())
    assert data['cases'] == 1 and data['rows'][0]['before']['pocket_reachable'] == 1
    assert data['rows'][0]['before']['pick_error_mm'] == data['rows'][0]['after']['pick_error_mm']
    with pytest.raises(ValueError):
        tiny.report(path, .25)
