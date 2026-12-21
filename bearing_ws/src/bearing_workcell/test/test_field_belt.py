"""Conveyor measurements are independent of the Gazebo fixture and never enable outputs."""
from copy import deepcopy

import pytest
import yaml

from bearing_workcell import field_belt, field_host, field_routes
from bearing_workcell.evidence import new_run
from bearing_workcell.settings import BENCH, CFG, OFFSETS, VISION, belt_travel_m
from route_examples import example


@pytest.fixture
def measurements():
    survey, routes, axes = example()
    survey.update(measurement_uncertainty_m=.0001, checks={'belt': {'max_mm': .2}})
    data = dict(step_pulses=CFG['conveyor']['step_pulses'], flat_length_mm=225.5,
                usable_width_mm=99, entry_inset_mm=24, pick_to_exit_mm=25, min_side_mm=45,
                frame_top_mm=62, max_od_mm=22, stop_xy_mm=[[195, -10], [194.7, -9.6], [195.1, -10]])
    return data, survey, routes, axes


def test_worst_radial_stop_and_full_live_margin(measurements):
    data, survey, routes, axes = measurements
    report = field_belt.check_belt(data, survey)
    assert report['travel_mm'] == pytest.approx(176.5)
    assert report['peak_mm'] == pytest.approx(.5)
    assert report['stop_bound_mm'] == pytest.approx(.8)
    assert report['clearance_mm'] == pytest.approx(dict(entry_inset_mm=9.7, pick_to_exit_mm=10.7,
                                                        min_side_mm=30.7))
    survey['belt_check'] = report
    assert field_routes.validate_routes(survey, routes, axes)['routes_checked'] == 39


@pytest.mark.parametrize('changes,reason', [
    ({'step_pulses': 1}, 'pulses'),
    ({'flat_length_mm': .226}, 'span'),
    ({'entry_inset_mm': 14.29}, 'entry_inset'),
    ({'pick_to_exit_mm': 14.2}, 'pick_to_exit'),
    ({'usable_width_mm': 76}, 'side'),
    ({'min_side_mm': 14}, 'min_side'),
    ({'max_od_mm': float('nan')}, 'max_od'),
    ({'max_od_mm': .022}, 'max_od'),
    ({'frame_top_mm': 51}, 'frame'),
    ({'stop_xy_mm': [[195, -10]]}, 'three'),
    ({'stop_xy_mm': [[True, -10]]*3}, 'finite'),
    ({'stop_xy_mm': [[195, -10]]*2+[[197, -8]]}, 'Worst stop'),
])
def test_incomplete_or_insufficient_profile_blocks(measurements, changes, reason):
    data, survey, _, _ = measurements
    with pytest.raises(ValueError, match=reason):
        field_belt.check_belt({**data, **changes}, survey)


def test_belt_template_cannot_pass_and_camera_uncertainty_counts(measurements):
    data, survey, _, _ = measurements
    with pytest.raises(ValueError):
        field_belt.check_belt(field_belt.template(), survey)
    survey['checks']['belt']['max_mm'] = 1.4
    with pytest.raises(ValueError, match='calibration'):
        field_belt.check_belt(data, survey)


@pytest.mark.parametrize('fault,reason', [('stop', 'pick radius'), ('frame', 'frame'), ('lot', 'lot OD')])
def test_tighter_route_limits_still_apply(measurements, fault, reason):
    data, survey, routes, axes = measurements
    if fault == 'stop':
        data['stop_xy_mm'].append([195, -9.2])  # 1.1 mm total, inside 3 mm but outside this route.
    elif fault == 'frame':
        data['frame_top_mm'] = 76.5
    else:
        survey['print_fit']['max_od_mm']['608ZZ'] = 22.1
    survey['belt_check'] = field_belt.check_belt(data, survey)
    with pytest.raises(ValueError, match=reason):
        field_routes.validate_routes(survey, routes, axes)


def test_sim_snapshot_and_measured_site_height_take_precedence(tmp_path, measurements):
    data, survey, _, _ = measurements
    assert yaml.safe_load((new_run(tmp_path, 'sim')/'config.yaml').read_text()) == CFG
    original = deepcopy(CFG)
    try:
        config = yaml.safe_load(field_host.CONFIG.read_text())
        config['system']['mode'] = 'real'
        config['workspace_offsets_m']['conveyor_pick_zone'][2] = config['vision']['conveyor_surface_z_m'] = .057
        field_host.activate(config)
        assert OFFSETS['conveyor_pick_zone'][2] == VISION['conveyor_surface_z_m'] == .057
        with pytest.raises(ValueError, match='height'):
            field_belt.check_belt(data, survey)
        survey['workspace_offsets_m']['conveyor_pick_zone'][2] = survey['vision']['conveyor_surface_z_m'] = .057
        assert field_belt.check_belt(data, survey)['samples'] == 3
        assert yaml.safe_load((new_run(tmp_path, 'field')/'config.yaml').read_text()) == config
    finally:
        for key, value in original.items():
            CFG[key].clear()
            CFG[key].update(value)


def test_simulation_rejects_invalid_flat_span_or_tight_inset(monkeypatch):
    from bearing_workcell.conveyor import spawn_position
    monkeypatch.setitem(BENCH, 'roller_spacing_m', .260)
    with pytest.raises(ValueError, match='flat run'):
        belt_travel_m()
    monkeypatch.setitem(BENCH, 'belt_end_margin_m', .013)
    for seed in (-1, 1):
        with pytest.raises(RuntimeError, match='entry range'):
            spawn_position((0, 0, 0), seed, 0)
