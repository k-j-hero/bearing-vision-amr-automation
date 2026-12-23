"""Offline route matrix checks. No ROS graph or device is started."""
from dataclasses import asdict, replace
import json
from math import tau
from pathlib import Path

import numpy as np
import pytest

from bearing_workcell import field_arm, field_routes as review
from bearing_workcell.field_cycle import STAGES
from bearing_workcell.jaw_geometry import NORMALS, jaw_support, meshes, transformed, under
from bearing_workcell.kinematics import TCP, _rotation
from bearing_workcell.settings import ARM, BENCH, CFG, OFFSETS
from bearing_workcell.tray_profile import SUCTION_V2, TEAM_PRINT
from bearing_workcell.tray_policy import MAX_XY_ERROR_MM
from route_examples import _pose, example, print_report


@pytest.fixture(autouse=True)
def no_arm(monkeypatch):
    monkeypatch.setattr(field_arm._Bus, 'open', lambda: pytest.fail('No serial access'))


@pytest.mark.parametrize('dummy', [False, True])
def test_encoder_fk_for_every_destination(dummy):
    survey, routes, axes = example(dummy)
    checked = review.validate_routes(survey, routes, axes)
    assert checked['motion_authorized'] is False and checked['endpoints_only'] is False
    assert checked['dummy'] is dummy
    assert checked['routes_checked'] == (52 if dummy else 39)
    assert checked['tray_routes'] == (48 if dummy else 36)
    assert checked['ng_routes'] == (4 if dummy else 3)
    assert {(r['part'], r['slot'], r['index']) for r in checked['cases']} == routes.keys()
    assert all(0 < r['fk_xy_mm'] <= MAX_XY_ERROR_MM for r in checked['cases'])
    assert all(r['release_gap_mm'] > 0 for r in checked['cases'])
    json.dumps(checked, allow_nan=False)


def _suction_example(opened=.10):
    """Synthetic encoder readings only. The feeder opening stays wider than the tray opening."""
    survey, routes, axes = example()
    survey.update(tray_profile=SUCTION_V2, tray_floor_m=.011)
    fit = survey['print_fit']
    fit.update(tray_profile=SUCTION_V2, handle_error_mm=.5)
    for slot in review.SLOTS:
        x, y, z = OFFSETS[slot.lower()+'_origin']
        survey['pockets_m'][slot] = [
            [x+dx, y+dy, z+.011] for dy in (-.027, .027) for dx in (-.035, 0., .035)]
    for key, route in routes.items():
        part, slot, index = key
        clear = (*route.clear_rad[:-1], opened)
        steps = dict(route.steps)
        steps['RETRACT_CLEAR'] = clear
        if slot != 'NG_ZONE':
            tx, ty, seat = survey['pockets_m'][slot][index]
            # Synthetic measured release 0.05 mm under the nominal drop, within z_error_mm.
            lower = seat+BENCH['bearings'][part][2]/2+(fit['drop_mm']-.05)/1000
            for stage, z in [('TRANSFER', .054), ('INSERT', .027), ('LOWER', lower),
                             ('RELEASE', lower), ('WITHDRAW', .027), ('RAISE', .054)]:
                steps[stage] = (*_pose(tx, ty, z), steps[stage][-1])
        for stage in ('ABOVE', 'RELEASE', 'WITHDRAW', 'RAISE'):
            if stage in steps:
                steps[stage] = (*steps[stage][:-1], opened)
        routes[key] = replace(route, clear_rad=clear, steps=tuple(steps.items()))
    return survey, routes, axes


@pytest.mark.parametrize('opened', [.100, .105])
def test_v2_wall_screen_includes_both_slots_and_full_opening_sweep(opened):
    checked = review.validate_routes(*_suction_example(opened))
    assert checked['tray_profile'] == SUCTION_V2 and not checked['motion_authorized']
    assert (checked['tray_routes'], checked['ng_routes']) == (36, 3)
    cases = [r['descent'] for r in checked['cases'] if r['slot'] != 'NG_ZONE']
    assert len(cases) == 36 and all(r['jaw_wall_mm'] > 0 for r in cases)


def test_v2_rejects_excess_opening_before_and_after_encoder_rounding():
    # Independently clip the actual moving finger at Z=22.5 mm for the demo's
    # 608ZZ release height. At the leftmost pocket the wall starts at X=-60.2 mm.
    _, moving, hinge = meshes()
    finger = (transformed(moving@_rotation(0., 0., .18).T, hinge)-TCP)*[-1., -1., 1.]
    clipped = under(finger, .0225-(.011+.0069/2+.004))
    assert -.035+clipped[:, 0].min() < -.0602
    for angle in (.10501, .18):
        with pytest.raises(ValueError, match='Gripper opening'):
            review.validate_routes(*_suction_example(opened=angle))


def test_swept_support_bounds_include_actual_finger_mesh():
    fixed, moving, hinge = meshes()
    extent, radius = jaw_support(.02, .105)
    for q in np.linspace(.02, .105, 9):
        finger = transformed(moving@_rotation(0., 0., q).T, hinge)
        points = np.concatenate((fixed, finger)).reshape(-1, 3)-TCP
        assert np.all(points@NORMALS.T <= extent+1e-12)
        assert np.linalg.norm(points, axis=1).max() <= radius+1e-12


@pytest.mark.parametrize('fault', ['missing_profile', 'wrong_profile', 'wrong_grid',
                                   'seat', 'rim', 'no_wall_bound', 'wall', 'z_error'])
def test_v2_rejects_inconsistent_surveys_or_wall_interference(fault):
    survey, routes, axes = _suction_example()
    fit = survey['print_fit']
    match = 'tray profiles'
    if fault == 'missing_profile':
        del fit['tray_profile']
    elif fault == 'wrong_profile':
        survey['tray_profile'] = TEAM_PRINT
    elif fault == 'wrong_grid':
        survey['pockets_m']['SLOT_A'][0][1] += .011
        match = 'pocket identity'
    elif fault == 'seat':
        survey['tray_floor_m'] = .0024
        match = 'seat height'
    elif fault == 'rim':
        fit['rim_z_mm']['SLOT_B/3'] = 24.
        match = 'pocket heights'
    elif fault == 'no_wall_bound':
        fit['handle_error_mm'] = np.nan
        match = 'wall error bound'
    elif fault == 'wall':
        fit['handle_error_mm'] = 2.
        match = 'gripper clearance'
    else:
        fit['z_error_mm'] = 3.5
        match = 'release height'
    with pytest.raises(ValueError, match=match):
        review.validate_routes(survey, routes, axes)


@pytest.mark.parametrize('fault', ['missing', 'ng', 'partial_dummy', 'required_dummy', 'identity',
                                   'unknown', 'boolean_index', 'duplicate', 'no_routes'])
def test_exact_matrix(fault):
    survey, routes, axes = example(fault == 'partial_dummy')
    key = ('608ZZ', 'SLOT_A', 0)
    with pytest.raises(ValueError):
        if fault == 'missing':
            del routes[key]
        elif fault == 'ng':
            del routes['607ZZ', 'NG_ZONE', -1]
        elif fault == 'partial_dummy':
            del routes['DUMMY_608', 'SLOT_B', 5]
        elif fault == 'identity':
            routes[key] = routes['608ZZ', 'SLOT_B', 1]
        elif fault == 'unknown':
            routes['UNKNOWN', 'NG_ZONE', -1] = routes[key]
        elif fault == 'boolean_index':
            routes[key] = replace(routes[key], index=False)
        elif fault == 'duplicate':
            review.route_map([asdict(routes[key])]*2)
        elif fault == 'no_routes':
            review.route_map([])
        review.validate_routes(survey, routes, axes, require_dummy=fault == 'required_dummy')


@pytest.mark.parametrize('fault', ['step', 'duplicate_id', 'missing_axis', 'wrong_order', 'release_moves',
                                   'tilted_slot', 'bad_velocity', 'bad_acceleration', 'uncertainty',
                                   'reverse_open', 'outside_urdf', 'nan', 'other_clear', 'tilt',
                                   'lower_wrong_xy', 'wrong_slot', 'unclear', 'ng_to_tray',
                                   'pick_too_far', 'no_pick_margin', 'pick_top', 'height_stale',
                                   'moved_base', 'wrong_yaw', 'pocket_moved', 'tray_height',
                                   'xy_bound', 'z_budget', 'narrow', 'tolerance_margin'])
def test_bad_route_or_profile_rejected(monkeypatch, fault):
    monkeypatch.setenv('BEARING_SIM_RANDOM_ENTRY', '1')
    survey, routes, axes = example()
    key = ('606ZZ', 'SLOT_A', 0)
    route = routes[key]
    steps = dict(route.steps)

    def change(stage, axis, delta):
        q = list(steps[stage])
        q[axis] += delta
        steps[stage] = tuple(q)

    if fault == 'step':
        axes = (replace(axes[0], max_step_tick=2), *axes[1:])
    elif fault == 'tolerance_margin':
        # The current nominal displacement would fit exactly, but a settled
        # sample can differ by tolerance_tick in the opposite direction.
        axis = axes[0]
        first = abs(round(steps['ABOVE'][0]*4096/tau)-round(route.clear_rad[0]*4096/tau))
        axes = (replace(axis, max_step_tick=first), *axes[1:])
    elif fault == 'bad_velocity':
        axes = (replace(axes[0], velocity_limit=1), *axes[1:])
    elif fault == 'bad_acceleration':
        axes = (replace(axes[0], acceleration_limit=1), *axes[1:])
    elif fault == 'uncertainty':
        survey['measurement_uncertainty_m'] = .003
    elif fault == 'duplicate_id':
        axes = (axes[1], *axes[1:])
    elif fault == 'missing_axis':
        axes = axes[:-1]
    elif fault == 'wrong_order':
        del steps['TRANSFER']
    elif fault == 'release_moves':
        change('RELEASE', 1, tau/4096)
    elif fault == 'reverse_open':
        change('OPEN', 5, -.02)
        change('DESCEND', 5, -.02)
    elif fault == 'outside_urdf':
        change('ABOVE', 1, 10)
    elif fault == 'nan':
        change('TRANSFER', 2, float('nan'))
    elif fault == 'other_clear':
        change('RETRACT_CLEAR', 1, .05)
        route = replace(route, clear_rad=steps['RETRACT_CLEAR'])
    elif fault == 'tilt':
        change('LOWER', 3, .02)
        change('RELEASE', 3, .02)
    elif fault == 'tilted_slot':
        change('LOWER', 4, .015)
        change('RELEASE', 4, .015)
    elif fault == 'lower_wrong_xy':
        for name in ('LOWER', 'RELEASE'):
            change(name, 0, .005)
    elif fault == 'wrong_slot':
        steps = dict(routes['606ZZ', 'SLOT_B', 0].steps)
    elif fault == 'unclear':
        steps['TRANSFER'] = dict(routes['606ZZ', 'SLOT_B', 2].steps)['LOWER']
    elif fault == 'ng_to_tray':
        key = ('606ZZ', 'NG_ZONE', -1)
        route = routes[key]
    elif fault == 'pick_too_far':
        route = replace(route, pick_m=(route.pick_m[0]+.008, *route.pick_m[1:]))
    elif fault == 'no_pick_margin':
        route = replace(route, pick_radius_m=BENCH['pick_tolerance_m']*1.01)
    elif fault == 'pick_top':
        survey['pick_top_z_m'][route.part] = float('nan')
    elif fault == 'height_stale':
        survey['pick_top_z_m'][route.part] += .0018
    elif fault == 'moved_base':
        survey['workspace_offsets_m']['so101_base'][0] += .001
    elif fault == 'wrong_yaw':
        survey['base_yaw_rad'] += .1
    elif fault == 'pocket_moved':
        survey['pockets_m']['SLOT_A'][0][0] += .001
    elif fault == 'tray_height':
        survey['pockets_m']['SLOT_A'][0][2] += .001
    elif fault == 'xy_bound':
        survey['print_fit']['xy_error_mm'] = MAX_XY_ERROR_MM+.000001
    elif fault == 'z_budget':
        survey['print_fit']['z_error_mm'] = 4.
    elif fault == 'narrow':
        survey['print_fit']['bore_mm']['SLOT_A/0'] = 22.
    routes[key] = replace(route, steps=tuple(steps.items()))
    with pytest.raises(ValueError):
        review.validate_routes(survey, routes, axes)


def test_hil_replay_uses_physical_window_including_z(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv('BEARING_SIM_RANDOM_ENTRY', '1')
    x, y, z = OFFSETS['conveyor_pick_zone']
    z += BENCH['bearings']['608ZZ'][2]
    trial = tmp_path/'local.json'
    trial.write_text(json.dumps(dict(cycles=[
        dict(response=dict(part_type='608ZZ'), goal_xyz=[x+dx, y+dy, z+dz])
        for dx, dy, dz in ((.0029, 0., 0.), (.0031, 0., 0.), (0., 0., .004),
                           (.015, .008, 0.), (.002, .002, .002))])))
    assert review.main(['replay', str(trial)]) == 1
    report = json.loads(capsys.readouterr().out)
    assert report['motion_authorized'] is False and report['envelope_only'] is True
    assert report['total'] == 5 and report['outside'] == 4
    assert [r['outside'] for r in report['cases']] == [False, True, True, True, True]


def _snapshot(q, axes):
    snapshot = {}
    for name, axis, angle, bounds in zip(ARM, axes, q, field_arm._bounds()):
        tick = axis.encode(angle, bounds)
        state = field_arm.State(axis.motor_id, tick, tick, False, False, 0, 0, 0,
                               axis.homing_raw, axis.min_tick, axis.max_tick)
        snapshot[name] = dict(position_rad=axis.angle(tick), **asdict(state))
    return snapshot


@pytest.mark.parametrize('fault', ['motor_id', 'tick', 'moving', 'position_rad', 'homing_raw'])
def test_inconsistent_snapshot_blocked(fault):
    _, routes, axes = example()
    route = next(iter(routes.values()))
    snapshot = _snapshot(route.clear_rad, axes)
    snapshot[ARM[0]][fault] += 1
    with pytest.raises((field_arm.ArmFault, ValueError)):
        review._teaching([dict(asdict(route), clear_rad=snapshot)], axes)


def test_cli_prepares_once_then_detects_changes(tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setitem(CFG['system'], 'log_dir', 'logs/dev')
    monkeypatch.setitem(CFG['system'], 'exp_tag', 'dev_test')
    root = Path('logs/dev')
    root.mkdir(parents=True)
    template, candidate = root/'template.json', root/'routes.json'
    assert review.main(['template', '--out', str(template), '--require-dummy']) == 0
    blank = json.loads(template.read_text())
    assert len(blank) == 52 and all(v is None for v in blank[0]['clear_rad'])
    assert [k for k, q in blank[0]['steps']] == list(STAGES)
    survey, routes, axes = example()
    rows = [asdict(r) for r in routes.values()]
    rows[0]['clear_rad'] = _snapshot(rows[0]['clear_rad'], axes)
    # Re-read the actual quantized clearance for its matching final phase.
    rows[0]['steps'] = [*rows[0]['steps'][:-1], ('RETRACT_CLEAR', rows[0]['clear_rad'])]
    data = dict(axes={k: asdict(a) for k, a in zip(ARM, axes)}, tray=print_report(survey), survey=survey)
    taught = root/'taught.json'
    taught.write_text(json.dumps(rows))
    common = []
    for key, value in data.items():
        path = root/(key+'.json')
        path.write_text(json.dumps(value))
        common.extend(('--'+key, str(path)))
    prepare = ['prepare', *common, '--taught', str(taught), '--out', str(candidate)]
    check = ['check', *common, '--routes', str(candidate)]
    assert review.main(prepare) == 0
    before = candidate.read_bytes()
    with pytest.raises(SystemExit):
        review.main(prepare)
    assert candidate.read_bytes() == before
    capsys.readouterr()
    assert review.main(check) == 0
    assert json.loads(capsys.readouterr().out)['routes_checked'] == 39
    for key in data:
        path = root/(key+'.json')
        original = path.read_bytes()
        path.write_bytes(original+b' ')
        with pytest.raises(SystemExit):
            review.main(check)
        assert 'differ' in capsys.readouterr().err
        path.write_bytes(original)


@pytest.mark.parametrize('raw', ['{"cycles": [], "cycles": []}', '{"cycles":[]}', '[]', 'no json'])
def test_bad_replay_is_not_a_pass(tmp_path, raw):
    path = tmp_path/'test.json'
    path.write_text(raw)
    with pytest.raises(SystemExit) as err:
        review.main(['replay', str(path)])
    assert err.value.code == 2


def test_intermediate_drift_at_rim_blocks_direct_descent():
    survey, routes, axes = example()
    key = ('608ZZ', 'SLOT_A', 4)
    route = routes[key]
    rows = review.validate_routes(survey, routes, axes)['cases']
    assert all(r['descent']['samples'] > 2 and r['descent']['rim_margin_mm'] > 0
               for r in rows if r['slot'] != 'NG_ZONE')
    routes[key] = replace(route, steps=tuple((k, q) for k, q in route.steps if k in STAGES))
    with pytest.raises(ValueError, match='bore clearance during descent'):
        review.validate_routes(survey, routes, axes)


def test_insertion_must_remain_above_the_rim():
    survey, routes, axes = example()
    key = ('606ZZ', 'SLOT_A', 1)
    survey['print_fit']['rim_z_mm']['SLOT_A/1'] = 25.
    with pytest.raises(ValueError, match='waypoint above tray rim'):
        review.validate_routes(survey, routes, axes)
