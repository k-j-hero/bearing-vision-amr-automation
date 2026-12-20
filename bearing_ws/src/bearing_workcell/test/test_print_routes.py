"""Printed trajectory geometry only. Never connect to a controller."""
from copy import deepcopy
from itertools import product
from math import hypot
from pathlib import Path
import sys

import pytest

from bearing_workcell.field_runtime import check_print
from bearing_workcell.settings import BENCH


@pytest.fixture(scope='module')
def api():
    tools = str(Path(__file__).resolve().parents[1]/'tools')
    sys.path.insert(0, tools)
    try:
        import field_tray
        import print_routes
        yield print_routes, field_tray
    finally:
        sys.path.remove(tools)


@pytest.fixture(scope='module')
def inputs(api):
    return dict(pockets=api[1].reference(), xy_error_mm=.5, z_error_mm=.5, handle_error_mm=.5)


@pytest.fixture(scope='module')
def checked(inputs, api):
    return api[0].evaluate(inputs)


def test_all_targets_survive_combined_bounded_error(checked, inputs):
    assert checked['evaluated'] == 36 and checked['rejected'] == 0
    assert checked['motion_authorized'] is False
    assert set((r['pocket'], r['spec']) for r in checked['cases']) == set(product(inputs['pockets'], BENCH['bearings']))
    assert all(v > 0 for v in checked['minimum_mm'].values())
    assert .03 < checked['minimum_mm']['bore'] < .05
    assert checked['minimum_mm']['jaw_neighbour'] > .4
    assert checked['minimum_mm']['withdraw_opening'] > .1
    for row in checked['cases']:
        assert [s['phase'] for s in row['path']] == ['carry', 'approach', 'insert', 'open', 'withdraw', 'raise']
        assert row['samples'] >= 6*501
        for start, end in zip(row['path'], row['path'][1:]):
            assert start['knots'][-1]['q_rad'] == pytest.approx(end['knots'][0]['q_rad'])
        assert row['open_rad'] > row['hold_rad']
        assert row['bias_mm'] == pytest.approx({'606ZZ': 2.50, '607ZZ': 1.55, '608ZZ': .05}[row['spec']], abs=.001)


@pytest.mark.parametrize('fault', ['uncorrected_xy', 'narrow', 'wider_lot', 'handle', 'floor'])
def test_fail_closed(fault, inputs, api):
    profile = deepcopy(inputs)
    ods = api[0].NOMINAL.copy()
    if fault == 'uncorrected_xy':
        profile['xy_error_mm'] = hypot(.5, .5)
    elif fault == 'narrow':
        profile['pockets']['SLOT_B/5']['bore_mm'] = 22.9
    elif fault == 'wider_lot':
        ods['608ZZ'] = 22.
    elif fault == 'handle':
        profile['handle_error_mm'] = 9.
    else:
        profile['z_error_mm'] = 3.
    result = api[0].evaluate(profile, ods, include_paths=False)
    assert result['rejected'] > 0
    if fault in ('uncorrected_xy', 'wider_lot'):
        assert sum('bore' in r['risks'] for r in result['cases'] if r['spec'] == '608ZZ') == 12
    if fault == 'narrow':
        assert [(r['pocket'], r['spec']) for r in result['cases'] if r['risks']] == [('SLOT_B/5', '608ZZ')]


def test_calibrated_targets_and_ticks(inputs, api):
    survey = deepcopy(inputs)
    survey['xy_error_mm'] = .15
    for row in survey['pockets'].values():
        row['x_mm'] += .5
        row['y_mm'] -= .5
        row['seat_z_mm'] += .5
        row['rim_z_mm'] += .5
    case = api[0]._check('SLOT_A/0', '608ZZ', survey, api[0].NOMINAL, ticks=True)
    assert not case['risks']
    assert case['target_mm'] == pytest.approx([13.5, 78.5, 12.6])


def test_review_matches_measurements(checked, inputs):
    current = dict(hold_ms=50, max_xy_error_mm=.3, residual_accepted=True)
    report = dict(source='measured', od_source='lot_max', corrected=deepcopy(checked),
                  tray_control=current)
    pockets = {slot: [[inputs['pockets'][f'{slot}/{i}'][key]/1000 for key in ('x_mm', 'y_mm', 'seat_z_mm')]
                      for i in range(6)] for slot in ('SLOT_A', 'SLOT_B')}
    survey = dict(pockets_m=pockets)
    # The historical 0.5 mm geometry study is not a commissioning reference.
    for error in (.5, .300001, -.1, 0., float('nan'), float('inf'), True, None):
        report['corrected']['inputs']['xy_error_mm'] = error
        with pytest.raises(ValueError):
            check_print(report, survey)
    del report['corrected']['inputs']['xy_error_mm']
    with pytest.raises(ValueError):
        check_print(report, survey)
    report['corrected']['inputs']['xy_error_mm'] = .3
    fit = check_print(report, survey)
    assert len(fit['bore_mm']) == 12 and fit['xy_error_mm'] == .3
    for stale in (None, {}, dict(current, hold_ms=49), dict(current, hold_ms=50.),
                  dict(current, max_xy_error_mm=.5), dict(current, residual_accepted=False),
                  dict(current, residual_accepted=1), dict(current, override=True)):
        with pytest.raises(ValueError, match='active release policy'):
            check_print(dict(report, tray_control=stale), survey)
    with pytest.raises(ValueError, match='active release policy'):
        check_print({key: v for key, v in report.items() if key != 'tray_control'}, survey)
    with pytest.raises(ValueError):
        check_print(dict(report, source='assumptions'), survey)
    pockets['SLOT_B'][0][1] += .0005
    with pytest.raises(ValueError):
        check_print(report, survey)


@pytest.mark.parametrize('value', [None, True, float('nan'), 20., 219.])
def test_invalid_lot(api, inputs, value):
    with pytest.raises(ValueError):
        api[0].evaluate(inputs, dict(api[0].NOMINAL, **{'608ZZ': value}))
