"""Print transition screens are offline only. No ROS graph or actuator."""
from copy import deepcopy
import json
from pathlib import Path

import pytest


@pytest.fixture
def check(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    monkeypatch.chdir(tmp_path)
    import field_tray
    from bearing_workcell.settings import CFG
    monkeypatch.setitem(CFG['system'], 'exp_tag', 'dev_test')
    monkeypatch.setitem(CFG['system'], 'log_dir', 'logs/dev')
    return field_tray


@pytest.fixture
def nominal(check):
    return dict(pockets=check.reference(), **dict.fromkeys(check.BUDGETS, 0.))


@pytest.fixture
def folder(check):
    from bearing_workcell.team_tray import export
    location = Path('logs/dev/offline-tray')
    location.mkdir(parents=True)
    export(location)
    return location


def test_reference_and_hypothesis_stay_offline(check, folder):
    original = deepcopy(check.BENCH)
    result = check.review(folder)
    assert result['geometry_only'] and result['motion_authorized'] is False
    assert result['physical_grasp_validated'] is False
    assert result['delta_open_bench_z_mm'] == pytest.approx(9.7)
    assert result['old_command_bottom_vs_print_seat_mm'] == pytest.approx(-8.2)
    assert len(result['export_sha256']) == 3
    design = result['screens']['design']
    original_case = design['configured']
    candidate = design['hypothesis']
    assert original_case['rejected'] == 4 and original_case['jaw_neighbour_x_at_nominal_z_mm'] < 0
    assert candidate['evaluated'] == 36 and candidate['rejected'] == 0
    assert candidate['minimum_mm']['bore'] > 0
    assert all(r['samples'] >= 501 for r in candidate['cases'])
    assert len({r['pocket'] for r in candidate['cases']}) == 12
    perturbed = result['screens']['hypothetical_xy_0.5_mm']['hypothesis']
    assert perturbed['rejected'] == 8 and perturbed['jaw_recheck_required']
    assert perturbed['minimum_mm']['bore'] < 0
    assert check.BENCH == original
    assert json.loads((folder/'preflight.json').read_text()) == result
    with pytest.raises(ValueError):
        check.validate(json.loads((folder/'measurements-template.json').read_text()))


def test_changed_measurements_are_compared_to_unchanged_trajectory(check, folder, nominal):
    nominal['pockets']['SLOT_A/0']['x_mm'] += 1.
    nominal['pockets']['SLOT_B/5']['seat_z_mm'] += 2.
    nominal['pockets']['SLOT_A/3']['bore_mm'] = 21.5
    nominal['handle_error_mm'] = 3.
    profile = folder/'field.json'
    profile.write_text(json.dumps(nominal))
    data = check.review(folder, profile)
    assert not data['motion_authorized'] and list(data['screens']) == ['measured']
    state = data['screens']['measured']['hypothesis']
    assert state['jaw_recheck_required'] and state['jaw_neighbour_x_at_nominal_z_mm'] is None
    assert state['minimum_mm']['handle'] < 0
    risks = {r['pocket']: r['risks'] for r in state['cases'] if r['spec'] == '608ZZ'}
    assert 'bore' in risks['SLOT_A/0'] and 'bore' in risks['SLOT_A/3']
    assert 'seat' in risks['SLOT_B/5']
    assert (folder/'preflight-measured.json').exists()


@pytest.mark.parametrize('fault', ['nan', 'missing', 'negative', 'boolean', 'wrong_unit', 'flat'])
def test_incomplete_or_invalid_measurement_blocks_result(check, nominal, fault):
    row = nominal['pockets']['SLOT_A/1']
    if fault == 'nan':
        row['x_mm'] = float('nan')
    elif fault == 'missing':
        del nominal['pockets']['SLOT_B/0']
    elif fault == 'negative':
        nominal['z_error_mm'] = -1.
    elif fault == 'boolean':
        row['bore_mm'] = True
    elif fault == 'wrong_unit':
        row['bore_mm'] /= 1000
    elif fault == 'flat':
        row['rim_z_mm'] = row['seat_z_mm']
    with pytest.raises(ValueError):
        check.validate(nominal)


def test_mismatched_export_refused(check, folder):
    model = folder/'team-tray-m.stl'
    model.write_bytes((folder/'team-tray-mm.stl').read_bytes())
    with pytest.raises(ValueError, match='units'):
        check.verify_exports(folder)
    assert not (folder/'preflight.json').exists()


def test_wrong_log_folder_blocked(check):
    with pytest.raises(ValueError):
        check.review(Path('logs/exp/tray'))
