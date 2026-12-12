"""The standalone master must never substitute ground truth for a measured pick."""
from hashlib import sha256
import json
from pathlib import Path
from unittest.mock import Mock

import pytest

from bearing_workcell.conveyor import staged_part
from bearing_workcell.hil_action import part_height
from bearing_workcell.settings import OFFSETS


@pytest.fixture(scope='module')
def master():
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
        import verify_mixed_hil
        yield verify_mixed_hil


def measured(part='607ZZ', verdict='OK', error='NONE'):
    x, y, z = OFFSETS['conveyor_pick_zone']
    return dict(part_type=part, verdict=verdict, fail_code=error,
                pick_x_m=x+.0005, pick_y_m=y-.0004, pick_z_m=z+part_height(part))


@pytest.mark.parametrize('empty,part,over', [(499, 499, 0), (500, 200, 1), (80, 500, 1), (700, 501, 2)])
def test_inspection_audit_includes_empty_and_exact_limit(master, empty, part, over):
    from audit_mixed_hil import inspection_times
    result = inspection_times(dict(step_ms=empty), [dict(response=dict(step_ms=part))])
    assert result['max_inspect_ms'] == max(empty, part)
    assert result['inspections_ge_500_ms'] == over
    assert result['passed'] is (over == 0)


def test_feed_rejects_missing_stale_and_ambiguous_models():
    names = ['belt', 'ut_607ZZ_1', 'ut_606ZZ_0', 'ut_UNKNOWN_2']
    assert staged_part(names, 1) == ('ut_607ZZ_1', '607ZZ')
    for index in (2, 10):
        with pytest.raises(RuntimeError):
            staged_part(names, index)
    with pytest.raises(RuntimeError):
        staged_part(names + ['ut_DUMMY_608_1'], 1)


def test_mixed_batch_sequence(master):
    for batch, order in enumerate(('608ZZ', '606ZZ', '607ZZ', 'DUMMY_608', '608ZZ')):
        reject, *parts = master.order_inputs(batch)
        slot = 'SLOT_A' if batch % 2 == 0 else 'SLOT_B'
        assert reject[:3] == (order, slot, -1)
        assert reject[4] or reject[3] != order
        assert parts == [(order, slot, i, order, False) for i in range(6)]


@pytest.mark.parametrize('target,quality,slot,idx', [
    ('607ZZ', 'OK', 'SLOT_B', 3), ('607ZZ', 'NG', 'NG_ZONE', -1),
    ('608ZZ', 'OK', 'NG_ZONE', -1), ('608ZZ', 'NG', 'NG_ZONE', -1)])
def test_master_preserves_observed_part_quality_and_pose(master, target, quality, slot, idx):
    response = measured(verdict=quality)
    goal = master.goal_for(response, target, 'SLOT_B', 3)
    assert (goal.target_slot, goal.pocket_idx) == (slot, idx)
    assert (goal.part_type, goal.verdict) == ('607ZZ', quality)
    for key in ('pick_x_m', 'pick_y_m', 'pick_z_m'):
        assert getattr(goal, key) == pytest.approx(response[key])


@pytest.mark.parametrize('change', [
    dict(fail_code='CAL_MARKER_MISS'), dict(fail_code='COM_TIMEOUT'),
    dict(fail_code='VIS_GLARE_FAIL'), dict(part_type='UNKNOWN'), dict(verdict='NONE')])
def test_hold_before_creating_action(master, change):
    with pytest.raises(RuntimeError, match='held before motion'):
        master.goal_for(measured() | change, '607ZZ', 'SLOT_A', 0)


def test_never_use_nominal_pick_for_invalid_pose(master):
    with pytest.raises(ValueError, match='outside'):
        master.goal_for(measured() | {'pick_z_m': 0.0}, '607ZZ', 'SLOT_A', 0)


@pytest.mark.parametrize('order', [('UNKNOWN', 'SLOT_A', 1), ('608ZZ', 'NG_ZONE', 1),
                                   ('607ZZ', 'SLOT_A', 6)])
def test_invalid_order_never_sends_a_bearing_to_reject(master, order):
    with pytest.raises(ValueError, match='Invalid simulated order'):
        master.goal_for(measured(), *order)


def test_unload_only_test_bodies_after_retraction(master):
    trial = Mock()
    with pytest.raises(ValueError):
        master.clear_fixture(trial, ['ut_607ZZ_0', 'so101'])
    trial.require_retracted.assert_called_once()
    trial.call.assert_not_called()


def test_replay_export_uses_only_first_three_good_feeds_per_part(master, tmp_path, monkeypatch):
    from audit_mixed_hil import export_stops
    monkeypatch.chdir(tmp_path)
    records, cycles = [], []
    for part in master.ORDERS:
        for pocket in range(-1, 5):
            directory = tmp_path / f'frame-{len(records)}'
            directory.mkdir()
            payload = f'{part}-{pocket}'.encode()
            (directory/'source.png').write_bytes(payload)
            path = directory/'inspection.json'
            path.write_text(json.dumps(dict(camera={}, received_ns=len(records),
                                            sha256=sha256(payload).hexdigest())))
            records.append(path)
            cycles.append(dict(part=part, pocket=pocket))
    dest = Path('logs/dev/replay')
    export_stops(dest, records, cycles)
    assert len(list(dest.glob('*.png'))) == 12
    for i, part in enumerate(master.ORDERS):
        for j in range(3):
            prefix = dest / f'stop-{i*3+j}'
            assert prefix.with_suffix('.png').read_bytes() == f'{part}-{j}'.encode()
            assert json.loads(prefix.with_suffix('.json').read_text())['spec'] == part
    with pytest.raises(FileExistsError):
        export_stops(dest, records, cycles)
