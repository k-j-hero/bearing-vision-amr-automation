"""The standalone master must never substitute ground truth for a measured pick."""
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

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


def test_old_fixture_missing_only_unused_handle_datum(master, tmp_path):
    from audit_jetson_trial import recorded_bench
    path = tmp_path/'bench.yaml'
    fixture = dict(master.BENCH, tray=master.BENCH['tray'].copy())
    height = fixture['tray'].pop('handle_contact_m')
    path.write_text(yaml.safe_dump(fixture))
    assert recorded_bench(path) == master.BENCH
    fixture['tray']['handle_contact_m'] = height + .001
    path.write_text(yaml.safe_dump(fixture))
    assert recorded_bench(path) != master.BENCH
    del fixture['tray']['handle_contact_m'], fixture['tray']['height_m']
    path.write_text(yaml.safe_dump(fixture))
    assert recorded_bench(path) != master.BENCH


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


@pytest.mark.parametrize('batch', range(4))
def test_consecutive_rejects_and_reject_between_good_parts(master, monkeypatch, tmp_path, batch):
    """Drive the real batch loop with a mock belt, measured responses and simulated poses."""
    from audit_mixed_hil import audit_unload
    target = master.ORDERS[batch]
    wrong = '607ZZ' if target == '608ZZ' else '608ZZ'
    monkeypatch.chdir(tmp_path)
    trace = tmp_path/'logs/dev/mixed'
    trace.mkdir(parents=True)
    trial = Mock(trace=trace)
    world = {}
    responses = [measured('608ZZ', 'NG'), measured('608ZZ', 'NG'), measured(target),
                 measured(wrong)] + [measured(target)]*5
    rejected = ['ut_608ZZ_0', 'ut_608ZZ_1', f'ut_{wrong}_3']
    accepted = [f'ut_{target}_{i}' for i in (2, 4, 5, 6, 7, 8)]

    def place(goal):
        serial = len(report['cycles'])
        body = f'ut_{goal.part_type}_{serial}'
        assert not set(world).intersection(rejected)
        world[body] = master.destination(goal) + [0., 0., master.TABLE]
        return dict(success=True, status=4, fail_code='NONE')

    def gazebocall(service, request):
        if service == master.DeleteEntity:
            assert request.name in rejected
            del world[request.name]
        else:
            assert service == master.GetModelList
            return SimpleNamespace(model_names=list(world))

    monkeypatch.setattr(master, 'spawn_part', lambda t, part, i, *args, **kwargs: f'ut_{part}_{i}')
    monkeypatch.setattr(master, 'inspect_stop', lambda t, i: responses[i])
    monkeypatch.setattr(master, 'feed', Mock(return_value=1.))
    trial.call.side_effect = gazebocall
    trial.pos.side_effect = world.__getitem__
    actions = Mock()
    actions.pick_goal.side_effect = place
    report = dict(cycles=[], interleaved_ng=True, batches=batch+1)
    master.batch_trial(trial, None, actions, None, report, batch)
    rows = report['cycles']
    assert [r['pocket'] for r in rows] == [-1, -1, 0, -1, 1, 2, 3, 4, 5]
    assert rows[3]['response']['verdict'] == 'OK' and rows[3]['slot'] == 'NG_ZONE'
    assert set(rows[3]['retention_mm']) == {accepted[0], rejected[2]}
    assert list(world) == accepted
    events = [c.kwargs for c in trial.record.call_args_list if c.args[0] == 'fixture_unload']
    assert [e['removed'] for e in events] == [[name] for name in rejected]
    assert events[-1]['retained_mm'] == {accepted[0]: 0.}
    assert audit_unload(Mock(return_value=events[-1]), [rejected[2]], [accepted[0]], 3) == 0.


@pytest.mark.parametrize('problem', ['arm', 'stop', 'overlap'])
def test_unload_stops_before_delete(master, problem):
    trial = Mock()
    if problem == 'arm':
        trial.require_retracted.side_effect = RuntimeError('Arm is not clear')
    if problem == 'stop':
        trial.check_joint_allowed.side_effect = RuntimeError('E-stop')
    name = 'ut_608ZZ_0'
    with pytest.raises((RuntimeError, ValueError)):
        master.clear_fixture(trial, [name], retain={name: None} if problem == 'overlap' else {})
    trial.call.assert_not_called()


@pytest.mark.parametrize('problem', ['stuck', 'missing', 'shifted'])
def test_unload_requires_confirmed_removal_and_seated_goods(master, problem):
    reject, accepted = 'ut_607ZZ_3', 'ut_608ZZ_2'
    names = {'stuck': [reject, accepted], 'missing': [], 'shifted': [accepted]}[problem]
    trial = Mock()
    trial.call.return_value = SimpleNamespace(model_names=names)
    trial.pos.return_value = 1.
    with pytest.raises(RuntimeError):
        master.clear_fixture(trial, [reject], retain={accepted: 0.})
    trial.record.assert_not_called()


@pytest.mark.parametrize('offsets', [{}, {'ut_607ZZ_3': 0.}, {'ut_608ZZ_2': 4.}])
def test_audit_requires_post_unload_retention(master, offsets):
    from audit_mixed_hil import audit_unload
    with pytest.raises(ValueError, match='Missing or displaced'):
        audit_unload(Mock(return_value=dict(retained_mm=offsets)), ['ut_607ZZ_3'], ['ut_608ZZ_2'], 3)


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
