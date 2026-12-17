"""The standalone master must never substitute ground truth for a measured pick."""
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from bearing_workcell.conveyor import staged_part
from bearing_workcell.hil_action import part_height
from bearing_workcell.settings import OFFSETS
from bearing_workcell.trial import TABLE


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


@pytest.mark.parametrize('key', ['marker_focus', 'rim_focus', 'focus_reason', 'surface_rms'])
def test_recapture_audit_requires_each_replayed_metric(master, key):
    from audit_mixed_hil import audit_focus
    trace = dict(marker_focus=.7, rim_focus=.1, focus_reason='rim', surface_rms=2.)
    original = trace.copy()
    record = dict(marker_focus=.8, rim_focus=.9, alternate=original)
    audit_focus(record, original, trace, optical=True)
    del original[key]
    with pytest.raises(ValueError, match=key):
        audit_focus(record, original, trace, optical=True)
    original[key] = 'marker' if key == 'focus_reason' else .3
    with pytest.raises(ValueError, match=key):
        audit_focus(record, original, trace, optical=True)


@pytest.mark.parametrize('key', ['diameter_method', 'model_border_px', 'measured_od_mm',
                                 'cutoff_distance_mm', 'diameter_guard_mm'])
def test_replay_checks_detector_scale_and_od(master, key):
    from audit_mixed_hil import audit_focus
    source = dict(diameter_method='cylinder', model_border_px=10, measured_od_mm=17.02,
                  cutoff_distance_mm=.88, diameter_guard_mm=.1)
    saved = source.copy()
    audit_focus(saved, saved, source)
    del saved[key]
    with pytest.raises(ValueError, match=key):
        audit_focus(saved, saved, source)
    saved[key] = 0
    with pytest.raises(ValueError, match=key):
        audit_focus(saved, saved, source)


def test_single_frame_focus_audit_and_legacy_records(master):
    from audit_mixed_hil import audit_focus
    trace = dict(marker_focus=.7, rim_focus=.8)
    audit_focus({}, {}, trace)
    legacy = dict(marker_focus=.7)
    audit_focus(legacy, legacy, trace, optical=True)
    current = dict(legacy, focus_version=1)
    with pytest.raises(ValueError, match='rim_focus'):
        audit_focus(current, current, trace)
    current['rim_focus'] = .8
    audit_focus(current, current, trace)
    with pytest.raises(ValueError, match='marker_focus'):
        audit_focus(current, dict(current, marker_focus=True), trace)


def test_dummy_capture_has_no_pending_detector_call(master):
    from audit_mixed_hil import RecordedScores
    data = dict(geometry=dict(part_type='DUMMY_608'), surface_method='sim_dummy_contrast',
                candidates=[])
    assert not RecordedScores(data).calls
    assert RecordedScores(dict(geometry=dict(part_type='608ZZ'), candidates=[])).calls == [[]]
    with pytest.raises(ValueError, match='Unexpected detector evidence'):
        RecordedScores(dict(data, candidates=[[0, .8]]))


def test_only_archived_suction_fixture_can_omit_unused_handle(master, tmp_path):
    from audit_jetson_trial import recorded_bench
    path = tmp_path/'bench.yaml'
    fixture = dict(master.BENCH, tray=master.BENCH['tray'].copy())
    height = fixture['tray'].pop('handle_contact_m')
    path.write_text(yaml.safe_dump(fixture))
    with pytest.raises(ValueError, match='Missing team handle'):
        recorded_bench(path)
    fixture['tray'].update(suction_col_pitch_m=.036, suction_row_pitch_m=.058)
    path.write_text(yaml.safe_dump(fixture))
    assert recorded_bench(path)['tray']['handle_contact_m'] == height
    fixture['tray']['handle_contact_m'] = height + .001
    path.write_text(yaml.safe_dump(fixture))
    assert recorded_bench(path)['tray']['handle_contact_m'] == height + .001
    del fixture['tray']['suction_row_pitch_m']
    path.write_text(yaml.safe_dump(fixture))
    with pytest.raises(ValueError, match='Incomplete archived'):
        recorded_bench(path)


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


def fixed_grid(slot):
    return np.array(OFFSETS[slot.lower()+'_origin']) + [0., 0., TABLE], np.eye(3)


@pytest.mark.parametrize('slot,rotation', [('SLOT_A', False), ('SLOT_B', True)])
def test_retention_rejects_even_small_grid_motion_before_using_nominal_targets(master, slot, rotation):
    def moved_grid(name):
        origin, basis = fixed_grid(name)
        if name == slot:
            if rotation:
                c, s = np.cos(.001), np.sin(.001)
                basis[:2, :2] = [[c, -s], [s, c]]
            else:
                origin[0] += .0001
        return origin, basis
    trial = Mock()
    trial.verify_grid.side_effect = moved_grid
    with pytest.raises(RuntimeError, match='Shifted or rotated fixed tray: '+slot):
        master.retention_mm(trial, {'ut_608ZZ_2': np.zeros(3)})
    trial.pos.assert_not_called()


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
    trial.verify_grid.side_effect = fixed_grid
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
    assert rows[3]['seated_delta_mm'] == {accepted[0]: [0., 0., 0.]}
    assert list(world) == accepted
    events = [c.kwargs for c in trial.record.call_args_list if c.args[0] == 'fixture_unload']
    assert [e['removed'] for e in events] == [[name] for name in rejected]
    assert events[-1]['retained_mm'] == {accepted[0]: 0.}
    assert events[-1]['seated_delta_mm'] == rows[3]['seated_delta_mm']
    assert audit_unload(Mock(return_value=events[-1]), [rejected[2]], [accepted[0]], 3) == 0.


@pytest.mark.parametrize('spec, delta', [
    ('608ZZ', [.4, .4, 0.]), ('DUMMY_608', [.56, 0., 0.]),
    ('607ZZ', [0., 2.06, 0.]), ('606ZZ', [0., 0., 1.]), ('608ZZ', [0., 0., -.31])])
def test_sub_3mm_shift_can_unseat_an_earlier_part(master, spec, delta):
    from audit_mixed_hil import audit_unload, check_retention
    name = f'ut_{spec}_2'
    trial = Mock()
    trial.verify_grid.side_effect = fixed_grid
    trial.pos.return_value = np.array(delta)/1000
    with pytest.raises(RuntimeError, match='clearance'):
        master.retention_mm(trial, {name: np.zeros(3)})
    offsets = {name: float(np.linalg.norm(delta))}
    assert offsets[name] < 3.
    with pytest.raises(ValueError, match='Unseated'):
        check_retention(offsets, [name], 'final', seated={name: delta}, require_xyz=True)
    event = dict(retained_mm=offsets, seated_delta_mm={name: delta})
    with pytest.raises(ValueError, match='Unseated'):
        audit_unload(Mock(return_value=event), ['ut_607ZZ_3'], [name], 3, require_xyz=True)


def test_retention_separates_plate_from_pocket_and_reads_each_pose_once(master):
    from audit_mixed_hil import check_retention
    good, reject = 'ut_608ZZ_2', 'ut_608ZZ_3'
    trial = Mock()
    trial.verify_grid.side_effect = fixed_grid
    trial.pos.side_effect = [np.array([.00055, 0., -.0003]), np.array([.001, 0., 0.])]
    offsets, seated = master.retention_mm(trial, {good: np.zeros(3), reject: np.zeros(3)}, reject=reject)
    assert trial.pos.call_count == 2 and set(seated) == {good} and offsets[reject] == 1.
    check_retention(offsets, [good, reject], 3, seated=seated, reject=reject, require_xyz=True)
    with pytest.raises(ValueError, match='Missing or displaced'):
        check_retention(dict(offsets, **{reject: 3.1}), [good, reject], 3,
                        seated=seated, reject=reject, require_xyz=True)


@pytest.mark.parametrize('record', [None, {}, {'ut_608ZZ_2': [0., 0., .2]},
                                     {'ut_608ZZ_2': [0., 0.]}, {'ut_608ZZ_2': [0., 0., float('nan')]}])
def test_current_retention_requires_complete_consistent_vectors(master, record):
    from audit_mixed_hil import check_retention
    with pytest.raises(ValueError, match='seated'):
        check_retention({'ut_608ZZ_2': .1}, ['ut_608ZZ_2'], 'final', seated=record, require_xyz=True)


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
    trial.verify_grid.side_effect = fixed_grid
    trial.pos.return_value = np.ones(3)
    with pytest.raises(RuntimeError):
        master.clear_fixture(trial, [reject], retain={accepted: 0.})
    trial.record.assert_not_called()


@pytest.mark.parametrize('offsets', [{}, {'ut_607ZZ_3': 0.}, {'ut_608ZZ_2': 4.}])
def test_audit_requires_post_unload_retention(master, offsets):
    from audit_mixed_hil import audit_unload
    with pytest.raises(ValueError, match='Missing or displaced'):
        audit_unload(Mock(return_value=dict(retained_mm=offsets)), ['ut_607ZZ_3'], ['ut_608ZZ_2'], 3)


@pytest.mark.parametrize('team', [False, True])
def test_audit_distinguishes_quality_from_order_rejection(master, team):
    from audit_mixed_hil import verify_goal
    response = measured('607ZZ', 'OK')
    row = dict(response=response, target='608ZZ', slot='NG_ZONE', pocket=-1)
    goal = SimpleNamespace(**response, target_slot='NG_ZONE', pocket_idx=-1, pick_mode='DETERMINISTIC')
    goal.verdict = 'NG' if team else 'OK'
    verify_goal(goal, row, team_controller=team)
    assert response['verdict'] == 'OK'
    goal.verdict = 'OK' if team else 'NG'
    with pytest.raises(ValueError, match='Unexpected Jetson action goal'):
        verify_goal(goal, row, team_controller=team)


def test_team_audit_requires_both_slots_and_pre_feed_frame(master, tmp_path, monkeypatch):
    """Exercise the event sequence without a camera, GPU, manipulator or central logger."""
    import audit_mixed_hil as review
    trial, board = tmp_path/'trial', tmp_path/'board'
    for path in (trial, board):
        path.mkdir()
        (path/'config.yaml').write_text(yaml.safe_dump(review.CFG))
        (path/'bench.yaml').write_text(yaml.safe_dump(review.BENCH))
    weights = tmp_path/'sample'
    weights.write_bytes(b'test')
    (tmp_path/'SHA256SUMS').write_text(f'{sha256(weights.read_bytes()).hexdigest()} sample')
    width, height = review.resolution(False)
    image = SimpleNamespace(shape=(height, width, 3))
    monkeypatch.setattr(review.cv2, 'imread', lambda *args: image)
    monkeypatch.setattr(review, 'inspect_original', Mock())
    monkeypatch.setattr(review, 'verify_action', Mock(return_value=(0., 'test')))
    events, cycles, retained = [], [], {}
    monkeypatch.setattr(review, 'read_records', lambda *_: events)

    def record(phase, **data):
        events.append(dict(phase=phase, t_ms=len(events), **data))

    def frame(phase):
        record(phase, camera=dict(width=width, height=height, stamp_ns=len(events),
                                  frame_id='camera_d435i_optical_frame'))

    frame('empty')
    record('Jetson', idx=-1, response=dict(part_type='UNKNOWN', step_ms=100))
    for batch in range(2):
        parts = []
        for target, slot, idx, part, marked in master.order_inputs(batch, interleaved_ng=True):
            i = len(cycles)
            body = f'ut_{part}_{i}'
            obs = dict(part_type=part, verdict='NG' if marked else 'OK', step_ms=100)
            record('feed', idx=i, batch=batch, target=target, part=part, marked=marked)
            frame(f'inspect-{i}')
            record('DONE', idx=i, step_ms=500)
            record('Jetson', idx=i, response=obs)
            frame(f'seated-{i}')
            cycles.append(dict(serial=i, batch=batch, target=target, part=part, marked=marked,
                               slot='NG_ZONE' if idx == -1 else slot, pocket=idx, feed_ms=500,
                               response=obs, action=dict(step_ms=1000), retention_mm={**retained, body: .1}))
            if idx == -1:
                record('fixture_unload', removed=[body], retained_mm=retained.copy())
            else:
                retained[body] = .1
                parts.append(body)
        record('fixture_full', batch=batch, slot=slot, parts=parts)
    record('PASS')
    for i in range(len(cycles)+1):
        (board/str(i)).mkdir()
        (board/str(i)/'inspection.json').touch()

    def run(**overrides):
        report = dict(team_controller=True, ros_master=True, interleaved_ng=True, passed=True,
                      cycles=cycles, batches=2)
        (trial/'mixed.json').write_text(json.dumps(report | overrides))
        return review.audit(trial, board, weights)

    result = run()
    assert result['passed'] and result['loaded'] == 12 and result['rejects'] == 6
    assert result['retention_evidence'] == 'legacy_norm_only'
    assert review.inspect_original.call_count == 19
    assert all(call.kwargs['team_controller'] for call in review.verify_action.call_args_list)
    for invalid in (dict(team_controller='true'), dict(ros_master=False), dict(interleaved_ng=False),
                    dict(batches=1)):
        with pytest.raises(ValueError, match='Invalid team controller trial'):
            run(**invalid)
    with pytest.raises(ValueError, match='Expected DONE'):
        run(team_controller=False)
    with pytest.raises(ValueError, match='seated'):
        run(retention_version=1)
    for c in cycles:
        rejected = f"ut_{c['part']}_{c['serial']}" if c['pocket'] < 0 else None
        c['seated_delta_mm'] = {k: [v, 0., 0.] for k, v in c['retention_mm'].items() if k != rejected}
    for event in events:
        if event['phase'] == 'fixture_unload':
            event['seated_delta_mm'] = {k: [v, 0., 0.] for k, v in event['retained_mm'].items()}
    assert run(retention_version=1)['retention_evidence'] == 'fixed_pocket_xyz'
    with pytest.raises(ValueError, match='version'):
        run()
    del cycles[-1]['retention_mm']['ut_608ZZ_2']
    with pytest.raises(ValueError, match='Missing or displaced part at cycle 17'):
        run(retention_version=1)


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
