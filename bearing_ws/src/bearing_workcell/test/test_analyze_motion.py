"""Offline motion reports from synthetic trials, without Gazebo or ROS."""
import json
from pathlib import Path

import pytest


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import analyze_motion
    return analyze_motion


def write_trial(folder, *, hil=False, legacy=False, extra=0, reverse=False):
    folder.mkdir()
    slots = [(s, i) for i in range(6) for s in ('SLOT_A', 'SLOT_B')]
    slots += [('NG_ZONE', -1)] * (6 if hil else 1)
    if reverse:
        slots.reverse()
    rows, records = [], []
    for i, (slot, idx) in enumerate(slots):
        action = dict(idx=idx, step_ms=170+extra, success=True, status=4, fail_code='NONE',
                      goal_uuid=f'{i+1:032x}', feedback=['APPROACH_PICK', 'GRASP', 'MOVE_PLACE', 'RELEASE'])
        row = dict(slot=slot, pocket=idx, part='608ZZ')
        if hil:
            row.update(action=action, serial=i, batch=i//9, target='608ZZ',
                       marked=idx == -1, response=dict(fail_code='NONE'))
        else:
            row.update(result=action, trial=i+1)
        rows.append(row)
        body = f'ut_608ZZ_{i}'
        release = dict(step_ms=140)
        if not legacy:
            release['motion_marks_ms'] = dict(approach=10, above_pick=20, close=30, closed=40, grasp=50,
                                              lift=60, transfer=70, above_place=80, release=90, open=100,
                                              withdraw=110, **{'return': 120}, parked=130, settled=140)
        for phase, stamp, data in [
                ('route', 0, dict(part=body, slot=slot, idx=idx, part_type='608ZZ',
                                  verdict='NG' if idx == -1 else 'OK')),
                ('APPROACH_PICK', 10, {}), ('joint_request', 51, dict(service='Attach')),
                ('joint_complete', 59, {}), ('GRASP', 69, {}), ('MOVE_PLACE', 89, {}),
                ('joint_request', 91, dict(service='Detach')), ('joint_complete', 99, {}),
                ('RELEASE', 140, release), ('RETRACT_CLEAR', 145, {}),
                ('route_verified', 150, dict(part=body)), ('PickPlace', 170+extra, action)]:
            records.append(dict(phase=phase, t_ms=i*200+stamp, **data))
    if hil:
        records.append(dict(phase='PASS', t_ms=3600))
        (folder/'mixed.json').write_text(json.dumps(dict(passed=True, team_controller=True, cycles=rows)))
    else:
        (folder/'routes.json').write_text(json.dumps(rows))
    (folder/'telemetry.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in records))
    return folder


def test_feedback_and_physical_do_not_double_count_close(tool, tmp_path):
    report = tool.compare(write_trial(tmp_path/'now'), write_trial(tmp_path/'old', extra=8))
    ms = report['current']['mean_ms']
    assert [ms['feedback_'+k] for k in ('approach', 'grasp', 'transfer', 'release')] == [40, 20, 20, 50]
    assert [ms['physical_'+k] for k in ('approach', 'grasp', 'transfer', 'release')] == [20, 40, 20, 50]
    assert ms['close'] == ms['open'] == ms['return'] == ms['above_pick'] == 10
    assert sum(ms[k] for k in tool.SEGMENTS) == ms['motion'] == 130
    assert ms['non_motion'] == 40 and report['delta_ms']['action'] == -8
    assert report['current']['by_slot']['SLOT_B']['count'] == 6


def test_legacy_boundaries_are_estimates(tool, tmp_path):
    old = write_trial(tmp_path/'legacy', hil=True, legacy=True)
    report = tool.compare(write_trial(tmp_path/'new', hil=True), old)
    baseline = report['baseline']
    assert baseline['method'] == 'legacy_feedback_estimate' and baseline['count'] == 18
    ms = baseline['mean_ms']
    assert [ms['feedback_'+k] for k in ('approach', 'grasp', 'transfer', 'release')] == [41, 18, 22, 49]
    assert 'close' not in ms and 'physical_grasp' not in ms
    assert report['delta_ms'] == {'action': 0}


@pytest.mark.parametrize('defect', ['failed', 'partial', 'joint', 'result', 'mixed', 'mark', 'nan', 'order'])
def test_invalid_evidence_rejected(tool, tmp_path, defect):
    folder = write_trial(tmp_path/'trial')
    path = folder/'telemetry.jsonl'
    events = [json.loads(line) for line in path.read_text().splitlines()]
    marks = events[8]['motion_marks_ms']
    if defect == 'failed':
        events.append(dict(phase='failed', t_ms=3000))
    elif defect == 'partial':
        del events[3]
    elif defect == 'joint':
        events[6]['service'] = 'Attach'
    elif defect == 'result':
        events[11]['success'] = False
    elif defect == 'mixed':
        del events[8]['motion_marks_ms']
    elif defect == 'mark':
        del marks['close']
    elif defect == 'nan':
        marks['return'] = float('nan')
    elif defect == 'order':
        marks['open'] = 50
    path.write_text(''.join(json.dumps(e)+'\n' for e in events))
    with pytest.raises(ValueError):
        tool.analyze(folder)


def test_reordered_inputs_cannot_be_compared(tool, tmp_path):
    with pytest.raises(ValueError, match='ordered cycle inputs'):
        tool.compare(write_trial(tmp_path/'new'), write_trial(tmp_path/'old', reverse=True))
