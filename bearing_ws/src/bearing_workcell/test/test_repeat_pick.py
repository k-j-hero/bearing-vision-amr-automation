"""Offline F-A16 validation. No live executor, simulation or device access."""
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from uuid import uuid4

import pytest


@pytest.fixture
def probe(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import repeat_pick
    return repeat_pick


def observation(probe, serial, part):
    name = f'ut_{part}_{serial}'
    goal = probe.make_goal(part, 'SLOT_A', 0, 'OK')
    target = probe.destination(goal)
    after = (target+[0., 0., probe.TABLE]).tolist()
    ticket = uuid4().hex
    park = probe.BENCH['park_rad']
    row = dict(part=part, serial=serial, body=name, goal_uuid=ticket, complete=True,
               first_event=(serial-1)*15+1, before_world_m=[0., 0., .24], after_world_m=after)
    events = [
        dict(phase=f'before-{serial:02d}'),
        dict(phase='route', part=name, part_type=part, slot='SLOT_A', idx=0, verdict='OK'),
        dict(phase='APPROACH_PICK'),
        dict(phase='joint_request', service='Attach', joint='pick_joint'),
        dict(phase='joint_complete', joint='pick_joint'),
        dict(phase='GRASP', lifted_world_m=[0., 0., .25], joints_rad=[0.]*len(park)),
        dict(phase='MOVE_PLACE'),
        dict(phase='joint_request', service='Detach', joint='pick_joint'),
        dict(phase='joint_complete', joint='pick_joint'),
        dict(phase='RELEASE'),
        dict(phase='RETRACT_CLEAR', joints_rad=park),
        dict(phase='route_verified', part=name, source='gazebo_ground_truth', measured_m=target.tolist()),
        dict(phase='PickPlace', success=True, status=4, fail_code='NONE', idx=0, feedback=list(probe.PICK_PHASES),
             goal_uuid=ticket, step_ms=11000, place_err_mm=0.),
        dict(phase=f'after-{serial:02d}'),
        dict(phase='fixture_unload', removed=[name])]
    row.update(probe.check_motion(row, events[1:-2]))
    return row, events


def test_complete_order_and_no_mixed_restarts(probe, tmp_path, monkeypatch):
    assert probe.PLAN == tuple(part for part in ('606ZZ','607ZZ','608ZZ','DUMMY_608') for _ in range(10))
    rows, events = [], []
    for serial, part in enumerate(probe.PLAN, 1):
        row, block = observation(probe, serial, part)
        rows.append(row)
        events.extend(block)
        for key in ('before', 'after'):
            (tmp_path/f'{key}-{serial:02d}.png').write_bytes(b'fixture')
    monkeypatch.setattr(probe, 'read_records', lambda *_: events)
    summary = probe.audit(tmp_path, dict(attempts=rows))
    assert len(summary) == 4 and all(s['completed'] == 10 for s in summary.values())
    with pytest.raises(RuntimeError, match='Incomplete'):
        probe.audit(tmp_path, dict(attempts=rows[:-1]))
    rows[0]['goal_uuid'] = rows[-1]['goal_uuid']
    with pytest.raises(RuntimeError, match='Repeated'):
        probe.audit(tmp_path, dict(attempts=rows))


@pytest.mark.parametrize('event,change', [
    (5, dict(lifted_world_m=[0., 0., .24])),
    (7, dict(service='Attach')),
    (10, dict(joints_rad=[0.] * 6)),
    (11, dict(measured_m=[1., 2., 3.])),
    (12, dict(feedback=['GRASP'])),
    (12, dict(status=6)),
    (12, dict(step_ms=20000)),
])
def test_false_success_is_rejected(probe, event, change):
    row, events = observation(probe, 1, '606ZZ')
    events[event].update(change)
    with pytest.raises(RuntimeError):
        probe.check_motion(row, events[1:-2])


def test_refuse_occupied_world(probe):
    trial = Mock()
    trial.call.return_value = SimpleNamespace(model_names=['ut_607ZZ_2'])
    with pytest.raises(RuntimeError, match='fresh'):
        probe.empty_stop(trial)
    assert trial.call.call_count == 1 and trial.call.call_args.args[0] is probe.GetModelList


def test_first_failure_preserves_trace_and_stops(probe, monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    trace = tmp_path/'logs/dev/trial'
    trace.mkdir(parents=True)
    trial = Mock(trace=trace, stage='GRASP', guarded=True)
    trial.arm.position = probe.BENCH['park_rad']
    trial.node.get_service_names_and_types.return_value = []
    trial.call.return_value = SimpleNamespace(model_names=[])
    server = Mock()
    monkeypatch.setattr(probe, 'RouteServer', lambda _: server)
    launch = Mock(side_effect=RuntimeError('simulated timeout'))
    monkeypatch.setattr(probe, 'attempt', launch)
    with pytest.raises(RuntimeError, match='simulated timeout'):
        probe.run(trial, tmp_path)
    report = json.loads((trace/'repeat.json').read_text())
    assert not report['passed'] and len(report['attempts']) == 1 and not report['attempts'][0]['complete']
    assert 'timeout' in report['reason'] and report['stage'] == 'GRASP'
    launch.assert_called_once()
    trial.arm.interrupt.assert_called_once()
    trial.capture.assert_called_once_with('failed')
    server.server.destroy.assert_called_once()
    assert all(call.args[0] is not probe.DeleteEntity for call in trial.call.call_args_list)
