"""End-to-end fail codes at the HIL actuator boundary with a simulated board action handle."""
from io import BytesIO
import json
from threading import Lock
from time import monotonic
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from bearing_workcell.hil_action import BoardFixture
from bearing_workcell.hil_plan import SeatVerifier
from bearing_workcell.pick_action import PickFailure, PickServer, failure_code, test_goal as make_goal
from bearing_workcell.trial import Trial


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')])
def test_invalid_position_cannot_pass_a_distance_check(bad):
    trial = Mock()
    trial.call.return_value.state.pose.position = SimpleNamespace(x=.1, y=.2, z=bad)
    with pytest.raises(PickFailure, match='Invalid simulated position'):
        Trial.pos(trial, 'bearing')


@pytest.mark.parametrize('failure', [
    TimeoutError('Gazebo service timed out'),
    ConnectionError('worker terminated'),
    PickFailure('CAL_MARKER_MISS', 'reference absent'),
    PickFailure('VIS_GLARE_FAIL', 'glare'),
    RuntimeError('unseated'),
])
def test_actuator_failure_reaches_action_result(failure):
    fixture = BoardFixture(Mock(), Mock())
    goal = make_goal(0, [.195, 0., .08])
    fixture.goal = goal
    fixture.ticket = 'test'
    fixture.events.put(dict(event='abort', ticket='test', fail_code=failure_code(failure), reason=str(failure)))
    srv = PickServer.__new__(PickServer)
    srv.trial, srv.busy = fixture, Lock()
    srv.busy.acquire()
    handle = Mock(request=goal, is_cancel_requested=False)
    result = srv.execute(handle)
    assert not result.success
    assert result.fail_code == failure_code(failure)
    assert fixture.interrupted
    handle.abort.assert_called_once()
    handle.succeed.assert_not_called()


@pytest.mark.parametrize(('reply','expected'), [
    (dict(passed=False, frames=[], fail_code='COM_TIMEOUT', failures=['camera timeout']), 'COM_TIMEOUT'),
    (dict(passed=False, frames=[], fail_code='CAL_MARKER_MISS'), 'CAL_MARKER_MISS'),
])
def test_failed_seat_readout_prevents_success(reply, expected):
    stream = BytesIO(json.dumps(dict(saved='logs/dev/trial-x-seats/pocket-2', result=reply)).encode()+b'\n')
    worker = SeatVerifier(Mock(), stream, 'board')
    with pytest.raises(PickFailure) as error:
        worker.measure(2, 'trial-x', 50, monotonic()+15)
    assert failure_code(error.value) == expected
    assert worker.last_stamp == -1


def test_seating_uses_remaining_action_budget():
    link = Mock()
    verifier = SeatVerifier(link, BytesIO(), 'board')
    with pytest.raises(TimeoutError):
        verifier.measure(1, 'trial-x', 20, monotonic()-1)
    link.sendall.assert_not_called()
    with pytest.raises(ConnectionError):
        verifier.measure(1, 'trial-x', 20, monotonic()+.5)
    duration, = link.settimeout.call_args.args
    assert 0 < duration <= .5
    request = json.loads(link.sendall.call_args.args[0])
    assert request['after_stamp'] == 20 and request['budget_s'] == duration


def test_board_reply_outside_seat_contract_is_a_timeout(monkeypatch):
    from bearing_workcell import hil_plan
    reply = dict(saved='logs/dev/trial-x-seats/pocket-1', result=dict(passed=True))
    stream = BytesIO(json.dumps(reply).encode()+b'\n')
    worker = SeatVerifier(Mock(), stream, 'board')
    times = iter([1., 3.0001])
    monkeypatch.setattr(hil_plan, 'monotonic', lambda: next(times))
    with pytest.raises(TimeoutError):
        worker.measure(1, 'trial-x', 50, 16.)
    assert worker.last_stamp == -1


def test_remote_controller_sends_actuator_timeout_and_records_actual_terminal_result(monkeypatch):
    from bearing_workcell import hil_action
    from bearing_workcell.hil_action import JetsonActions, SERVER
    events = []
    recorded = []
    trial = SimpleNamespace(arm=Mock(), stage='GRASP',
                            record=lambda stage, **fields: recorded.append((stage, fields)),
                            place=Mock(side_effect=TimeoutError('controller timed out')))
    actions = JetsonActions(trial)
    actions.board = {'host': 'board'}
    actions.send = lambda event, **fields: events.append((event, fields))
    def board_event(expected, seconds, client=None):
        if expected == 'execute':
            return dict(goal=events[0][1]['goal'], remaining_s=14.8)
        return {}
    actions.wait_event = board_event
    def start_client(*args, **kwargs):
        result = dict(goal_uuid=actions.ticket, idx=0, status=6, success=False, fail_code='COM_TIMEOUT', feedback=[])
        return Mock(returncode=0, poll=lambda: 0, communicate=lambda timeout: (json.dumps(result), None))
    monkeypatch.setattr(hil_action.subprocess, 'Popen', start_client)
    with pytest.raises(PickFailure) as error:
        actions.pick(0, [.195, -.01, .067])
    assert error.value.code == 'COM_TIMEOUT'
    assert events[1] == ('abort', dict(fail_code='COM_TIMEOUT', reason='controller timed out'))
    terminal, = [row for kind, row in recorded if kind == 'PickPlace']
    assert terminal['server'] == SERVER and terminal['status'] == 6 and not terminal['success']


def test_no_ros_result_is_recorded_as_a_transport_failure(monkeypatch):
    from bearing_workcell import hil_action
    from bearing_workcell.hil_action import JetsonActions
    events, recorded = [], []
    trial = SimpleNamespace(arm=Mock(), stage='RELEASE',
                            record=lambda stage, **fields: recorded.append((stage, fields)),
                            place=lambda idx, xyz, feedback: .3)
    actions = JetsonActions(trial)
    actions.board = {'host': 'board'}
    actions.send = lambda event, **fields: events.append((event, fields))
    actions.wait_event = lambda expected, seconds, client=None: (
        dict(goal=events[0][1]['goal'], remaining_s=15.) if expected == 'execute' else {})
    def start_client(*args, **kwargs):
        reply = dict(goal_uuid=actions.ticket, transport_failure='COM_TIMEOUT', reason='result deadline expired')
        return Mock(returncode=0, poll=lambda: 0, communicate=lambda timeout: (json.dumps(reply), None))
    monkeypatch.setattr(hil_action.subprocess, 'Popen', start_client)
    with pytest.raises(TimeoutError):
        actions.pick(0, [.195, -.01, .067])
    phases = [phase for phase, row in recorded]
    assert phases == ['JetsonActionGoal', 'PickTransportFailure']
    assert recorded[-1][1]['fail_code'] == 'COM_TIMEOUT'
