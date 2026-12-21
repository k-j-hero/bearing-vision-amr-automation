"""End-to-end fail codes at the HIL actuator boundary with a simulated board action handle."""
from concurrent.futures import Future
from io import BytesIO
import json
from threading import Lock
from time import monotonic
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from gazebo_model_attachment_plugin_msgs.srv import Attach, Detach
from std_msgs.msg import Bool

from bearing_workcell import dobot_hil
from bearing_workcell.arm import SO101
from bearing_workcell.hil_action import BoardFixture
from bearing_workcell.hil_plan import SeatVerifier
from bearing_workcell.pick_action import PickFailure, PickServer, failure_code, test_goal as make_goal
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.trial import Trial


def _pick_top():
    x, y, z = OFFSETS['conveyor_pick_zone']
    return [x, y, z+BENCH['bearings']['608ZZ'][2]]


@pytest.fixture
def joint_trial():
    trial = Trial.__new__(Trial)
    trial.arm = SO101(Mock())
    trial.record = Mock()
    trial.calls = {key: Mock() for key in ('pause_physics', Attach, Detach, 'unpause_physics')}
    for client in trial.calls.values():
        client.wait_for_service.return_value = True
        reply = Future()
        reply.set_result(SimpleNamespace(success=True))
        client.call_async.return_value = reply
    return trial


def request_joint(trial, service):
    if service is Attach:
        trial.join('so101', 'trial_tcp', 'bearing', 'body', 'pick_joint')
    else:
        trial.release('so101', 'bearing', 'pick_joint')


@pytest.mark.parametrize('service', [Attach, Detach])
@pytest.mark.parametrize('phase', ['before', 'pausing', 'discovery'])
@pytest.mark.parametrize('signal', ['cancel', 'estop', 'estop_pulse', 'timeout'])
def test_no_joint_sent_after_interruption(joint_trial, service, phase, signal):
    arm, calls = joint_trial.arm, joint_trial.calls

    def interrupt():
        if signal == 'timeout':
            arm.deadline = monotonic()-1
        elif signal == 'cancel':
            arm.interrupt()
        else:
            arm.emergency(Bool(data=True))
            if signal == 'estop_pulse':
                arm.emergency(Bool(data=False))

    if phase == 'before':
        interrupt()
    elif phase == 'pausing':
        def pause(_request):
            interrupt()
            return calls['pause_physics'].call_async.return_value
        calls['pause_physics'].call_async.side_effect = pause
    else:
        def discover(timeout_sec):
            interrupt()
            return True
        calls[service].wait_for_service.side_effect = discover

    error = TimeoutError if signal == 'timeout' else RuntimeError
    with pytest.raises(error, match='COM_TIMEOUT' if signal == 'timeout' else 'E-stop'):
        request_joint(joint_trial, service)
    calls[service].call_async.assert_not_called()
    assert calls['pause_physics'].call_async.call_count == int(phase != 'before')
    assert calls['unpause_physics'].call_async.call_count == int(phase != 'before')
    assert all(c.args[0] != 'joint_complete' for c in joint_trial.record.call_args_list)


def test_lost_pause_response_still_resumes_physics(joint_trial):
    calls = joint_trial.calls
    calls['pause_physics'].call_async.return_value = Future()
    calls['pause_physics'].call_async.return_value.set_exception(TimeoutError('COM_TIMEOUT'))
    with pytest.raises(TimeoutError, match='COM_TIMEOUT'):
        request_joint(joint_trial, Attach)
    calls[Attach].call_async.assert_not_called()
    calls['unpause_physics'].call_async.assert_called_once()


@pytest.mark.parametrize('service', [Attach, Detach])
def test_live_joint_request_sent_once_and_completed(joint_trial, service):
    request_joint(joint_trial, service)
    for key in ('pause_physics', service, 'unpause_physics'):
        joint_trial.calls[key].call_async.assert_called_once()
    assert [c.args[0] for c in joint_trial.record.call_args_list] == ['joint_request', 'joint_complete']


def test_handover_deadline_blocks_attachment_and_restores_arm_budget(joint_trial, monkeypatch):
    handover = dobot_hil.DobotHIL.__new__(dobot_hil.DobotHIL)
    handover.trial = joint_trial
    handover.before = dobot_hil.SLOT.copy()
    handover.node, handover.segment = Mock(), Mock()
    handover.park = dobot_hil.MOUNT.copy()
    goal = Mock()
    clock = SimpleNamespace(now=monotonic())
    monkeypatch.setattr(dobot_hil, 'monotonic', lambda: clock.now)
    monkeypatch.setattr('bearing_workcell.trial.monotonic', lambda: clock.now)

    def pause(_request):
        clock.now = handover.deadline
        return joint_trial.calls['pause_physics'].call_async.return_value

    joint_trial.calls['pause_physics'].call_async.side_effect = pause
    result = handover.execute(goal)
    assert not result.success and result.fail_code == 'COM_TIMEOUT'
    goal.abort.assert_called_once()
    joint_trial.calls[Attach].call_async.assert_not_called()
    joint_trial.calls['unpause_physics'].call_async.assert_called_once()
    assert joint_trial.arm.deadline == float('inf')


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
        actions.pick(0, _pick_top())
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
        actions.pick(0, _pick_top())
    phases = [phase for phase, row in recorded]
    assert phases == ['JetsonActionGoal', 'PickTransportFailure']
    assert recorded[-1][1]['fail_code'] == 'COM_TIMEOUT'
