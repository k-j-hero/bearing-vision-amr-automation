"""Exercise standard ROS admission without bypassing the HIL actuator interlocks."""
from queue import Empty
from unittest.mock import Mock
from uuid import uuid4

from rclpy.action import GoalResponse
from std_msgs.msg import Bool
from unique_identifier_msgs.msg import UUID
import pytest

from bearing_interfaces.action import PickPlace
from bearing_workcell import pick_action
from bearing_workcell.hil_action import (ArmedServer, BoardFixture, JetsonActions, MasterServer,
                                         PARTS, part_height, wire_goal)
from bearing_workcell.settings import CFG, OFFSETS, timeout


def goal(part='608ZZ', slot='SLOT_A', idx=0, verdict='OK'):
    x, y, z = OFFSETS['conveyor_pick_zone']
    return PickPlace.Goal(part_type=part, verdict=verdict, target_slot=slot, pocket_idx=idx,
                          pick_mode='DETERMINISTIC', pick_x_m=x, pick_y_m=y, pick_z_m=z+part_height(part))


@pytest.fixture
def board(monkeypatch):
    monkeypatch.setattr(pick_action, 'ActionServer', Mock())
    node = Mock()
    node.count_publishers.return_value = 1
    return MasterServer(BoardFixture(node, Mock(), routes=True))


@pytest.mark.parametrize('part', PARTS)
def test_valid_ros_goals_do_not_need_ssh_preregistration(board, part):
    guarded = ArmedServer(BoardFixture(Mock(), Mock(), routes=True))
    for where, idx, verdict in ([(slot, i, 'OK') for slot in ('SLOT_A', 'SLOT_B') for i in range(6)]
                                + [('NG_ZONE', -1, 'NG'), ('NG_ZONE', -1, 'OK')]):
        request = goal(part, where, idx, verdict)
        assert guarded.accept(request) == GoalResponse.REJECT
        assert board.accept(request) == GoalResponse.ACCEPT
        assert board.accept(request) == GoalResponse.REJECT
        board.busy.release()


def test_exclusive_endpoint_and_guarded_fixed_fixture_only(board, monkeypatch):
    for count in (0, 2):
        board.trial.node.count_publishers.return_value = count
        assert board.accept(goal()) == GoalResponse.REJECT
    with pytest.raises(ValueError):
        MasterServer(BoardFixture(Mock(), Mock()))
    with pytest.raises(ValueError):
        JetsonActions(Mock(), ros_master=True)
    monkeypatch.setitem(CFG['system'], 'mode', 'real')
    with pytest.raises(ValueError):
        MasterServer(BoardFixture(Mock(), Mock(), routes=True))


@pytest.mark.parametrize('failure', ['timeout', 'stale', 'missing_confirm', 'success', 'canceled'])
def test_ros_uuid_confirmation_and_terminal_stop(board, failure):
    token = uuid4()
    handle = Mock(request=goal(), goal_id=UUID(uuid=list(token.bytes)), is_cancel_requested=False)
    assert board.accept(handle.request) == GoalResponse.ACCEPT
    fixture = board.trial
    if failure == 'timeout':
        fixture.events.get = Mock(side_effect=Empty)
    elif failure == 'canceled':
        handle.is_cancel_requested = True
        board.cancel(handle)
    else:
        if failure != 'missing_confirm':
            ticket = token.hex if failure != 'stale' else uuid4().hex
            fixture.events.put(dict(event='confirm', ticket=ticket))
        for phase in pick_action.PICK_PHASES:
            fixture.events.put(dict(event='feedback', ticket=token.hex, phase=phase, progress=.5))
        fixture.events.put(dict(event='result', ticket=token.hex, place_err_mm=.12))
    result = board.execute(handle)
    assert fixture.goal is None and not board.busy.locked()
    if failure == 'success':
        assert result.success and result.fail_code == 'NONE'
        assert handle.publish_feedback.call_count == 4
        handle.succeed.assert_called_once()
        assert fixture.send.call_args.args[0]['event'] == 'confirmed'
    else:
        assert not result.success and fixture.interrupted
        if failure == 'canceled':
            handle.canceled.assert_called_once()
        else:
            fixture.send.assert_called_with(dict(event='interrupt', ticket=token.hex))
            handle.abort.assert_called_once()
        if failure == 'timeout':
            assert result.fail_code == 'COM_TIMEOUT'
        assert board.accept(goal()) == GoalResponse.REJECT


def test_stop_between_goals_notifies_laptop(board):
    board.trial.emergency(Bool(data=True))
    board.trial.emergency(Bool(data=False))
    board.trial.send.assert_called_once_with(dict(event='interrupt', ticket=None))
    assert board.accept(goal()) == GoalResponse.REJECT


@pytest.mark.parametrize('bad', ['expired', 'stale', 'late', 'unreachable', 'duplicate'])
def test_delayed_or_mismatched_execution_does_not_move(bad):
    trial = Mock()
    actions = JetsonActions(trial, routes=True, ros_master=True)
    actions.ticket = uuid4().hex
    actions.board = {'host': 'board'}
    actions.send = Mock()
    request = goal()
    if bad == 'unreachable':
        request.pick_y_m += 1.
    actions.events.put(dict(event='execute', ticket=actions.ticket, goal=wire_goal(request)))
    actions.events.put(dict(event='execute' if bad == 'duplicate' else 'confirmed',
                            ticket=uuid4().hex if bad == 'stale' else actions.ticket,
                            remaining_s=0. if bad == 'expired' else timeout('pick_place_action')))
    actions.events.put(dict(event='disconnect'))
    if bad == 'late':
        trial.check_joint_allowed.side_effect = TimeoutError('COM_TIMEOUT')
    with pytest.raises((ValueError, ConnectionError)):
        actions.serve()
    trial.place_goal.assert_not_called()


def test_ros_master_dispatch_retains_full_request():
    trial = Mock()
    trial.place_goal.return_value = .25
    actions = JetsonActions(trial, routes=True, ros_master=True)
    actions.board = {'host': 'board'}
    actions.send = Mock()
    ticket = uuid4().hex
    request = goal('607ZZ', 'SLOT_B', 3)
    actions.events.put(dict(event='execute', ticket=ticket, goal=wire_goal(request)))
    actions.events.put(dict(event='confirmed', ticket=ticket, remaining_s=timeout('pick_place_action')))
    actions.events.put(dict(event='disconnect'))
    with pytest.raises(ConnectionError):
        actions.serve()
    assert trial.place_goal.call_args.args[0] == request
    assert [c.args[0] for c in actions.send.call_args_list] == ['confirm', 'result']
    assert actions.ticket == ticket


def test_late_abort_after_stop_keeps_result_available_and_rejects_unknown_ticket(board):
    fixture = board.trial
    fixture.ticket = uuid4().hex
    fixture.interrupt()
    fixture.events.get_nowait()
    fixture.receive(dict(event='abort', ticket=fixture.ticket))
    assert fixture.events.empty()
    with pytest.raises(ValueError):
        fixture.receive(dict(event='abort', ticket=uuid4().hex))
    with pytest.raises(ValueError):
        fixture.receive(dict(event='arm', ticket=uuid4().hex, goal=wire_goal(goal())))


@pytest.mark.parametrize('same_goal', [True, False])
def test_late_confirmation_after_timeout_cannot_restart_actuator(same_goal):
    trial = Mock()
    actions = JetsonActions(trial, routes=True, ros_master=True)
    actions.send = Mock()
    actions.wait_event = Mock(side_effect=TimeoutError('COM_TIMEOUT'))
    ticket = uuid4().hex
    actions.events.put(dict(event='execute', ticket=ticket, goal=wire_goal(goal())))
    actions.events.put(dict(event='confirmed', ticket=ticket if same_goal else uuid4().hex,
                            remaining_s=timeout('pick_place_action')))
    actions.events.put(dict(event='interrupt', ticket=ticket))
    actions.events.put(dict(event='disconnect'))
    # Keep the ROS server alive to answer get_result, but still reject other tickets.
    with pytest.raises(ConnectionError, match='disconnect' if same_goal else 'confirmed'):
        actions.serve()
    trial.arm.interrupt.assert_called_once()
    trial.place_goal.assert_not_called()
    assert [c.args[0] for c in actions.send.call_args_list] == ['confirm', 'abort']
    assert actions.send.call_args.kwargs['fail_code'] == 'COM_TIMEOUT'
