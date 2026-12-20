"""HIL admission and dispatch checks, with no remote host, actuator or ROS graph."""
from concurrent.futures import Future
import json
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock
from uuid import uuid4

import pytest
from bearing_interfaces.action import PickPlace
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import Bool
from unique_identifier_msgs.msg import UUID as RosUUID

from bearing_workcell import hil_action, pick_action
from bearing_workcell.hil_action import BoardFixture, JetsonActions, PARTS, part_height, wire_goal
from bearing_workcell.pick_action import PickFailure
from bearing_workcell.settings import BENCH, OFFSETS


def make_goal(part='607ZZ', slot='SLOT_B', idx=2, verdict='OK'):
    x, y, z = OFFSETS['conveyor_pick_zone']
    return PickPlace.Goal(part_type=part, verdict=verdict, target_slot=slot, pocket_idx=idx,
                          pick_mode='DETERMINISTIC', pick_x_m=x, pick_y_m=y, pick_z_m=z+part_height(part))


@pytest.mark.parametrize('part', PARTS)
@pytest.mark.parametrize('slot,idx,verdict', [
    ('SLOT_A', 3, 'OK'), ('SLOT_B', 3, 'OK'), ('NG_ZONE', -1, 'NG'), ('NG_ZONE', -1, 'OK')])
def test_route_dispatch_preserves_confirmed_ros_goal(monkeypatch, part, slot, idx, verdict):
    request = make_goal(part, slot, idx, verdict)
    expected = deserialize_message(serialize_message(request), PickPlace.Goal)
    trial = Mock()
    trial.place_goal.return_value = .1
    actions = JetsonActions(trial, routes=True)
    actions.board = {'host': 'mock-host'}
    actions.send = Mock()
    actions.wait_event = Mock(side_effect=[{}, dict(goal=wire_goal(expected), remaining_s=14.)])

    def client(command, **kwargs):
        assert json.loads(command[-1]) == wire_goal(expected)
        assert command[-2] == actions.ticket
        result = dict(idx=idx, status=4, success=True, fail_code='NONE', step_ms=20,
                      place_err_mm=.1, goal_uuid=actions.ticket,
                      feedback=['APPROACH_PICK', 'GRASP', 'MOVE_PLACE', 'RELEASE'])
        return Mock(returncode=0, poll=lambda: 0, communicate=lambda timeout: (json.dumps(result), None))

    monkeypatch.setattr(hil_action.subprocess, 'Popen', client)
    terminal = actions.pick_goal(request)
    assert terminal['success'] and terminal['idx'] == idx and terminal['goal_uuid'] == actions.ticket
    assert terminal['host'] == 'mock-host'
    trial.place.assert_not_called()
    trial.place_goal.assert_called_once()
    assert trial.place_goal.call_args.args[0] == expected
    assert actions.send.call_args_list[0].kwargs['goal'] == wire_goal(expected)
    assert actions.send.call_args_list[-1].kwargs['place_err_mm'] == .1
    assert trial.arm.deadline == float('inf')


def test_default_admission_stays_on_suction_tray_and_route_session_rejects_invalid_goals():
    request = make_goal()
    message = dict(ticket=uuid4().hex, goal=wire_goal(request))
    default = BoardFixture(Mock(), Mock())
    with pytest.raises(ValueError):
        default.arm_goal(message)
    routed = BoardFixture(Mock(), Mock(), routes=True)
    shifted = make_goal()
    shifted.pick_x_m += 2 * BENCH['pick_tolerance_m']
    for invalid in (shifted, make_goal(verdict='NG'), make_goal(idx=-1), make_goal(slot='NG_ZONE')):
        with pytest.raises(ValueError):
            routed.arm_goal(dict(ticket=uuid4().hex, goal=wire_goal(invalid)))
        assert routed.goal is None
    routed.arm_goal(message)
    assert routed.goal == request
    routed.emergency(Bool(data=True))
    routed.emergency(Bool(data=False))
    routed.send.assert_called_with(dict(event='interrupt', ticket=message['ticket']))
    assert routed.interrupted
    routed.goal = None
    with pytest.raises(ValueError):
        routed.arm_goal(message)


def test_changed_destination_never_reaches_gazebo(monkeypatch):
    trial = SimpleNamespace(arm=Mock(), place_goal=Mock())
    actions = JetsonActions(trial, routes=True)
    actions.send = Mock()
    changed = make_goal(slot='SLOT_A')
    actions.wait_event = Mock(side_effect=[{}, dict(goal=wire_goal(changed), remaining_s=14.)])
    client = Mock(poll=lambda: 0)
    monkeypatch.setattr(hil_action.subprocess, 'Popen', Mock(return_value=client))
    with pytest.raises(ValueError, match='unexpected goal'):
        actions.pick_goal(make_goal())
    trial.place_goal.assert_not_called()
    trial.arm.interrupt.assert_called_once()
    assert actions.send.call_args.args == ('abort',)


@pytest.mark.parametrize('error', [-.2, float('nan'), BENCH['handoff']['part_tolerance_m']*1000+.1])
def test_invalid_settling_measurement_cannot_be_success(error):
    fixture = BoardFixture(Mock(), Mock(), routes=True)
    fixture.arm_goal(dict(ticket=uuid4().hex, goal=wire_goal(make_goal())))
    fixture.events.put(dict(event='result', ticket=fixture.ticket, place_err_mm=error))
    with pytest.raises(PickFailure, match='Invalid simulated placement error'):
        fixture.place(2, [], Mock())


def test_complete_phases_required_before_board_success():
    fixture = BoardFixture(Mock(), Mock(), routes=True)
    fixture.arm_goal(dict(ticket=uuid4().hex, goal=wire_goal(make_goal())))
    fixture.events.put(dict(event='result', ticket=fixture.ticket, place_err_mm=.1))
    with pytest.raises(PickFailure, match='Missing actuator feedback'):
        fixture.place(2, [], Mock())


@pytest.mark.parametrize('deliver_last', [True, False])
def test_result_before_release_feedback_is_correlated_and_bounded(monkeypatch, deliver_last):
    node, client = Mock(), Mock()
    node.get_node_names_and_namespaces.return_value = [('source', '/')]
    node.get_service_names_and_types_by_node.return_value = [(pick_action.ENDPOINT+'/_action/send_goal', [])]
    node.count_publishers.return_value = 1
    monkeypatch.setattr(pick_action, 'ActionClient', Mock(return_value=client))
    goal_id = RosUUID(uuid=list(uuid4().bytes))
    other_id = RosUUID(uuid=list(uuid4().bytes))
    handle = Mock(accepted=True, goal_id=goal_id)
    accepted = Future()
    accepted.set_result(handle)
    client.send_goal_async.return_value = accepted
    finished = Future()
    finished.set_result(SimpleNamespace(status=4, result=PickPlace.Result(
        success=True, place_err_mm=.1, fail_code='NONE', step_ms=100)))
    handle.get_result_async.return_value = finished

    class PendingFeedback(Event):
        def wait(self, timeout):
            if self.is_set():
                return True
            # The terminal result has arrived. Now flush queued topic deliveries.
            handle.get_result_async.assert_called_once()
            assert 0 < timeout <= pick_action.timeout('pick_place_action')
            callback = node.create_subscription.call_args.args[2]
            for phase in pick_action.PICK_PHASES:
                ticket = other_id if phase == 'RELEASE' and not deliver_last else goal_id
                callback(PickPlace.Impl.FeedbackMessage(
                    goal_id=ticket, feedback=PickPlace.Feedback(phase=phase)))
            return self.is_set()

    monkeypatch.setattr(pick_action, 'Event', PendingFeedback)
    on_timeout = Mock()
    if deliver_last:
        result = pick_action.send_pick(node, make_goal(), on_timeout, goal_uuid=goal_id)
        assert result['feedback'] == list(pick_action.PICK_PHASES)
        on_timeout.assert_not_called()
    else:
        with pytest.raises(TimeoutError, match='missing PickPlace feedback'):
            pick_action.send_pick(node, make_goal(), on_timeout, goal_uuid=goal_id)
        on_timeout.assert_called_once()
    node.destroy_subscription.assert_called_once_with(node.create_subscription.return_value)
    handle.cancel_goal_async.assert_not_called()
    client.destroy.assert_called_once()


def test_random_feed_admission_is_bounded_and_sim_only(monkeypatch):
    from bearing_workcell import settings
    request = make_goal()
    x, y, z = request.pick_x_m, request.pick_y_m, request.pick_z_m
    request.pick_x_m, request.pick_y_m = x + .015, y - .008
    monkeypatch.delenv('BEARING_SIM_RANDOM_ENTRY', raising=False)
    assert not hil_action.stopped_belt_goal(request)
    monkeypatch.setenv('BEARING_SIM_RANDOM_ENTRY', '1')
    monkeypatch.setitem(settings.CFG['system'], 'mode', 'sim')
    assert hil_action.stopped_belt_goal(request)
    request.pick_z_m = z + .0031
    assert not hil_action.stopped_belt_goal(request)
    request.pick_z_m = z
    request.pick_x_m, request.pick_y_m = x + .0175, y - .010
    assert not hil_action.stopped_belt_goal(request)
    request.pick_x_m = float('nan')
    assert not hil_action.stopped_belt_goal(request)
    request.pick_x_m, request.pick_y_m = x + .015, y - .008
    monkeypatch.setitem(settings.CFG['system'], 'mode', 'real')
    assert not hil_action.stopped_belt_goal(request)


def test_open_feed_gate_preserves_collision_and_clears_side_wall():
    import xml.etree.ElementTree as ET
    from math import pi
    from bearing_workcell.geometry import conveyor

    def blade(opened):
        root = ET.fromstring('<sdf><world/></sdf>')
        link = ET.Element('link')
        conveyor(root, link, gate_open=opened)
        gate = link.find("collision[@name='gate']")
        wall = link.find("collision[@name='chute1']")
        pos = list(map(float, gate.findtext('pose').split()))
        size = list(map(float, gate.findtext('geometry/box/size').split()))
        wall_top = float(wall.findtext('pose').split()[2]) + float(wall.findtext('geometry/box/size').split()[2])/2
        return pos, size, wall_top

    default, original, _ = blade(False)
    opened, blade_size, top = blade(True)
    assert original == blade_size and default[-1] == pytest.approx(pi/4)
    assert opened[-1] == pytest.approx(pi/2)
    assert opened[2] - blade_size[2]/2 > top
    stop_y = OFFSETS['conveyor_pick_zone'][1]
    reach = BENCH['spawn_half_range_m'][1] + BENCH['pick_tolerance_m'] + BENCH['bearings']['608ZZ'][1]/2
    assert opened[1] - blade_size[0]/2 > stop_y + reach
