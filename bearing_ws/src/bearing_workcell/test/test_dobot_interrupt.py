"""Cancellation boundaries of the isolated position-replay handover."""
from time import monotonic
from unittest.mock import Mock, PropertyMock, patch

import pytest
from builtin_interfaces.msg import Time
from rclpy.action import CancelResponse
from std_msgs.msg import Bool

from bearing_workcell import dobot_hil
from bearing_workcell.arm import SO101


@pytest.fixture
def bench(monkeypatch):
    node = Mock()
    node.get_service_names_and_types.return_value = []
    node.get_clock().now().to_msg.return_value = Time()
    trial = Mock(node=node, guarded=True, arm=SO101(Mock()), calls={}, started=monotonic())
    trial.pos.return_value = dobot_hil.DECK.copy()
    with patch.object(dobot_hil.DobotHIL, 'pose'), patch.object(dobot_hil, 'ActionClient'), \
            patch.object(dobot_hil, 'ActionServer') as action:
        handover = dobot_hil.DobotHIL(trial)
    assert action.call_args.kwargs['cancel_callback'] == handover.cancel
    handover.before = dobot_hil.SLOT.copy()
    handover.segment = Mock()
    handover.measure_parts = Mock(return_value=[0.] * dobot_hil.CFG['system']['tray_capacity'])
    monkeypatch.setattr(dobot_hil, 'sleep', lambda seconds: None)
    return handover, Mock(is_active=True, is_cancel_requested=False)


def test_cancel_during_kinematics_holds_last_position_and_keeps_tray(bench, monkeypatch):
    handover, goal = bench
    handover.command(handover.park)
    solve = dobot_hil.solve

    def cancel_while_solving(target):
        solution = solve(target)
        assert handover.cancel(goal) == CancelResponse.ACCEPT
        goal.is_cancel_requested = True
        return solution

    def segment(start, end, label, carrying=False):
        if label == 'lift':
            handover.command(handover.park)

    handover.segment.side_effect = segment
    monkeypatch.setattr(dobot_hil, 'solve', cancel_while_solving)
    result = handover.execute(goal)
    assert not result.success and result.fail_code == 'JIG_GRASP_FAIL'
    assert handover.trial.arm.interrupted
    with pytest.raises(RuntimeError, match='stopped'):
        handover.command(handover.park)
    handover.sender.publish.assert_called_once()
    assert len(handover.commands) == 1
    assert handover.trial.join.called
    handover.trial.release.assert_not_called()
    goal.canceled.assert_called_once()
    goal.abort.assert_not_called()
    goal.succeed.assert_not_called()


@pytest.mark.parametrize('signal', ['cancel', 'estop', 'timeout'])
def test_terminal_measurement_cannot_hide_interruption(bench, signal):
    handover, goal = bench

    def interrupt(_tray):
        if signal == 'cancel':
            assert handover.cancel(goal) == CancelResponse.ACCEPT
            # The ROS action state can lag callback acceptance briefly.
            type(goal).is_cancel_requested = PropertyMock(side_effect=[False, True, True])
        elif signal == 'estop':
            handover.trial.arm.emergency(Bool(data=True))
            handover.trial.arm.emergency(Bool(data=False))
        else:
            handover.deadline = monotonic()-1
        return [0.] * dobot_hil.CFG['system']['tray_capacity']

    handover.measure_parts.side_effect = interrupt
    result = handover.execute(goal)
    assert not result.success
    assert result.fail_code == ('COM_TIMEOUT' if signal == 'timeout' else 'JIG_GRASP_FAIL')
    goal.succeed.assert_not_called()
    assert goal.canceled.call_count == int(signal == 'cancel')
    assert goal.abort.call_count == int(signal != 'cancel')
    assert handover.trial.arm.deadline == float('inf')


def test_cancel_before_execution_blocks_first_segment(bench):
    handover, goal = bench
    assert handover.cancel(goal) == CancelResponse.ACCEPT
    goal.is_cancel_requested = True
    assert not handover.execute(goal).success
    handover.segment.assert_not_called()
    handover.trial.join.assert_not_called()
    goal.canceled.assert_called_once()


def test_successful_handover_rejects_late_cancel(bench):
    handover, goal = bench
    assert handover.execute(goal).success
    goal.succeed.assert_called_once()
    goal.is_active = False
    assert handover.cancel(goal) == CancelResponse.REJECT
    assert not handover.trial.arm.interrupted
