"""Replay observed trajectory and state callbacks. No ROS graph or Gazebo."""
from pathlib import Path
from types import SimpleNamespace as Msg
from unittest.mock import Mock

import numpy as np
import pytest


@pytest.fixture
def replay(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import verify_pick_routes as tool

    def run(stage, mode, fault=None):
        clock = [0.]
        report, callbacks, records = {}, {}, []
        node = Mock()
        trial = Msg(node=node, arm=Mock(), trace=tmp_path)
        trial.arm.publisher.get_subscription_count.return_value = 2
        node.create_subscription.side_effect = lambda _, name, cb, depth: callbacks.update({name: cb})
        monkeypatch.setattr(tool, 'monotonic', lambda: clock[0])
        monkeypatch.setattr(tool, 'dump', lambda _, value: report.update(value))
        monkeypatch.setattr(tool, 'read_records', lambda *_: records)
        monkeypatch.setattr(tool, 'wait', lambda future, _: future)
        client = Mock()
        monkeypatch.setattr(tool, 'ActionClient', lambda *a, **kw: client)
        stop = node.create_publisher.return_value
        initial = np.array(tool.BENCH['park_rad'])
        origin = initial.copy()
        if stage != 'approach':
            origin[-1] = tool.BENCH['handoff']['hold_rad']
        axis = 3 if stage == 'lower' else 0
        target = origin.copy()
        target[axis] += -.28 if stage == 'lower' else 2.2
        q = origin + (target-origin)*(.1 if fault != 'stationary' else 0.)

        def state(position):
            clock[0] += .01
            callbacks[tool.STATES](Msg(name=tool.ARM, position=position))

        def command(*points):
            end = Msg(sec=0, nanosec=tool.BENCH['poll_ms']*1_000_000)
            trajectory = [Msg(positions=v, velocities=[0.]*6, time_from_start=end) for v in points]
            callbacks[tool.TRAJECTORY](Msg(joint_names=tool.ARM, points=trajectory))

        def interrupt(*_):
            command(q)
            if fault == 'move':
                command(q, target)
            if fault == 'short_move':
                command(target)
            if fault == 'detach':
                records.append(dict(phase='joint_request', service='Detach'))
            for _ in range(40):
                state(target if fault == 'short_move' else q)
            return Msg(goals_canceling=[1])

        def goal(_, feedback_callback):
            feedback_callback(Msg(feedback=Msg(phase='APPROACH_PICK')))
            if stage != 'approach':
                for phase in ('GRASP', 'MOVE_PLACE'):
                    feedback_callback(Msg(feedback=Msg(phase=phase)))
                records.extend([dict(phase='joint_request', service='Attach'), dict(phase='joint_complete')])
                for _ in range(4 if stage == 'turn' else 5):
                    command(initial, origin)
            command(origin, target)
            state(q)
            status = tool.GoalStatus.STATUS_ABORTED if mode == 'estop' else tool.GoalStatus.STATUS_CANCELED
            result = Msg(status=status, result=Msg(success=False, fail_code='JIG_GRASP_FAIL'), done=lambda: False)
            return Msg(accepted=True, get_result_async=lambda: result, cancel_goal_async=interrupt)

        monkeypatch.setattr(tool, 'spawn_part', lambda *_: [state(initial) for _ in range(3)])
        monkeypatch.setattr(tool, 'timeout', lambda _: .01)
        client.send_goal_async.side_effect = goal
        stop.publish.side_effect = interrupt
        tool.check_stop(trial, None, mode, stage)
        return report
    return run


@pytest.mark.parametrize('mode', ['cancel', 'estop'])
@pytest.mark.parametrize('stage, ordinal', [('approach', 1), ('turn', 5), ('lower', 6)])
def test_interrupt_requires_observed_travel(replay, mode, stage, ordinal):
    report = replay(stage, mode)
    assert report['passed'] and report['trigger']['command'] == ordinal
    assert report['trigger']['fraction'] == pytest.approx(.1)
    assert report['joint_requests'] == ([] if stage == 'approach' else ['Attach'])
    assert report['motion_commands_after_interrupt'] == 0


@pytest.mark.parametrize('fault', ['stationary', 'move', 'short_move', 'detach'])
def test_command_alone_and_post_stop_motion_or_detach_cannot_pass(replay, fault):
    with pytest.raises(RuntimeError, match='establish' if fault == 'stationary' else 'extra motion'):
        replay('lower', 'estop', fault)
