"""Replay retention and fourth-reject observations without a ROS graph."""
from pathlib import Path
from threading import Condition
from types import SimpleNamespace as Msg
from unittest.mock import Mock

import numpy as np
import pytest

from bearing_workcell.pick_action import PickFailure


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import verify_pick_routes
    return verify_pick_routes


@pytest.mark.parametrize('delta', [[.0006, 0., 0.], [0., 0., .0004]])
def test_prior_pocket_uses_measured_frame(tool, delta):
    trial = Mock()
    goal = tool.make_goal('608ZZ', 'SLOT_A', 0, 'OK')
    target = tool.destination(goal) + [0., 0., tool.TABLE]
    expected = {'old': (goal, target)}
    shift = np.array([-.0002, 0., -.00015])
    origin = np.array(tool.OFFSETS['slot_a_origin']) + [0., 0., tool.TABLE] + shift
    trial.verify_grid.return_value = origin, np.eye(3)
    trial.pos.return_value = target + shift
    assert tool.check_retained(trial, expected)['old'] == pytest.approx(.25)
    trial.pos.return_value = target + shift + delta
    with pytest.raises(PickFailure, match='clearance'):
        tool.check_retained(trial, expected)


def test_reject_support_and_separation(tool):
    trial = Mock()
    goal = tool.make_goal('608ZZ', 'NG_ZONE', -1, 'NG')
    target = tool.destination(goal) + [0., 0., tool.TABLE]
    expected = {'old': (goal, target)}
    trial.pos.return_value = target + [0., 0., .0005]
    with pytest.raises(PickFailure, match='height'):
        tool.check_retained(trial, expected)
    trial.pos.return_value = target
    expected['next'] = (goal, target)
    with pytest.raises(RuntimeError, match='separated'):
        tool.check_retained(trial, expected)


@pytest.mark.parametrize('fault', [None, 'move', 'travel', 'gap', 'timeout'])
def test_plate_probe(tool, monkeypatch, fault):
    trial = Mock()
    trial.arm.publisher.get_subscription_count.return_value = 2
    callbacks, clock = {}, [0.]
    trial.node.create_subscription.side_effect = lambda _, name, cb, depth: callbacks.update({name: cb})
    monkeypatch.setattr(tool, 'monotonic', lambda: clock[0])
    q = np.array(tool.BENCH['park_rad'])

    def state(position):
        clock[0] += .01
        callbacks[tool.STATES](Msg(name=tool.ARM, position=position))

    class Replay(Condition):
        def wait_for(self, predicate, timeout):
            for _ in range(15):
                if predicate():
                    return True
                state(q)
            return False

    def send(*_):
        target = q+.1 if fault == 'move' else q
        point = Msg(positions=target, velocities=[0.]*len(q),
                    time_from_start=Msg(sec=0, nanosec=tool.BENCH['poll_ms']*1_000_000))
        callbacks[tool.TRAJECTORY](Msg(joint_names=tool.ARM, points=[point]))
        if fault == 'gap':
            clock[0] += .06
        if fault == 'timeout':
            monkeypatch.setattr(Replay, 'wait_for', lambda *_: False)
        state(q+.1 if fault == 'travel' else q)
        return {'success': False}

    monkeypatch.setattr(tool, 'Condition', Replay)
    monkeypatch.setattr(tool, 'send_pick', send)
    if fault:
        with pytest.raises(RuntimeError, match='Motion or incomplete'):
            tool.probe_full_plate(trial, Mock())
    else:
        assert tool.probe_full_plate(trial, Mock()) == {'success': False}
        assert trial.record.call_args.kwargs['holds'] == 1
