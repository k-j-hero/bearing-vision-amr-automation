"""Check release admission in the ROS Gazebo adapter without sending any ROS goals."""
from itertools import product
from threading import Condition
from unittest.mock import Mock

import numpy as np
import pytest
from bearing_interfaces.action import PickPlace
from gazebo_msgs.srv import GetEntityState, GetModelList

from bearing_workcell import route_action, trial
from bearing_workcell.pick_action import PickFailure
from bearing_workcell.settings import BENCH, OFFSETS


def scene(monkeypatch, slot='SLOT_A', index=0, spec='608ZZ', fault=None):
    task = object.__new__(route_action.RouteTrial)
    robot = task.arm = Mock(estop=False, interrupted=False, received=0., deadline=10.,
                            condition=Condition())
    task.planner = None
    task.record = task.join = task.require_retracted = Mock()
    t = [0.]
    observations = []
    x, y, z = OFFSETS['conveyor_pick_zone']
    h = route_action.part_height(spec)
    goal = PickPlace.Goal(part_type=spec, verdict='NG' if index < 0 else 'OK', target_slot=slot,
                          pocket_idx=index, pick_x_m=x, pick_y_m=y, pick_z_m=z+h,
                          pick_mode='DETERMINISTIC')
    name = 'ut_'+spec+'_0'
    listing = GetModelList.Response(success=True, model_names=[name])
    grid = GetEntityState.Response(success=True)
    p = grid.state.pose.position
    p.x, p.y, p.z = OFFSETS['slot_b_origin' if slot == 'SLOT_B' else 'slot_a_origin']
    p.z += trial.TABLE
    grid.state.pose.orientation.w = 1.
    task.call = lambda srv, req: listing if srv is GetModelList else grid
    start = np.array([x, y, z+h/2+trial.TABLE])
    centre = route_action.destination(goal)+[0, 0, trial.TABLE]
    at_drop = centre+[0, 0, trial.H['drop_clearance_m']]
    task.pos = Mock(side_effect=[start, start, start, start+[0, 0, .01], at_drop, centre, centre, centre])

    def advance(seconds):
        t[0] += seconds
        if fault in ('estop', 'interrupted'):
            setattr(robot, fault, True)
        elif fault == 'drift':
            robot.position = np.array(robot.position)+.01
        elif fault == 'stale':
            robot.received = -trial.timeout('modbus_io')
        elif fault == 'timeout':
            robot.deadline = t[0]
        elif fault == 'tray':
            p.x = OFFSETS['slot_a_origin'][0]+.00022
            p.y = OFFSETS['slot_a_origin'][1]+.00022
        elif fault == 'rotation':
            grid.state.pose.orientation.z = float(np.sin(.005))
            grid.state.pose.orientation.w = float(np.cos(.005))

    def move(target, **kwargs):
        robot.position = target
        robot.received = t[0]

    # Use the real phase order, clock checks and grid transform, without IK/ROS I/O.
    monkeypatch.setattr(trial, 'solve', lambda x, y, z, q: [x, y, z, 0., 0., q])
    monkeypatch.setattr(trial, 'monotonic', lambda: t[0])
    monkeypatch.setattr(trial, 'sleep', advance)
    robot.move.side_effect = move
    task.release = Mock(side_effect=lambda *_: observations.append(('detach', t[0])))

    def execute():
        return task.place_goal(goal, lambda phase, _: observations.append((phase, t[0])))

    return task, observations, execute


@pytest.mark.parametrize('slot,index,spec', product(('SLOT_A', 'SLOT_B'), range(6), BENCH['bearings']))
def test_hold_once_before_tray_release_feedback_and_detach(monkeypatch, slot, index, spec):
    task, observed, execute = scene(monkeypatch, slot, index, spec)
    assert execute() == pytest.approx(0.)
    assert observed == [('APPROACH_PICK', 0.), ('GRASP', 0.), ('MOVE_PLACE', 0.),
                        ('RELEASE', .05), ('detach', .05)]
    task.release.assert_called_once()


def test_ng_does_not_receive_tray_hold(monkeypatch):
    task, observed, execute = scene(monkeypatch, 'NG_ZONE', -1)
    execute()
    assert observed[-2:] == [('RELEASE', 0.), ('detach', 0.)]
    task.release.assert_called_once()


@pytest.mark.parametrize('fault,exception', [
    ('estop', RuntimeError), ('interrupted', RuntimeError),
    ('timeout', TimeoutError), ('stale', TimeoutError),
    ('drift', PickFailure), ('tray', PickFailure), ('rotation', PickFailure),
])
def test_stop_before_release(monkeypatch, fault, exception):
    task, observed, execute = scene(monkeypatch, fault=fault)
    with pytest.raises(exception, match='residual' if fault in ('tray', 'rotation') else None):
        execute()
    assert observed[-1][0] == 'MOVE_PLACE'
    task.release.assert_not_called()


def test_target_residual_is_radial_in_horizontal_plane():
    target = np.array([.045, .235, .012])
    trial.check_target_xy(target, target)
    trial.check_target_xy(target+[.00018, .00024, .001], target)
    for shift in ([.0001801, .00024, 0.], [float('nan'), 0., 0.]):
        with pytest.raises(PickFailure, match='residual'):
            trial.check_target_xy(target+shift, target)


@pytest.mark.parametrize('stage', ['before_lower', 'at_entry', 'before_detach'])
def test_moving_tray_uses_actual_datum_before_detach(stage):
    task = object.__new__(trial.Trial)
    task.pos = Mock()
    task.record = Mock()

    def check_datum(*args, check_pocket):
        task.pos.return_value = args[4]+[0., .000301, trial.TABLE]
        check_pocket(stage)

    task.move_part = check_datum
    with pytest.raises(PickFailure, match='residual'):
        task.place(0, None)
