"""Insertion into the moving team tray with a virtual handover datum."""
from unittest.mock import Mock

import numpy as np
import pytest

from bearing_workcell import arm, trial
from bearing_workcell.handoff_fixture import H, RADIAL_GAP, STOP_GAP
from bearing_workcell.hil_plan import verify_solution
from bearing_workcell.kinematics import forward, solve
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.tray import T, pockets


@pytest.mark.parametrize('idx', range(6))
def test_measured_release_and_interpolated_entry_stay_inside_collar(idx, monkeypatch):
    """Sample the commanded joint path, allowing for both axes of nest clearance."""
    task = trial.Trial.__new__(trial.Trial)
    task.arm = Mock()
    task.planner = None
    task.record = task.join = task.require_retracted = Mock()
    task.release = Mock()
    monkeypatch.setattr(trial, 'sleep', lambda seconds: None)
    h = trial.HEIGHT
    source = np.array(OFFSETS['conveyor_pick_zone']) + [0., 0., h]
    grasp = source + [0., 0., trial.TABLE-h/2]
    dest = trial.SLOT + [*pockets()[idx], T['floor_m'] + h/2]
    centre = dest + [0., 0., trial.TABLE]
    low = centre + [0., 0., H['drop_clearance_m']]
    task.pos = Mock(side_effect=[grasp, grasp, grasp+[0., 0., .01], low,
                                low-centre, centre, centre, np.zeros(3)])
    pocket = Mock()
    task.move_part(idx, source, 'part', h, dest, Mock(), ['part'], check_pocket=pocket)
    assert [c.args[0] for c in pocket.call_args_list] == [
        'before_lower', 'at_entry', 'before_detach', 'after_detach', 'after_retract']
    task.release.assert_called_once()
    assert [c.kwargs['reference'] for c in task.pos.call_args_list if c.kwargs] == [
        f'trial_slot_a::pocket_{idx}']*2
    commands = task.arm.move.call_args_list
    assert len(commands) == 10  # nine targets and the park pose
    assert all(c.kwargs['settle'] for c in commands[5:7])
    entry, release = [np.asarray(c.args[0]) for c in commands[5:7]]
    for pose in np.linspace(entry, release, 101):
        tcp = forward(pose[:-1])[0]*[-1, -1, 1] + OFFSETS['so101_base']
        assert np.linalg.norm(tcp[:2] - dest[:2]) + np.sqrt(2)*STOP_GAP < RADIAL_GAP
    assert tcp[2] == pytest.approx(low[2]-trial.TABLE, abs=1.e-6)
    # A shifted datum at release must stop this run before a detach is sent.
    task.release.reset_mock()
    task.pos.side_effect = [grasp, grasp, grasp+[0., 0., .01], low,
                            low-centre-[RADIAL_GAP*1.01, 0., 0.]]
    with pytest.raises(trial.PickFailure, match='clearance'):
        task.move_part(idx, source, 'part', h, dest, Mock(), ['part'], check_pocket=pocket)
    task.release.assert_not_called()


def test_moving_tray_plan_cannot_omit_entry():
    x, y, z = trial.SLOT
    dx, dy = pockets()[1]
    target = (x+dx, y+dy, z+T['floor_m']+trial.HEIGHT/2+T['collar_height_m'], H['hold_rad'])
    q = solve(*target)
    assert verify_solution([target]*9, [q]*9, arm.joint_limits()) < .3
    with pytest.raises(ValueError, match='joint array'):
        verify_solution([target]*9, [q]*8, arm.joint_limits())


@pytest.mark.parametrize('interrupt', [True, False])
def test_settle_requires_new_in_band_samples_and_honours_stop(monkeypatch, interrupt):
    robot = arm.SO101(Mock())
    clock = [1.]
    monkeypatch.setattr(arm, 'monotonic', lambda: clock[0])
    robot.received = clock[0]
    target = BENCH['park_rad']
    robot.position = target
    robot.planned_move = Mock(return_value=(Mock(), .05))
    readings = iter([0., .002, 0., 0., 0., 0.])

    def feedback(seconds):
        clock[0] += .02
        error = next(readings)
        robot.received = clock[0]
        robot.position = [target[0]+error, *target[1:]]
        if interrupt:
            robot.interrupt()

    monkeypatch.setattr(robot.condition, 'wait', feedback)
    if interrupt:
        with pytest.raises(RuntimeError, match='interrupted'):
            robot.move(target, settle=True)
    else:
        robot.move(target, settle=True)
        assert clock[0] == pytest.approx(1.12)
    assert not robot.moving
