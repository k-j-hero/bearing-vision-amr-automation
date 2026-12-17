"""End point faults injected without moving an arm."""
from unittest.mock import Mock

import numpy as np
import pytest
from bearing_interfaces.action import PickPlace
from gazebo_msgs.srv import GetEntityState, GetModelList

from bearing_workcell.pick_action import PickFailure
from bearing_workcell.route_action import RouteTrial, destination, part_height
from bearing_workcell.settings import OFFSETS
from bearing_workcell.trial import TABLE


def fixture(part='608ZZ', slot='SLOT_A'):
    x, y, z = OFFSETS['conveyor_pick_zone']
    h = part_height(part)
    goal = PickPlace.Goal(part_type=part, verdict='OK', target_slot=slot, pocket_idx=2,
                          pick_x_m=x, pick_y_m=y, pick_z_m=z+h, pick_mode='DETERMINISTIC')
    trial = object.__new__(RouteTrial)
    trial.record = Mock()
    trial.move_part = Mock()
    grid = GetEntityState.Response(success=True)
    origin = grid.state.pose.position
    origin.x, origin.y, origin.z = OFFSETS[slot.lower()+'_origin']
    origin.z += TABLE
    grid.state.pose.orientation.w = 1.
    listing = GetModelList.Response(success=True, model_names=['ut_'+part+'_0'])
    trial.call = lambda srv, request: listing if srv is GetModelList else grid
    src = np.array([x, y, z+h/2+TABLE])
    target = destination(goal) + [0, 0, TABLE]
    trial.pos = Mock(side_effect=[src, target])
    return trial, goal, grid, src, target


@pytest.mark.parametrize('slot', ['SLOT_A', 'SLOT_B'])
@pytest.mark.parametrize('delta', [[.001, 0, 0], [0, 0, .0025], [0, 0, -.001]])
def test_fixed_tray_false_success(slot, delta):
    trial, goal, _, src, target = fixture(slot=slot)
    trial.pos.side_effect = [src, target + delta]
    with pytest.raises(PickFailure, match='JIG_GRASP_FAIL'):
        trial.place_goal(goal, Mock())


@pytest.mark.parametrize('part,gap', [('608ZZ', .55), ('607ZZ', 2.05), ('606ZZ', 3.), ('DUMMY_608', .55)])
def test_clearance_by_spec_before_and_after(part, gap):
    trial, goal, grid, src, target = fixture(part)
    grid.state.pose.position.x += .00025
    # A real offset within this pocket can lie outside the nominal world circle.
    centre = target + [.00025, 0., 0.]
    trial.pos.side_effect = [src, centre + [(gap-.05)/1000, 0, 0]]
    assert trial.place_goal(goal, Mock()) == pytest.approx(gap-.05)
    gate = trial.move_part.call_args.kwargs['before_release']
    gate(centre+[0., 0., .0015])
    for delta in ([gap/1000, 0., .0015], [0., 0., .0025], [0., 0., float('nan')]):
        with pytest.raises(PickFailure):
            gate(centre+delta)
    trial.pos.side_effect = [src, centre + [0., (gap+.01)/1000, 0.]]
    with pytest.raises(PickFailure):
        trial.place_goal(goal, Mock())


def test_overlapping_edge_of_displaced_part_blocks_motion():
    trial, goal, grid, src, target = fixture()
    listing = GetModelList.Response(success=True, model_names=['ut_608ZZ_0', 'ut_608ZZ_1'])
    trial.call = lambda srv, request: listing if srv is GetModelList else grid
    trial.pos.side_effect = [src, target+[.012, 0., 0.]]
    with pytest.raises(PickFailure, match='occupied'):
        trial.place_goal(goal, Mock())
    trial.move_part.assert_not_called()


def test_actual_yaw_changes_pocket_centre():
    trial, goal, grid, src, target = fixture()
    yaw = .01
    grid.state.pose.orientation.z = float(np.sin(yaw/2))
    grid.state.pose.orientation.w = float(np.cos(yaw/2))
    trial.pos.side_effect = [src, target + [0., -.0004, 0.]]
    with pytest.raises(PickFailure):
        trial.place_goal(goal, Mock())
