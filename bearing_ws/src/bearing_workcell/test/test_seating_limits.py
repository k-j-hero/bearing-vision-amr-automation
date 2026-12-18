"""End point faults injected without moving an arm."""
from unittest.mock import Mock

import numpy as np
import pytest
from bearing_interfaces.action import PickPlace
from gazebo_msgs.srv import GetEntityState, GetModelList

from bearing_workcell.pick_action import PickFailure
from bearing_workcell.route_action import RouteTrial, destination, part_height
from bearing_workcell.settings import BENCH, OFFSETS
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


def add_resident(trial, src, target, part, slot):
    resident = PickPlace.Goal(part_type=part, verdict='OK', target_slot=slot, pocket_idx=0,
                              pick_mode='DETERMINISTIC')
    listing = trial.call(GetModelList, GetModelList.Request())
    listing.model_names.append('ut_'+part+'_1')
    trial.pos.side_effect = [src, destination(resident) + [0, 0, TABLE], target]
    return listing


@pytest.mark.parametrize('slot', ['SLOT_A', 'SLOT_B'])
@pytest.mark.parametrize('resident,requested', [('608ZZ', '607ZZ'), ('606ZZ', '608ZZ'),
                                                ('DUMMY_608', '608ZZ')])
def test_mixed_tray_blocked_before_motion_until_cleared(slot, resident, requested):
    trial, goal, _, src, target = fixture(requested, slot)
    listing = add_resident(trial, src, target, resident, slot)
    with pytest.raises(PickFailure, match=f'{slot} contains {resident} .*requested {requested}') as exc:
        trial.place_goal(goal, Mock())
    assert exc.value.code == 'JIG_GRASP_FAIL'
    trial.move_part.assert_not_called()
    listing.model_names.pop()
    trial.pos.side_effect = [src, target]
    assert trial.place_goal(goal, Mock()) == pytest.approx(0.)


@pytest.mark.parametrize('resident,slot', [('608ZZ', 'SLOT_A'), ('607ZZ', 'SLOT_B')])
def test_matching_tray_or_different_slot_allows_motion(resident, slot):
    trial, goal, _, src, target = fixture()
    add_resident(trial, src, target, resident, slot)
    assert trial.place_goal(goal, Mock()) == pytest.approx(0.)
    trial.move_part.assert_called_once()


def test_reject_ignores_other_types_in_trays():
    trial, goal, _, src, _ = fixture()
    goal.verdict, goal.target_slot, goal.pocket_idx = 'NG', 'NG_ZONE', -1
    add_resident(trial, src, destination(goal) + [0, 0, TABLE], '607ZZ', 'SLOT_A')
    assert trial.place_goal(goal, Mock()) == pytest.approx(0.)
    trial.move_part.assert_called_once()


@pytest.mark.parametrize('slot', ['SLOT_A', 'SLOT_B'])
@pytest.mark.parametrize('dx,dy,blocked', [
    (.0005, None, True), (.00945, None, True), (.0096, None, False),
    (.006, .006, True), (.007, .007, False),
])
def test_overhanging_other_spec_uses_actual_tray_edges_and_corners(slot, dx, dy, blocked):
    trial, goal, grid, src, target = fixture(slot=slot)
    add_resident(trial, src, target, '607ZZ', slot)
    yaw = .01
    grid.state.pose.orientation.z = float(np.sin(yaw/2))
    grid.state.pose.orientation.w = float(np.cos(yaw/2))
    rotation = np.array([[np.cos(yaw), -np.sin(yaw), 0.],
                         [np.sin(yaw), np.cos(yaw), 0.], [0., 0., 1.]])
    origin = np.array(OFFSETS[slot.lower()+'_origin']) + [0., 0., TABLE]
    tray = BENCH['tray']
    local = [tray['width_m']/2 + dx, 0. if dy is None else tray['depth_m']/2 + dy,
             tray['floor_m'] + part_height('607ZZ')/2]
    trial.pos.side_effect = [src, origin + rotation @ local, origin + rotation @ (target-origin)]
    if blocked:
        with pytest.raises(PickFailure, match=f'{slot} contains 607ZZ') as exc:
            trial.place_goal(goal, Mock())
        assert exc.value.code == 'JIG_GRASP_FAIL'
        trial.move_part.assert_not_called()
    else:
        assert trial.place_goal(goal, Mock()) == pytest.approx(0.)
        trial.move_part.assert_called_once()


def test_actual_yaw_changes_pocket_centre():
    trial, goal, grid, src, target = fixture()
    yaw = .01
    grid.state.pose.orientation.z = float(np.sin(yaw/2))
    grid.state.pose.orientation.w = float(np.cos(yaw/2))
    trial.pos.side_effect = [src, target + [0., -.0004, 0.]]
    with pytest.raises(PickFailure):
        trial.place_goal(goal, Mock())
