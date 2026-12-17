"""Stateless NG targets inside the independent plate, including removal and saturation."""
import numpy as np
import pytest
from unittest.mock import Mock

from gazebo_msgs.srv import GetModelList
from bearing_interfaces.action import PickPlace

from bearing_workcell.pick_action import PickFailure
from bearing_workcell.route_action import RouteTrial, destination, reject_target, part_height
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.trial import TABLE


def make_goal(part, verdict):
    x, y, z = OFFSETS['conveyor_pick_zone']
    return PickPlace.Goal(part_type=part, verdict=verdict, target_slot='NG_ZONE', pocket_idx=-1,
                          pick_x_m=x, pick_y_m=y, pick_z_m=z+part_height(part), pick_mode='DETERMINISTIC')


def test_three_occupied_centres_and_recovery_when_removed():
    goal = make_goal('608ZZ', 'NG')
    target = destination(goal)
    occupied = []
    for _ in range(3):
        point = reject_target(target, occupied)
        assert np.all(np.abs(point[:2]-target[:2])+.01095+.003 <= np.asarray(BENCH['ng_plate_m'])/2+1.e-12)
        assert all(np.linalg.norm(prev-point) > .0219+.003 for prev in occupied)
        occupied.append(point)
    with pytest.raises(PickFailure, match='full'):
        reject_target(target, occupied)
    np.testing.assert_allclose(reject_target(target, occupied[1:]), target)


@pytest.mark.parametrize('fault', ['full', 'moved', 'unknown', 'edge', 'high', 'release', 'seat'])
def test_block_before_motion_or_check_reject_before_release(fault):
    trial = object.__new__(RouteTrial)
    trial.record = Mock()
    goal = make_goal('607ZZ', 'OK')
    target = destination(goal)
    bodies = {'ut_607ZZ_3': np.array([goal.pick_x_m, goal.pick_y_m, goal.pick_z_m-part_height('607ZZ')/2])}
    occupied = []
    for i in range(3 if fault == 'full' else 1):
        occupied.append(reject_target(target, occupied))
        bodies[f'ut_607ZZ_{i}'] = occupied[-1]
    trial.pos = lambda body: bodies[body] + [0., 0., TABLE]
    if fault == 'unknown':
        bodies['ut_foreign_3'] = target
    if fault == 'edge':
        bodies['ut_607ZZ_0'] = target + [.034, 0., 0.]
    if fault == 'high':
        bodies['ut_607ZZ_0'] = target + [0., 0., .0025]
    trial.call = Mock(return_value=GetModelList.Response(success=True, model_names=list(bodies)))

    def move(*args, **kw):
        if fault == 'moved':
            bodies['ut_607ZZ_0'] = args[4]
        kw['before_release'](args[4]+[0, 0, TABLE+(.0025 if fault == 'release' else .0015)])
        bodies['ut_607ZZ_3'] = args[4]+[0., 0., .0025]
    trial.move_part = Mock(side_effect=move)
    with pytest.raises(PickFailure, match='JIG_GRASP_FAIL'):
        trial.place_goal(goal, Mock())
    assert trial.move_part.call_count == int(fault in ('moved', 'release', 'seat'))
