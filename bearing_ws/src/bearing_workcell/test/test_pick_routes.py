"""Regression checks for the independent A/B/NG fixture and action contract."""
from threading import Condition
from types import SimpleNamespace
from unittest.mock import Mock
import xml.etree.ElementTree as ET

from bearing_interfaces.action import PickPlace
import numpy as np
import pytest
from std_msgs.msg import Bool

from bearing_workcell.arm import SO101
from bearing_workcell.fixture import world
from bearing_workcell.geometry import add_bearing
from bearing_workcell.pick_action import supported
from bearing_workcell.route_action import PARTS, destination, part_height, routed_goal
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.tray import T


def goal(part='608ZZ', slot='SLOT_A', idx=0, verdict='OK'):
    x, y, z = OFFSETS['conveyor_pick_zone']
    return PickPlace.Goal(part_type=part, verdict=verdict, target_slot=slot, pocket_idx=idx,
                          pick_x_m=x, pick_y_m=y, pick_z_m=z+part_height(part), pick_mode='DETERMINISTIC')


@pytest.mark.parametrize('part', PARTS)
@pytest.mark.parametrize('slot', ['SLOT_A', 'SLOT_B'])
def test_frozen_six_pocket_centres(part, slot):
    centre = np.array(OFFSETS[slot.lower()+'_origin'])
    pitch = BENCH['pocket_pitch_m']
    for index in range(6):
        request = goal(part, slot, index)
        assert routed_goal(request)
        assert np.allclose(destination(request)-centre,
                           [(index%3-1)*pitch, (index//3-.5)*pitch, T['floor_m']+part_height(part)/2])


@pytest.mark.parametrize('slot,idx,verdict', [('SLOT_B', 6, 'OK'), ('SLOT_A', -1, 'OK'),
                                              ('SLOT_B', 1, 'NG'), ('NG_ZONE', 0, 'NG'),
                                              ('NG_ZONE', -1, 'UNKNOWN')])
def test_invalid_route_request(slot, idx, verdict):
    request = goal(slot=slot, idx=idx, verdict=verdict)
    assert not routed_goal(request)
    with pytest.raises(ValueError):
        destination(request)


def test_ng_and_independent_route_guard():
    for verdict in ('OK', 'NG'):  # Wrong-size OK may also be directed to NG by the master.
        request = goal(slot='NG_ZONE', idx=-1, verdict=verdict)
        assert routed_goal(request) and not supported(request)
    assert supported(goal()) and not supported(goal(slot='SLOT_B'))
    request = goal()
    request.pick_y_m = float('nan')
    assert not routed_goal(request)


def test_models_are_distinct_and_the_ordinary_fixture_stays_unchanged(tmp_path):
    route = ET.fromstring(world(True, tmp_path, '608ZZ', suction=False, route_fixture=True))
    regular = ET.fromstring(world(True, tmp_path, '608ZZ', suction=False))
    for slot in ('a', 'b'):
        selector = f"world/model[@name='route_slot_{slot}_origin']"
        assert route.find(selector+"/link/collision[@name='base']") is not None
        assert regular.find(selector) is None
    assert route.find("world/model[@name='bearing']") is None
    assert regular.find("world/model[@name='bearing']") is not None
    add_bearing(route, 'DUMMY_608', tmp_path, 'ut_DUMMY_608_0')
    dummy = route.find("world/model[@name='ut_DUMMY_608_0']/link")
    diameter = 2*float(dummy.findtext('collision/geometry/cylinder/radius'))
    assert diameter == BENCH['bearings']['608ZZ'][1]
    assert float(dummy.findtext('inertial/mass')) == BENCH['bearings']['608ZZ'][3]


def test_estop_pulse_in_between_waypoints_remains_latched():
    arm = SimpleNamespace(condition=Condition(), estop=False, interrupted=False, moving=False,
                          deadline=100., stop=Mock())
    SO101.emergency(arm, Bool(data=True))
    SO101.emergency(arm, Bool(data=False))
    assert not arm.estop and arm.interrupted
    arm.stop.assert_called_once()


@pytest.mark.parametrize('shift', [
    (.002, .005, -.003, .001, 0, 0),
    (1.8, -.8, .5, 1.5, -1.5, .1),
    (0., 0., 0., 0., 0., 0.),
])
def test_route_profile_keeps_joint_limits_throughout_each_segment(shift):
    from bearing_workcell.arm import joint_limits, motion_limits
    from bearing_workcell.route_action import RouteArm

    initial = np.zeros(6)
    target = np.array(shift)
    limits = joint_limits()
    speeds, max_acceleration = motion_limits(initial, target, limits)
    arm = SimpleNamespace(position=initial, limits=limits)
    command, duration = RouteArm.planned_move(arm, target)
    assert duration >= BENCH['poll_ms']/1000
    assert np.allclose(command.points[-1].positions, target)
    assert np.allclose(command.points[-1].velocities, 0.)
    if np.any(target):
        assert np.allclose(command.points[0].positions, initial)
        assert np.allclose(command.points[0].velocities, 0.)
    for a, b in zip(command.points, command.points[1:]):
        seconds = ((b.time_from_start.sec-a.time_from_start.sec)
                   + (b.time_from_start.nanosec-a.time_from_start.nanosec)/1e9)
        assert seconds > 0
        delta = np.array(b.positions)-a.positions
        v0, v1 = np.array(a.velocities), np.array(b.velocities)
        # Exact coefficients of the controller's cubic Hermite interpolant.
        c3 = -2*delta + seconds*(v0+v1)
        c2 = 3*delta - seconds*(2*v0+v1)
        edge = np.divide(-c2, 3*c3, out=np.zeros_like(c3), where=np.abs(c3)>1e-12)
        u = np.clip(edge, 0., 1.)
        critical_velocity = (3*c3*u*u+2*c2*u)/seconds + v0
        assert np.all(np.abs([v0, critical_velocity, v1]) <= np.array(speeds)+1e-6)
        acceleration = np.array([2*c2, 6*c3+2*c2])/seconds**2
        assert np.max(np.abs(acceleration)) <= max_acceleration+1e-5


@pytest.mark.parametrize('case', ['wrong_part', 'occupied_destination', 'two_parts_at_stop', 'empty_stop'])
def test_route_rejects_ambiguous_or_occupied_fixture_before_actuation(case):
    from bearing_workcell.pick_action import PickFailure
    from bearing_workcell.route_action import RouteTrial
    from bearing_workcell.trial import TABLE

    request = goal(slot='SLOT_B')
    x, y, z = OFFSETS['conveyor_pick_zone']
    source = np.array([x, y, z+TABLE+part_height('608ZZ')/2])
    bodies = {'ut_608ZZ_1': source}
    if case == 'wrong_part':
        bodies = {'ut_607ZZ_1': source}
    elif case == 'occupied_destination':
        bodies['ut_606ZZ_2'] = destination(request) + [0, 0, TABLE]
    elif case == 'two_parts_at_stop':
        bodies['ut_608ZZ_2'] = source.copy()
    else:
        bodies.clear()
    trial = SimpleNamespace(call=Mock(return_value=SimpleNamespace(model_names=list(bodies))),
                            pos=bodies.__getitem__, move_part=Mock())
    with pytest.raises(PickFailure, match='JIG_GRASP_FAIL'):
        RouteTrial.place_goal(trial, request, Mock())
    trial.move_part.assert_not_called()
