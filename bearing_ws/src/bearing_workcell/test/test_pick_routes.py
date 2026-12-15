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


@pytest.mark.parametrize('part,od_mm,h_mm', [
    ('606ZZ', 17.0, 5.9), ('607ZZ', 18.9, 5.9), ('608ZZ', 21.9, 6.9),
])
def test_gazebo_and_pick_share_the_measured_top_surface(tmp_path, part, od_mm, h_mm):
    root = ET.fromstring('<sdf><world/></sdf>')
    add_bearing(root, part, tmp_path)
    ring = root.find('world/model')
    cylinder = ring.find('link/collision/geometry/cylinder')
    assert float(cylinder.findtext('radius'))*2000 == pytest.approx(od_mm)
    assert float(cylinder.findtext('length'))*1000 == pytest.approx(h_mm)
    centre_z = float(ring.findtext('pose').split()[2]) - OFFSETS['table_height_abs']
    assert centre_z - h_mm/2000 == pytest.approx(OFFSETS['conveyor_pick_zone'][2])
    assert goal(part).pick_z_m == pytest.approx(centre_z + h_mm/2000)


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
    assert_derivatives(command, speeds, max_acceleration)


def assert_derivatives(command, speeds, max_acceleration):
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


@pytest.mark.parametrize('y', [-.011570528149604797, -.011570529080927372])
def test_transfer_nearly_coincident_turn_and_reach_knots(y):
    from bearing_workcell.arm import joint_limits, motion_limits
    from bearing_workcell.kinematics import solve
    from bearing_workcell.route_action import RouteArm

    # Two float32 inspection results inside the stop window used to give
    # only 7 ns or 17 ns between turn acceleration ending and reach starting.
    h = BENCH['handoff']
    x = .1975325495004654
    assert np.linalg.norm([x, y] - np.array(OFFSETS['conveyor_pick_zone'][:2])) < BENCH['pick_tolerance_m']
    start = solve(x, y, h['lift_pose_m'], h['hold_rad'])
    u, v, _ = destination(goal(slot='SLOT_B', idx=5))
    target = solve(u, v, h['pre_place_m'], h['hold_rad'])
    arm = SimpleNamespace(position=start, limits=joint_limits())
    command, duration = RouteArm.planned_transfer(arm, target)
    assert_derivatives(command, *motion_limits(start, target, arm.limits))
    assert command.points[0].positions == pytest.approx(start)
    assert command.points[-1].positions == pytest.approx(target)
    assert command.points[-1].velocities == pytest.approx([0.]*len(target), abs=1e-8)
    assert np.allclose([p.positions[-1] for p in command.points], h['hold_rad'])
    t = [p.time_from_start.sec*10**9 + p.time_from_start.nanosec for p in command.points]
    assert min(np.diff(t)) >= 1_000_000
    assert duration == pytest.approx(t[-1]/1e9)


def test_loaded_transfer_and_descent_respect_interpolated_limits(monkeypatch):
    from pathlib import Path
    from bearing_workcell.arm import joint_limits, motion_limits
    from bearing_workcell.kinematics import solve
    from bearing_workcell.route_action import RouteArm, compact_park
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    from check_route_transfer import interpolate, path, targets

    arm = RouteArm.__new__(RouteArm)
    arm.limits = joint_limits()
    lo, hi = (np.array([float(item[k]) for item in arm.limits]) for k in ('lower', 'upper'))
    h = BENCH['handoff']
    x, y, _ = OFFSETS['conveyor_pick_zone']
    start = solve(x, y, h['lift_pose_m'], h['hold_rad'])
    arm.position = compact_park()
    above = solve(x, y, h['lift_pose_m'], h['open_rad'])
    assert_derivatives(arm.planned_move(above)[0], *motion_limits(arm.position, above, arm.limits))
    for key, target in targets():
        arm.position = start
        command, duration = arm.planned_transfer(target)
        assert_derivatives(command, *motion_limits(start, target, arm.limits))
        if key.startswith('NG_ZONE'):
            continue
        arm.position = target
        slot, idx = key.split('/')
        for part in ('608ZZ', '607ZZ', '606ZZ'):
            gx, gy, gz = destination(goal(part, slot, int(idx)))
            low = gz+h['drop_clearance_m']
            middle = solve(gx, gy, (h['pre_place_m']+low)/2, h['hold_rad'])
            end = solve(gx, gy, low, h['hold_rad'])
            command, _ = arm.planned_descent(middle, end)
            assert_derivatives(command, *motion_limits(target, end, arm.limits))
            q = interpolate(command, 501)
            assert np.all((lo <= q) & (q <= hi))
            assert np.allclose(q[:, -1], h['hold_rad'])
            xyz, _ = path(q)
            assert np.max(np.diff(xyz[:, 2])) <= 1e-8
            gap = (T['pocket_diameter_m']-BENCH['bearings'][part][1])/2
            assert np.max(np.linalg.norm(xyz[:, :2]-[gx, gy], axis=1)) < gap
    for change in (arm.planned_transfer, lambda q: arm.planned_descent(middle, q)):
        with pytest.raises(ValueError, match='closed'):
            change([*end[:-1], h['open_rad']])


def test_clear_park_rechecks_actual_joints_before_accepting_retraction(monkeypatch):
    from bearing_workcell import route_action as route
    from time import monotonic
    trial = route.RouteTrial.__new__(route.RouteTrial)
    pose = route.park_pose('clear')
    trial.park_rad = pose
    trial.arm = SimpleNamespace(estop=False, interrupted=False, deadline=float('inf'),
                                condition=Condition(), position=pose, received=monotonic())
    trial.view_check = Mock()
    trial.require_retracted()
    trial.view_check.assert_called_once_with(pose)
    trial.arm.received = 0.
    with pytest.raises(TimeoutError):
        trial.require_retracted()
    trial.arm.received = monotonic()
    trial.arm.interrupted = True
    with pytest.raises(RuntimeError, match='stop'):
        trial.require_retracted()
    trial.arm.interrupted = False
    trial.view_check.side_effect = RuntimeError('blocked camera')
    with pytest.raises(RuntimeError, match='blocked camera'):
        trial.require_retracted()
    trial.view_check.side_effect = lambda _: setattr(trial.arm, 'position', BENCH['park_rad'])
    with pytest.raises(RuntimeError, match='not clear'):
        trial.require_retracted()
    trial.arm.position = pose
    trial.view_check.side_effect = lambda _: setattr(trial.arm, 'received', 0.)
    with pytest.raises(TimeoutError):
        trial.require_retracted()
    with pytest.raises(ValueError, match='Unknown'):
        route.park_pose('other')


def test_compact_park_requires_verified_empty_simulator(monkeypatch):
    from bearing_workcell import route_action as route
    from bearing_workcell.trial import Trial
    assert route.RouteTrial.park_rad == Trial.park_rad == BENCH['park_rad']
    trial = Mock(guarded=False, planner=None)
    monkeypatch.setattr(route, 'local_only', lambda: None)
    with pytest.raises(RuntimeError, match='before'):
        route.RouteTrial.prepare_compact_park(trial)
    trial.guarded = True
    trial.call.return_value.model_names = ['ut_608ZZ_0']
    with pytest.raises(RuntimeError, match='empty'):
        route.RouteTrial.prepare_compact_park(trial)
    trial.arm.move.assert_not_called()
    monkeypatch.setitem(route.CFG['system'], 'mode', 'real')
    with pytest.raises(ValueError, match='simulator'):
        route.compact_park()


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
