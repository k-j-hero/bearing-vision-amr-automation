"""Local observations, a private ROS topic and loopback UDP. No device or motor control."""
from datetime import datetime, timezone
import json
import socket
from time import monotonic, time_ns
from types import SimpleNamespace
from uuid import uuid4
import xml.etree.ElementTree as ET

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from bearing_workcell import field_twin as twin, twin_belt, twin_view as view


def sample(stamp, frame=twin.FRAME):
    msg = JointState(name=list(twin.ARM[::-1]), position=twin.BENCH['park_rad'][::-1])
    msg.header.frame_id = frame
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    return msg


def master(stamp, **values):
    slot = dict(count=3, capacity=6, fsm='LOADING')
    state = dict(mode='real', cell_state='PICK', amr_state='DOCKED', estop_latched=False,
                 slots={key: slot for key in twin.SLOTS},
                 timestamp=datetime.fromtimestamp(stamp/1e9, timezone.utc).isoformat())
    return String(data=json.dumps(dict(state, **values)))


def test_joint_source_does_not_republish_a_stale_measurement(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.delenv('CYCLONEDDS_URI', raising=False)
    monkeypatch.setattr(twin, 'STATES', '/test_'+uuid4().hex+'/joint_states')
    context = Context()
    context.init(args=[])
    executor = SingleThreadedExecutor(context=context)
    node = rclpy.create_node('test_twin_'+uuid4().hex, context=context)
    executor.add_node(node)
    seen = []
    arm = SimpleNamespace(latest_sample=None)
    try:
        node.create_subscription(JointState, twin.STATES, seen.append, 1)
        with twin.joint_stream(node, arm):
            end = monotonic()+twin.timeout('inspect_service')
            while node.count_publishers(twin.STATES) != 1 and monotonic() < end:
                executor.spin_once(timeout_sec=.01)
            arm.latest_sample = (time_ns(), tuple(twin.BENCH['park_rad']))
            while not seen and monotonic() < end:
                executor.spin_once(timeout_sec=.01)
            until = monotonic()+3*twin.PERIOD
            while monotonic() < until:
                executor.spin_once(timeout_sec=.01)
        assert len(seen) == 1 and seen[0].header.frame_id == twin.FRAME
        msg = seen[0]
        assert msg.header.stamp.sec*10**9+msg.header.stamp.nanosec == arm.latest_sample[0]
        assert list(msg.position) == twin.BENCH['park_rad']
    finally:
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()


def test_joints_reorder_expire_and_drop_replays(monkeypatch):
    now = time_ns()
    monkeypatch.setattr(twin, 'time_ns', lambda: now)
    clock = [0.]
    monkeypatch.setattr(twin, 'monotonic', lambda: clock[0])
    state = twin.Observations()
    for msg in (sample(now, 'world'), sample(now-10**10), sample(now+10**9)):
        state.joints(msg)
    assert not state.snapshot()
    state.joints(sample(now))
    assert state.snapshot()['arm'] == twin.BENCH['park_rad']
    clock[0] += twin.timeout('camera_frame')
    state.joints(sample(now))
    assert not state.snapshot()


@pytest.mark.parametrize('reason', ['duplicate', 'nonfinite', 'travel', 'length'])
def test_invalid_joints_are_hidden(reason):
    state = twin.Observations()
    msg = sample(time_ns())
    if reason == 'duplicate':
        msg.name[0] = msg.name[1]
    elif reason == 'length':
        msg.position.pop()
    else:
        msg.position[0] = float('nan') if reason == 'nonfinite' else 9.
    state.joints(msg)
    assert not state.snapshot()


@pytest.mark.parametrize('changes', [dict(mode='sim'), dict(estop_latched=0), dict(slots={}),
                                     dict(amr_state=None), dict(timestamp='bad')])
def test_cell_only_for_current_real_master(changes):
    state = twin.Observations()
    state.cell(master(time_ns(), **changes))
    assert not state.snapshot()
    state.cell(master(time_ns(), estop_latched=True))
    cell = state.snapshot()['cell']
    assert cell[:3] == ['PICK', 'DOCKED', True]
    assert cell[3:] == [['LOADING', 3]]*2


def test_conveyor_never_calls_modbus_and_only_accepts_its_peer(monkeypatch):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
        receiver.bind(('127.0.0.1', 0))
        receiver.settimeout(twin.timeout('modbus_io'))
        registers = SimpleNamespace(state=2)
        with twin_belt.belt_stream(registers, '127.0.0.1:'+str(receiver.getsockname()[1])):
            data, peer = receiver.recvfrom(64)
        state = twin.Observations()
        monkeypatch.setitem(twin.NET, 'conveyor_modbus_host', peer[0])
        state.belt(data[:-1], peer[0])
        state.belt(data, 'wrong-source')
        assert not state.snapshot()
        state.belt(data, peer[0])
        assert state.snapshot() == {'belt': 'FAULT'}


@pytest.mark.parametrize('addr', ['0.0.0.0:5020', 'localhost:5040', '127.0.0.1:0',
                                  '192.168.0.1:66000', '224.1.1.1:5000', '10.0.0.1:80'])
def test_reject_bad_belt_target(addr):
    with pytest.raises(ValueError):
        twin_belt.endpoint(addr)


def test_private_viewer_environment(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '90')
    monkeypatch.setenv('CYCLONEDDS_URI', 'OT')
    monkeypatch.setenv('GAZEBO_MASTER_URI', 'shared')
    for domain in (twin.NET['ros_domain_id'], 90, 102, -1):
        with pytest.raises(ValueError):
            twin.viewer_env(domain)
    env = twin.viewer_env(92)
    assert env['ROS_LOCALHOST_ONLY'] == '1' and env['ROS_DOMAIN_ID'] == '92'
    assert 'CYCLONEDDS_URI' not in env and 'GAZEBO_MASTER_URI' not in env


def test_world_has_only_visualization_plugins(tmp_path):
    data = ET.fromstring(view.scene(tmp_path, .25, '/temporary_test'))
    assert {e.get('filename') for e in data.iter('plugin')} == {
        'libgazebo_ros_joint_pose_trajectory.so', 'libgazebo_ros_joint_state_publisher.so',
        'libgazebo_ros_state.so'}
    assert all(p.findtext('ros/namespace').startswith('/temporary_test') for p in data.iter('plugin'))
    assert not data.findall('.//sensor') and not data.findall('.//collision')
    mount = data.find(".//joint[@name='table_mount']")
    x, y, z, _, _, yaw = map(float, mount.findtext('pose').split())
    bx, by, bz = twin.OFFSETS['so101_base']
    assert (x, y, z, yaw) == pytest.approx((bx, by, twin.OFFSETS['table_height_abs']+bz, .25))


def test_expiry_blanks_arm_and_lights():
    assert view.display({}) == [0.] * len(view.JOINTS)
    for index, name in enumerate(twin_belt.STATES):
        pose = view.display(view.demo_state(index))
        values = dict(zip(view.JOINTS, pose, strict=True))
        assert values['table_mount'] == 1. and values[name.lower()] == view.LIFT
        assert values['estop'] == view.LIFT * (index == 2)
        assert values['count_a'] == view.LIFT * index


def test_survey_must_match_offsets(tmp_path):
    path = tmp_path/'survey.json'
    row = dict(base_yaw_rad=.3, workspace_offsets_m=dict(twin.OFFSETS))
    path.write_text(json.dumps(row))
    assert twin.base_yaw(path) == .3
    row['workspace_offsets_m']['conveyor_pick_zone'] = [0, 0, 0]
    path.write_text(json.dumps(row))
    with pytest.raises(ValueError, match='offsets'):
        twin.base_yaw(path)


def test_host_can_supply_idle_sample():
    changes, sent, calls = [], [], []
    arm = SimpleNamespace(latest_sample=None)
    node = SimpleNamespace(
        create_publisher=lambda *_: SimpleNamespace(publish=sent.append),
        create_timer=lambda _, fn, **kw: calls.append(fn),
        destroy_publisher=lambda _p: None, destroy_timer=lambda _t: None)

    def idle():
        if not changes:
            arm.latest_sample = (time_ns(), tuple(twin.BENCH['park_rad']))
        changes.append(True)

    with twin.joint_stream(node, arm, idle_read=idle):
        calls[0]()
        assert len(sent) == 1
        calls[0]()  # No second sample while the host is busy.
    assert len(changes) == 2 and len(sent) == 1


def test_docking_observation_is_relative_and_expires(monkeypatch):
    from geometry_msgs.msg import PoseStamped
    from math import cos, sin

    msg = PoseStamped()
    msg.header.frame_id = 'base_link'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time_ns(), 10**9)
    msg.pose.position.x, msg.pose.position.y = .012, -.003
    msg.pose.orientation.w, msg.pose.orientation.z = cos(.5), sin(.5)
    state = twin.Observations()
    clock = [0.]
    monkeypatch.setattr(twin, 'monotonic', lambda: clock[0])
    state.marker(msg)
    assert state.snapshot()['marker'] == pytest.approx([12., -3., 57.2957795])
    assert view.display(state.snapshot())[-1] == view.LIFT
    clock[0] += twin.timeout('camera_frame')
    assert not state.snapshot()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time_ns(), 10**9)
    state.marker(msg)
    assert not state.snapshot()


def moved(objects, now, **state):
    cell = [state.pop('phase'), 'X', False, [state.pop('a'), state.pop('count')], ['READY_EMPTY', 0]]
    return objects.update(dict(state, cell=cell), now)


def test_part_follows_the_jaws_and_stays_where_released():
    from bearing_workcell import kinematics, twin_cell
    objects = twin_cell.Objects(twin.BENCH['base_yaw_rad'])
    px, py, pz = twin.OFFSETS['conveyor_pick_zone']
    pick, place = kinematics.solve(px, py, pz+.004, .4), kinematics.solve(.08, .122, .015, .05)
    row = dict(a='LOADING', count=0)
    assert moved(objects, 0., phase='INSPECT', arm=pick, **row)['part_live'][:2] == (px, py)
    moved(objects, 1., phase='PICK', arm=pick, **row)
    moved(objects, 2., phase='PICK', arm=[*pick[:5], .05], **row)
    seat = moved(objects, 3., phase='PLACE_OK', arm=place, **row)['part_live']
    assert seat[:2] == pytest.approx((.08, .122), abs=.001)
    moved(objects, 4., phase='PLACE_OK', arm=[*place[:5], .4], **row)
    assert moved(objects, 5., phase='PLACE_OK', arm=pick, **row)['part_live'][:2] == pytest.approx(seat[:2], abs=.002)
    after = moved(objects, 6., phase='IDLE', arm=pick, a='LOADING', count=1)
    assert after['part_live'] == twin_cell.HIDDEN and after['part_a1'][2] > 0 > after['part_a2'][2]


def test_tray_rides_the_cup_then_the_amr():
    from bearing_workcell import twin_cell
    objects = twin_cell.Objects(twin.BENCH['base_yaw_rad'])
    ax, ay, _ = twin.OFFSETS['slot_a_origin']
    base = twin_cell.docked_base()
    on = twin_cell.dobot_solve(ax, ay, .204)
    moved(objects, 0., phase='IDLE', a='HANDOVER_LOCKED', count=6, dobot=on, suction=False, tb3=base)
    moved(objects, 1., phase='IDLE', a='HANDOVER_LOCKED', count=6, dobot=on, suction=True, tb3=base)
    up = twin_cell.dobot_solve(-.18, .41, .30)
    tray = moved(objects, 2., phase='IDLE', a='HANDOVER_LOCKED', count=6, dobot=up, suction=True, tb3=base)['tray_a']
    assert tray[:3] == pytest.approx((-.18, .41, .276))
    away = (base[0]-1., base[1], 0.)
    tray = moved(objects, 3., phase='IDLE', a='ON_AMR', count=6, dobot=up, suction=False, tb3=away)['tray_a']
    assert tray[:2] == pytest.approx((-1.18, .41))


def test_odometry_is_hidden_until_the_dock_marker_anchors_it():
    from bearing_workcell import twin_cell
    track = twin_cell.Odometry()
    assert track.base([5., 5., 1.], None) is None
    at = track.base([5., 5., 1.], [0., 0., 0.])
    assert at == pytest.approx(twin_cell.docked_base())
    from math import cos, sin
    back = track.base([5-.3*cos(1.), 5-.3*sin(1.), 1.], None)
    assert back == pytest.approx((at[0]-.3, at[1], 0.))
