"""Relay on this computer only. The Wi-Fi and USB links are not tested here."""
import importlib.util
from pathlib import Path
import socket
from time import monotonic, time_ns
from uuid import uuid4

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState

from bearing_workcell import field_twin as twin
from bearing_workcell import joint_relay as R
from bearing_workcell.settings import ARM

PARK = [-1.626, -1.807, 1.537, 1.085, -.083, .218]     # folded, as measured in ticks


@pytest.fixture
def graph(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    tag = '/test_'+uuid4().hex
    monkeypatch.setattr(R, 'SOURCE', tag+R.SOURCE)
    monkeypatch.setattr(R, 'RELAY', tag+R.RELAY)
    context = rclpy.Context()
    rclpy.init(context=context)
    nodes = {n: rclpy.create_node(n, context=context) for n in ('bearing_ik_cell', R.NODE, 'laptop', 'other')}
    pool = SingleThreadedExecutor(context=context)
    for n in nodes.values():
        pool.add_node(n)
    yield nodes, pool
    pool.shutdown()
    for n in nodes.values():
        n.destroy_node()
    rclpy.shutdown(context=context)


def sample():
    msg = JointState(name=list(ARM), position=PARK)
    msg.header.frame_id = twin.FRAME
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time_ns(), 10**9)
    return msg


def until(pool, done, step=lambda: None, limit=5.):
    end = monotonic()+limit
    while not done() and monotonic() < end:
        step()
        pool.spin_once(timeout_sec=.02)
    return done()


def test_same_sample_reaches_the_twin_and_a_second_source_is_refused(graph):
    nodes, pool = graph
    count, seen, sent = R.start(nodes[R.NODE]), [], []
    source = nodes['bearing_ik_cell'].create_publisher(JointState, R.SOURCE, 1)
    nodes['laptop'].create_subscription(JointState, R.RELAY, seen.append, R.LATEST)

    def send():
        sent.append(sample())
        source.publish(sent[-1])
    assert until(pool, lambda: len(seen) >= 3, send)
    assert all(m in sent for m in seen)                 # values and encoder time unchanged
    view = twin.Observations()
    view.joints(seen[-1])
    assert view.snapshot()['arm'] == pytest.approx(PARK)    # the folded pose stays visible
    nodes['other'].create_publisher(JointState, R.SOURCE, 1)
    assert until(pool, lambda: nodes[R.NODE].count_publishers(R.SOURCE) == 2)
    passed = count['passed']
    assert until(pool, lambda: count['refused'] >= 2, send)
    assert count['passed'] <= passed+1


HANDOFF = Path(__file__).parents[1]/'field_handoff/20261222/so101_pose/so101_pose_out.py'


@pytest.fixture
def pose_out():
    spec = importlib.util.spec_from_file_location('so101_pose_out', HANDOFF)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_ticks_read_by_the_team_program_reach_the_twin(graph, pose_out):
    nodes, pool = graph
    folded, seen = [946, 850, 3074, 2856, 1984, 2266], []      # read from the arm on 2026-12-22
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1', 0))
        count = R.start_udp(nodes[R.NODE], sock, sender='127.0.0.1')
        nodes['laptop'].create_subscription(JointState, R.RELAY, seen.append, R.LATEST)
        out = pose_out.PoseOut(sock.getsockname())

        def read_all():
            for sid, tick in enumerate(folded, 1):
                out.add(sid, tick)
        assert until(pool, lambda: seen, read_all)
        view = twin.Observations()
        view.joints(seen[-1])
        assert view.snapshot()['arm'] == pytest.approx([(t-2048)*3.141592653589793/2048 for t in folded])
        assert count['passed'] and not count['refused']


def test_incomplete_reads_and_errors_never_disturb_the_arm(pose_out):
    sent = []

    class Sock:
        def sendto(self, data, address):
            sent.append(data)
            raise BlockingIOError
    out = pose_out.PoseOut()
    out.sock = Sock()
    for sid, tick in ((1, 1), (2, 2), (3, None), (4, 4), (5, 5), (6, 6)):
        out.add(sid, tick)
    assert not sent
    out.add(3, 3)
    assert sent == [b'[1, 2, 3, 4, 5, 6]']


@pytest.mark.parametrize('data', [b'', b'{}', b'[1,2,3]', b'[1,2,3,4,5,4096]', b'[1,2,3,4,5,true]', b'\xff'])
def test_bad_ticks_are_refused(data):
    assert R.ticks(data) is None
