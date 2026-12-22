"""Pass the measured SO-101 joints from the Jetson's USB link on to the Wi-Fi laptop.

The laptop cannot reach the Jetson, but both reach the central Pi. Run this one file there:
    python3 joint_relay.py
    python3 joint_relay.py --udp 192.168.55.100:5101     # ticks from part B's arm program instead
It needs only ROS 2, sends nothing to the arm and keeps the encoder time stamps.
"""
import argparse
import json
from math import pi
import socket

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

SOURCE, RELAY, NODE = '/so101/joint_states', '/twin/so101_joint_states', 'so101_joint_relay'
SOURCES = ('bearing_ik_cell', 'bearing_field_vision')
JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
JETSON = '192.168.55.1'
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)    # a late pose is useless


def start(node):
    out = node.create_publisher(JointState, RELAY, LATEST)
    count = dict(passed=0, refused=0)

    def receive(msg):
        # Two programs reporting the same arm would make the picture jump between them.
        names = [p.node_name for p in node.get_publishers_info_by_topic(SOURCE)]
        ok = len(names) == 1 and names[0] in SOURCES
        count['passed' if ok else 'refused'] += 1
        if ok:
            out.publish(msg)

    def report():
        node.get_logger().info(f"last 10 s: {count['passed']} passed, {count['refused']} refused")
        count.update(passed=0, refused=0)
    node.create_subscription(JointState, SOURCE, receive, LATEST)
    node.create_timer(10., report)
    return count


def ticks(data):
    """Six servo ticks to radians, or None. The laptop view applies the joint limits."""
    try:
        row = json.loads(data)
    except ValueError:
        return None
    if type(row) is not list or len(row) != 6 or not all(type(t) is int and 0 <= t < 4096 for t in row):
        return None
    return [(t-2048)*2*pi/4096 for t in row]


def start_udp(node, sock, sender=JETSON):
    """Publish ticks as they arrive, stamped here because the Jetson clock is not kept in step."""
    sock.setblocking(False)
    out = node.create_publisher(JointState, RELAY, LATEST)
    count = dict(passed=0, refused=0)

    def poll():
        newest = None
        for _ in range(32):
            try:
                data, peer = sock.recvfrom(256)
            except BlockingIOError:
                break
            angles = ticks(data) if peer[0] == sender else None
            count['passed' if angles else 'refused'] += 1
            newest = angles or newest
        if newest:
            msg = JointState(name=list(JOINTS), position=newest)
            msg.header.frame_id = 'so101_base_link'
            msg.header.stamp = node.get_clock().now().to_msg()
            out.publish(msg)

    def report():
        node.get_logger().info(f"last 10 s: {count['passed']} passed, {count['refused']} refused")
        count.update(passed=0, refused=0)
    node.create_timer(.02, poll)
    node.create_timer(10., report)
    return count


def address(text):
    host, _, port = text.rpartition(':')
    if not host or not port.isdecimal() or not 1024 <= int(port) <= 65535:
        raise argparse.ArgumentTypeError('Expected ADDRESS:PORT')
    return host, int(port)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--udp', type=address, metavar='ADDRESS:PORT', help='Take ticks from the Jetson over UDP')
    args = parser.parse_args(argv)
    sock = None
    if args.udp:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(args.udp)
    rclpy.init(args=[])
    node = rclpy.create_node(NODE)
    start_udp(node, sock) if sock else start(node)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
