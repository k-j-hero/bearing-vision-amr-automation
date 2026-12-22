"""Pass the measured SO-101 joints from the Jetson's USB link on to the Wi-Fi laptop.

The laptop cannot reach the Jetson, but both reach the central Pi. Run this one file there:
    python3 joint_relay.py
It needs only ROS 2, sends nothing to the arm and keeps the encoder time stamps.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

SOURCE, RELAY, NODE = '/so101/joint_states', '/twin/so101_joint_states', 'so101_joint_relay'
SOURCES = ('bearing_ik_cell', 'bearing_field_vision')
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


def main():
    rclpy.init()
    node = rclpy.create_node(NODE)
    start(node)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
