"""Pass part B's UDP JSON on to the displays as one ROS topic. Runs on the display laptop, sends nothing back.

    scripts/field_view listen 192.168.110.111:5102 [record.jsonl]

Packets: {"type": "inspect|so101|dobot|conveyor|tb3", "ts": ..., ...}, up to 2 KB, from the addresses below.
Part B's relay on the central Pi forwards most of them. Displays go by arrival time, because the Jetson clock is hours off.
"""
import json
import socket
import sys
from time import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile
from std_msgs.msg import String

NODE, TOPIC = 'bearing_telemetry', '/twin/telemetry'
TYPES = ('inspect', 'so101', 'dobot', 'conveyor', 'tb3')
SENDERS = {'192.168.55.1': 'Jetson', '192.168.110.141': 'conveyor', '192.168.110.172': 'TB3',
           '192.168.110.105': 'part B laptop', '192.168.110.135': 'central', '192.168.55.100': 'central',
           '127.0.0.1': 'central'}
QUEUE = QoSProfile(depth=50)        # reliable: a verdict comes only once


def packet(data):
    """The JSON object, or None. Values are checked where they are drawn."""
    try:
        row = json.loads(data)
    except (ValueError, RecursionError):
        return None
    return row if type(row) is dict and row.get('type') in TYPES else None


def start(node, sock, senders=SENDERS, record=None):
    sock.setblocking(False)
    out = node.create_publisher(String, TOPIC, QUEUE)
    count, shown = {}, set()

    def poll():
        for _ in range(64):
            try:
                data, peer = sock.recvfrom(2049)
            except BlockingIOError:
                return
            row = packet(data) if peer[0] in senders and len(data) <= 2048 else None
            key = row['type'] if row else f'refused from {peer[0]}'
            if key in count or len(count) < 20:
                count[key] = count.get(key, 0)+1
            if row:
                if row['type'] not in shown:
                    shown.add(row['type'])
                    node.get_logger().info(f'first from {peer[0]}: {json.dumps(row)[:300]}')
                out.publish(String(data=json.dumps(row)))
                if record:
                    print(json.dumps([time(), peer[0], row]), file=record, flush=True)

    def report():
        node.get_logger().info(f'last 10 s: {count or "nothing"}')
        count.clear()
    node.create_timer(.02, poll)
    node.create_timer(10., report)


def main():
    host, _, port = sys.argv[1].rpartition(':')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((host, int(port)))
        rclpy.init(args=[])
        node = rclpy.create_node(NODE)
        start(node, sock, record=open(sys.argv[2], 'a') if len(sys.argv) > 2 else None)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
