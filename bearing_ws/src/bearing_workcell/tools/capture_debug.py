"""Read ROS-TOP-04 over the simulation USB profile. Never request an inspection."""
import argparse
import os
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from bearing_workcell.evidence import new_run
from bearing_workcell.hil import usb_environment
from bearing_workcell.settings import CFG, local_only, resolution


def save_frame(folder, msg):
    stamp = msg.header.stamp
    ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    blob = bytes(msg.data)
    if (msg.header.frame_id != 'camera_d435i_optical_frame' or ns < 0
            or msg.format != 'jpeg' or not blob.startswith(b'\xff\xd8')):
        raise ValueError('Unexpected debug frame')
    pixels = cv2.imdecode(np.frombuffer(blob, np.uint8), cv2.IMREAD_COLOR)
    if pixels is None or pixels.shape[:2][::-1] not in (resolution(True), resolution(False)):
        raise ValueError('Unexpected debug image size')
    path = folder / f'{ns}.jpg'
    with path.open('xb') as stream:
        stream.write(blob)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--count', type=int, default=1, help='Number of future inspection frames')
    parser.add_argument('--seconds', type=float, default=60, help='Overall observation window')
    args = parser.parse_args()
    local_only()
    if (CFG['system']['mode'] != 'sim' or not Path('bearing_ws/src/bearing_workcell').is_dir()
            or args.count < 1 or not 0 < args.seconds < float('inf')):
        parser.error('Use the project root, simulation and a positive count and duration')
    os.environ.update(usb_environment('pc'))
    folder = new_run(Path.cwd(), 'debug')
    rclpy.init()
    node = rclpy.create_node('part_a_debug_observer')
    topic = '/workcell/vision/debug_image'
    received = 0

    def receive(msg):
        nonlocal received
        sources = node.get_publishers_info_by_topic(topic)
        if len(sources) != 1 or sources[0].node_name != 'jetson_sim_vision':
            raise RuntimeError('Expected one Jetson simulation debug publisher')
        path = save_frame(folder, msg)
        received += 1
        print(received, path, flush=True)

    try:
        node.create_subscription(CompressedImage, topic, receive, qos_profile_sensor_data)
        end = monotonic() + args.seconds
        while rclpy.ok() and received < args.count:
            remaining = end - monotonic()
            if remaining <= 0:
                raise TimeoutError(f'Observed {received}/{args.count} frames in {folder}')
            rclpy.spin_once(node, timeout_sec=min(remaining, .5))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
