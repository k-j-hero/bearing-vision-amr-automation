"""Read-only ROS camera, arm and log recorder. No servo client, publisher or serial I/O."""
import argparse
from collections import deque
from pathlib import Path
import threading
import time

import cv2
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import Log
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from .camera import Camera
from .evidence import dump, metadata, new_run
from .hil import spinning
from .report import render
from .settings import STATES, timeout


def level_value(value):
    # Humble exposes Log constants as byte strings and the received level as int.
    return int.from_bytes(value, 'little') if isinstance(value, bytes) else int(value)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['sim', 'real'], required=True)
    parser.add_argument('--raw', action='store_true', help='1280x720 raw RGB instead of HIL JPEG')
    parser.add_argument('--after', type=float, help='manual timer for a smoke test')
    parser.add_argument('--run-id', default='dev_test')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if args.after is not None and not 0 <= args.after <= 3600:
        parser.error('Choose 0..3600 seconds')
    if not Path('bearing_ws/src/bearing_workcell').is_dir():
        parser.error('Run from the project root')
    rclpy.init()
    n = rclpy.create_node('part_a_watch', enable_rosout=False)
    camera = Camera(n, compressed=not args.raw)
    timeline, images = deque(maxlen=800), deque(maxlen=80)
    triggered = threading.Event()
    start = time.monotonic()

    def event(kind, **fields):
        timeline.append(dict(t_ms=round((time.monotonic()-start)*1000), kind=kind, **fields))

    def mark(reason):
        if not triggered.is_set():
            event('trigger', reason=reason)
            triggered.set()

    def log(msg):
        level = level_value(msg.level)
        if level >= level_value(Log.WARN):
            event('log', node=msg.name, level=level, line=msg.msg[:800])
            if level >= level_value(Log.ERROR) and any(key in msg.name for key in ['part_a', 'so101', 'workcell']):
                mark('ROS error')

    def joints(msg):
        event('joints', names=list(msg.name), positions_rad=list(msg.position),
              stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec)

    n.create_subscription(Log, '/rosout', log, qos_profile_sensor_data)
    n.create_subscription(JointState, STATES, joints, qos_profile_sensor_data)
    n.create_subscription(Bool, '/cell/emergency_stop',
                          lambda msg: mark('emergency_stop') if msg.data else None, qos_profile_sensor_data)
    def manual():
        try:
            input('실패한 순간 Enter를 누르세요. 로봇 정지는 별도로 하세요.\n')
            mark('manual')
        except EOFError:
            return
    if args.after is None:
        threading.Thread(target=manual, daemon=True).start()
    try:
        with spinning(n):
            stop = None
            last = 0.
            while rclpy.ok():
                now = time.monotonic()
                if args.after is not None and now-start >= args.after:
                    mark('timer')
                if triggered.is_set() and stop is None:
                    stop = now+2.
                if stop is not None and now >= stop:
                    break
                try:
                    pair = camera.pair(fresh=True)
                    if time.monotonic()-last < .09:
                        continue
                    last = time.monotonic()
                    image, info = pair
                    if args.raw:
                        bgr = camera.decode(pair, last+timeout('camera_frame'))[0]
                        ok, data = cv2.imencode('.png', bgr)
                        if not ok:
                            raise ValueError('PNG encode failed')
                        data = data.tobytes()
                    else:
                        data = bytes(image.data)
                    images.append((round((last-start)*1000), metadata(info), data))
                except (TimeoutError, ValueError, cv2.error) as exc:
                    event('camera', error=str(exc))
                    if now-start > timeout('inspect_service'):
                        mark('camera')
        folder = new_run(Path.cwd(), 'incident')
        files = []
        for t, info, data in images:
            name = str(t)+('.png' if args.raw else '.jpg')
            (folder/name).write_bytes(data)
            files.append(dict(t_ms=t, file=name, camera=info))
        dump(folder/'incident.json', dict(mode=args.mode, run_id=args.run_id,
                                         frames=files, timeline=list(timeline)))
        render([folder], folder/'report.html')
        print(folder, len(files), 'frames')
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
