"""Show the Jetson's inspection result and its saved photo on the laptop dashboard. Nothing is judged here.

    scripts/field_view inspect --socket ~/.ssh/ctl-jetson2 --out /run/user/1000/top-focus.X/d435.jpg

The result is part B's `inspect` packet, passed on by telemetry.py. The photo it names is read once over the
operator's SSH connection. No camera is opened.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
from threading import Thread
import time

import cv2
import numpy as np

FOLDER = '/home/ssafy/so101_staging/20261222'


def fetch(socket_path, folder, name, ts):
    """The photo of this result, or None when it is missing or was saved at another time."""
    if type(name) is not str or not re.fullmatch(r'[A-Za-z0-9_-]+\.jpg', name):
        return None
    cmd = ['ssh', '-S', str(socket_path), '-o', 'BatchMode=yes', '-o', 'ProxyCommand=false', 'jetson-wifi',
           f'stat -c %Y {folder}/{name} && cat {folder}/{name}']
    try:
        saved, _, data = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=8,
                                        check=True).stdout.partition(b'\n')
    except (OSError, subprocess.SubprocessError):
        return None
    if type(ts) in (int, float) and abs(ts-int(saved)) > 10:        # both on the Jetson clock
        return None
    return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR) if data else None


def number(row, key):
    value = row.get(key)
    return f'{value:.2f}' if type(value) in (int, float) else '-'


def draw(image, row, age):
    out = np.zeros((720, 1280, 3), np.uint8) if image is None else cv2.resize(image, (1280, 720))
    if image is None:
        cv2.putText(out, 'no photo for this result', (400, 340), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (170, 170, 170), 2, cv2.LINE_AA)
    verdict = str(row.get('verdict', '-'))[:12]
    color = {'OK': (90, 220, 60), 'NG': (60, 60, 240)}.get(verdict, (200, 200, 200))
    cv2.rectangle(out, (0, 610), (1280, 720), (24, 17, 12), -1)
    cv2.putText(out, f"{str(row.get('part_type', '-'))[:16]}  {verdict}", (24, 660), cv2.FONT_HERSHEY_SIMPLEX, 1.3, color, 3, cv2.LINE_AA)
    cv2.putText(out, f"OD {number(row, 'od_mm')} mm   defect {number(row, 'p_defect')}   glare {number(row, 'glare')}"
                f"   fail {str(row.get('fail_code', '-'))[:20]}", (24, 702), cv2.FONT_HERSHEY_SIMPLEX, .8, (225, 225, 225), 2, cv2.LINE_AA)
    when = f'{age} s ago' if age < 120 else f'{age//60} min ago'
    cv2.putText(out, 'Jetson, '+when, (960, 660), cv2.FONT_HERSHEY_SIMPLEX, .8, (225, 225, 225), 2, cv2.LINE_AA)
    return out


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from std_msgs.msg import String
    from .telemetry import QUEUE, TOPIC, packet
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--socket', type=Path, required=True, help='Shared SSH connection opened by the operator')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--folder', default=FOLDER, help='Where the Jetson saves the photo')
    args = parser.parse_args()
    if not re.fullmatch(r'/[A-Za-z0-9_/.-]+', args.folder):
        parser.error('Expected a plain absolute folder')
    shown = {}

    def write():
        while True:
            time.sleep(.5)              # the dashboard blanks a picture older than 1.6 s
            if shown:
                image, row, at = shown['now']
                part = args.out.with_name('.'+args.out.name+'.part')
                part.write_bytes(cv2.imencode('.jpg', draw(image, row, int(time.monotonic()-at)))[1].tobytes())
                part.replace(args.out)

    def receive(msg):
        row = packet(msg.data)
        if row and row['type'] == 'inspect':
            at = time.monotonic()
            image = fetch(args.socket, args.folder, row.get('img'), row.get('ts'))
            shown['now'] = image, row, at
            print('photo' if image is not None else 'NO PHOTO', row, flush=True)
    Thread(target=write, daemon=True).start()
    rclpy.init(args=[])
    node = rclpy.create_node('inspection_view', enable_rosout=False, start_parameter_services=False)
    node.create_subscription(String, TOPIC, receive, QUEUE)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
