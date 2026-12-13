"""One BGR + CameraInfo interface for ROS RGB, JPEG, PNG and the mock source."""
from threading import Condition
from time import monotonic

import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .settings import VISION, resolution, timeout


def hil_encoding(frame, info):
    """Allow only the two measured HIL profiles. Check the bitstream as well as its ROS label."""
    if (frame.header != info.header or info.header.frame_id != 'camera_d435i_optical_frame'
            or min(info.k[0], info.k[4]) <= 0):
        raise ValueError('HIL expects a synchronized frame and camera intrinsics')
    size = (info.width, info.height)
    prefix = bytes(frame.data[:8])
    if size == resolution(True) and 'jpeg' in frame.format.lower() and prefix.startswith(b'\xff\xd8'):
        return 'jpeg'
    if size == resolution(False) and 'png' in frame.format.lower() and prefix == b'\x89PNG\r\n\x1a\n':
        return 'png'
    raise ValueError(f'Unexpected simulated HIL frame: {size}, {frame.format}')


class Camera:
    def __init__(self, node, compressed=False, *, native_png=False):
        if native_png and not compressed:
            raise ValueError("Native PNG requires the compressed image topic")
        self.native_png = native_png
        self.size = resolution(compressed and not native_png)
        self.condition = Condition()
        self.pending = {}
        self.latest = None
        # A capture clock reset starts a new session. Restart this subscriber
        # with the source to accept low stamps again without accepting replays.
        self.latest_stamp = None
        self.received = 0
        self.timeout = timeout('camera_frame')
        topic = '/camera/color/image_raw'
        if compressed:
            topic += '/compressed'
        node.create_subscription(CompressedImage if compressed else Image, topic,
                                 self.receive, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, '/camera/color/camera_info',
                                 self.receive, qos_profile_sensor_data)

    def receive(self, msg):
        stamp = msg.header.stamp
        key = (stamp.sec, stamp.nanosec, msg.header.frame_id)
        now = monotonic()
        with self.condition:
            capture_stamp = key[:2]
            if self.latest_stamp is not None and capture_stamp <= self.latest_stamp:
                self.pending.pop(key, None)
                return
            # Bound memory even if only the video or only CameraInfo arrives.
            if key not in self.pending and len(self.pending) >= 5:
                self.pending.pop(next(iter(self.pending)))
            pair = self.pending.setdefault(key, {'first': now})
            pair['info' if isinstance(msg, CameraInfo) else 'image'] = msg
            if 'image' in pair and 'info' in pair:
                self.latest = self.pending.pop(key)
                self.latest_stamp = capture_stamp
                self.received += 1
                self.condition.notify_all()

    def pair(self, fresh=False, *, deadline=None, since=None):
        """For a retry, accept a pair begun after the first decode during inference."""
        started = monotonic()
        if since is not None and (not fresh or deadline is None or not 0 <= since <= started):
            raise ValueError('Expected an in-request capture boundary')
        boundary = started if since is None else since
        limit = started + self.timeout
        deadline = limit if deadline is None else min(deadline, limit)
        with self.condition:
            first = self.received + int(fresh and since is None)
            while (self.latest is None or self.received < first or
                   (fresh and self.latest['first'] < boundary) or
                   monotonic() - self.latest['first'] > self.timeout):
                remaining = deadline - monotonic()
                if remaining <= 0:
                    raise TimeoutError('COM_TIMEOUT')
                self.condition.wait(remaining)
            if monotonic() >= deadline:
                raise TimeoutError('COM_TIMEOUT')
            image, info = self.latest['image'], self.latest['info']
        return image, info

    def read(self, fresh=False):
        deadline = monotonic() + self.timeout
        return self.decode(self.pair(fresh), deadline)

    def decode(self, pair, deadline):
        image, info = pair
        if (info.width, info.height) != self.size or info.k[0] <= 0 or info.k[4] <= 0:
            raise ValueError('Invalid CameraInfo for selected profile')
        data = np.frombuffer(image.data, dtype=np.uint8)
        if isinstance(image, CompressedImage):
            if self.native_png and hil_encoding(image, info) != 'png':
                raise ValueError('Native HIL inspection requires lossless PNG')
            bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
        else:
            if image.encoding not in (VISION['image_encoding'], 'bgr8'):
                raise ValueError(f'Unsupported encoding {image.encoding}')
            pixels = data.reshape(image.height, image.step)[:, :image.width * 3]
            pixels = pixels.reshape(image.height, image.width, 3)
            bgr = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if image.encoding == 'rgb8' else pixels.copy()
        if bgr is None or bgr.shape != (info.height, info.width, 3):
            raise ValueError('Image and CameraInfo sizes differ')
        if monotonic() > deadline:
            raise TimeoutError('COM_TIMEOUT')
        return bgr, info
