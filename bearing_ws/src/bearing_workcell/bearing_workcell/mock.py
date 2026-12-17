"""Deterministic devices using the same topics as the local Classic fixture."""
from math import tan

import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
from trajectory_msgs.msg import JointTrajectory

from .settings import ARM, BENCH, STATES, TRAJECTORY, VISION, resolution


class MockDevices:
    def __init__(self, node, compressed):
        self.clock = node.get_clock()
        self.positions = np.array(BENCH["park_rad"])
        self.command = None
        self.states = node.create_publisher(JointState, STATES, 1)
        node.create_subscription(JointTrajectory, TRAJECTORY, self.receive, 1)
        node.create_timer(BENCH['poll_ms'] / 1000, self.update)
        w, h = resolution(compressed)
        bgr = np.full((h, w, 3), (46, 42, 36), dtype=np.uint8)
        cv2.circle(bgr, (w//2, h//2), w//40, (185, 199, 215), w//60)
        focal = w / (2 * tan(BENCH['camera_hfov_rad']/2))
        self.info = CameraInfo(width=w, height=h, distortion_model='plumb_bob', d=[0.0]*5,
                               k=[focal, 0., w/2, 0., focal, h/2, 0., 0., 1.])
        self.info.header.frame_id = 'camera_d435i_optical_frame'
        topic = '/camera/color/image_raw'
        if compressed:
            self.frame = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', bgr)[1].tobytes())
            topic += '/compressed'
        else:
            self.frame = Image(width=w, height=h, step=3*w, encoding=VISION['image_encoding'],
                               data=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).tobytes())
        self.images = node.create_publisher(type(self.frame), topic, qos_profile_sensor_data)
        self.infos = node.create_publisher(CameraInfo, '/camera/color/camera_info', qos_profile_sensor_data)
        node.create_timer(1 / BENCH['camera_rate_hz'], self.publish_camera)

    def publish_camera(self):
        self.info.header.stamp = self.clock.now().to_msg()
        self.frame.header = self.info.header
        self.images.publish(self.frame)
        self.infos.publish(self.info)

    def receive(self, msg):
        if msg.joint_names != list(ARM) or not msg.points or len(msg.points[-1].positions) != len(ARM):
            return
        point = msg.points[-1]
        t = point.time_from_start
        self.command = (self.clock.now(), self.positions, np.array(point.positions),
                        t.sec + t.nanosec/1e9)

    def update(self):
        now = self.clock.now()
        if self.command is not None:
            sent, start, target, duration = self.command
            u = min(1., (now-sent).nanoseconds / 1e9 / duration) if duration > 0 else 1.
            self.positions = start + (target-start) * (3*u*u - 2*u*u*u)
        msg = JointState(name=list(ARM), position=self.positions.tolist())
        msg.header.stamp = now.to_msg()
        self.states.publish(msg)
