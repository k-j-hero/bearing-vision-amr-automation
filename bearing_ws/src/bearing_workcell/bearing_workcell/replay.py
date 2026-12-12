"""Replay a saved Gazebo overhead image on the laptop. For USB checks without a live cell."""
import argparse
from math import tan
from pathlib import Path

import cv2
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage

from .settings import BENCH, local_only, resolution


def main():
    local_only()
    parser = argparse.ArgumentParser()
    parser.add_argument('frame', type=Path)
    args = parser.parse_args()
    w, h = resolution(True)
    bgr = cv2.imread(str(args.frame))
    if bgr is None or bgr.shape != (h, w, 3):
        parser.error('A saved 640x360 bench frame is required')
    rclpy.init()
    node = rclpy.create_node('bench_replay')
    image_topic = '/camera/color/image_raw/compressed'
    info_topic = '/camera/color/camera_info'
    frames = node.create_publisher(CompressedImage, image_topic, qos_profile_sensor_data)
    infos = node.create_publisher(CameraInfo, info_topic, qos_profile_sensor_data)
    f = w/(2*tan(BENCH['camera_hfov_rad']/2))
    info = CameraInfo(width=w, height=h, distortion_model='plumb_bob', d=[0.0]*5,
                      k=[f, 0., (w+1)/2, 0., f, (h+1)/2, 0., 0., 1.])
    image = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', bgr)[1].tobytes())

    def publish():
        if node.count_publishers(image_topic) > 1 or node.count_publishers(info_topic) > 1:
            raise RuntimeError('Stop other simulated cameras before replay')
        info.header.frame_id = 'camera_d435i_optical_frame'
        info.header.stamp = node.get_clock().now().to_msg()
        image.header = info.header
        frames.publish(image)
        infos.publish(info)

    node.create_timer(1/BENCH['camera_rate_hz'], publish)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
