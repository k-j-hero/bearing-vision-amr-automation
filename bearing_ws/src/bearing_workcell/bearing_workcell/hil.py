"""USB-only camera relay. The bench stays on loopback. No actuator topic is relayed."""
import argparse
from contextlib import contextmanager
import os
import socket
import struct
import subprocess
import sys
from threading import Thread
from time import monotonic

import cv2

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage

from .camera import Camera, hil_encoding
from .settings import NET, local_only, resolution, timeout


def usb_environment(side):
    reverse = 'jetson' if side == 'pc' else 'pc'
    own, peer = NET[f'hil_{side}_ip'], NET[f'hil_{reverse}_ip']
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as test:
        test.bind((own, 0))
    profile = f"""<CycloneDDS><Domain>
      <General><Interfaces><NetworkInterface address="{own}"/></Interfaces>
        <AllowMulticast>false</AllowMulticast></General>
      <Discovery><ParticipantIndex>auto</ParticipantIndex>
        <Peers><Peer address="{peer}"/></Peers></Discovery>
    </Domain></CycloneDDS>"""
    return dict(ROS_LOCALHOST_ONLY='0', ROS_DOMAIN_ID=str(NET['ros_domain_id']),
                RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', CYCLONEDDS_URI=profile)


@contextmanager
def spinning(node, multi=False):
    executor = MultiThreadedExecutor(num_threads=4) if multi else SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    thread = Thread(target=spin, daemon=True)
    thread.start()
    try:
        yield
    finally:
        executor.shutdown()
        thread.join(timeout('modbus_io'))


def encode_native(bgr, header):
    ok, encoded = cv2.imencode('.png', bgr, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    if not ok:
        raise ValueError('Cannot encode native Gazebo pixels')
    return CompressedImage(header=header, format='bgr8; png compressed bgr8', data=encoded.tobytes())


def send_pair(sock, frame, info):
    meta = serialize_message(info)
    image = serialize_message(frame)
    # Native PNGs can exceed the OS maximum Unix datagram size.
    sock.sendall(struct.pack('!II', len(meta), len(image)) + meta + image)


def read_pairs(stream):
    while True:
        header = stream.read(8)
        if not header:
            return
        if len(header) != 8:
            raise ConnectionError('Incomplete camera relay header')
        info_size, image_size = struct.unpack('!II', header)
        w,h = resolution(False)
        if not 0 < info_size <= 65536 or not 0 < image_size <= 4*w*h+65536:
            raise ValueError('Unexpected serialized camera pair length')
        meta, payload = stream.read(info_size), stream.read(image_size)
        if len(meta) != info_size or len(payload) != image_size:
            raise ConnectionError('Camera relay ended mid-frame')
        yield deserialize_message(payload, CompressedImage), deserialize_message(meta, CameraInfo)


def forward(sock):
    """A separate participant on the USB NIC only. Do not expose Modbus or /so101."""
    os.environ.update(usb_environment('pc'))
    rclpy.init()
    node = rclpy.create_node('part_a_usb_camera')
    qos = qos_profile_sensor_data
    frames = node.create_publisher(CompressedImage, '/camera/color/image_raw/compressed', qos)
    infos = node.create_publisher(CameraInfo, '/camera/color/camera_info', qos)
    try:
        with sock.makefile('rb') as stream:
            for frame, info in read_pairs(stream):
                if not rclpy.ok():
                    break
                hil_encoding(frame, info)
                infos.publish(info)
                frames.publish(frame)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def relay(native=False):
    local_only()
    usb_environment('pc')
    receiver, sender = socket.socketpair()
    sender.settimeout(timeout('camera_frame'))
    process = subprocess.Popen([sys.executable, '-m', 'bearing_workcell.hil', '--fd', str(receiver.fileno())],
                               pass_fds=[receiver.fileno()])
    receiver.close()
    rclpy.init()
    node = rclpy.create_node('part_a_camera_tap')
    camera = Camera(node, image_qos=QoSProfile(depth=2)) if native else Camera(node, compressed=True)
    encoding = 'png' if native else 'jpeg'
    try:
        with spinning(node):
            printed = False
            while rclpy.ok():
                if process.poll() is not None:
                    raise RuntimeError('USB publisher stopped')
                try:
                    deadline = monotonic()+timeout('camera_frame')
                    frame, info = camera.pair(fresh=True)
                    if native:
                        pixels, _ = camera.decode((frame, info), deadline)
                        frame = encode_native(pixels, info.header)
                except TimeoutError:
                    node.get_logger().warning('COM_TIMEOUT: waiting for local camera pair')
                    continue
                if hil_encoding(frame, info) != encoding:
                    raise ValueError('Gazebo camera format differs from the selected HIL profile')
                send_pair(sender, frame, info)
                if not printed:
                    node.get_logger().info(f'HIL camera relay active: {info.width}x{info.height} {encoding} + CameraInfo')
                    printed = True
    finally:
        sender.close()
        node.destroy_node()
        rclpy.try_shutdown()
        try:
            process.wait(timeout=timeout('inspect_service'))
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait(timeout=timeout('inspect_service'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--fd', type=int)
    parser.add_argument('--native', action='store_true', help='Encode full-resolution Gazebo RGB as lossless PNG')
    args = parser.parse_args()
    try:
        if args.fd is None:
            relay(args.native)
        else:
            with socket.socket(fileno=args.fd) as channel:
                forward(channel)
    except KeyboardInterrupt:
        pass
