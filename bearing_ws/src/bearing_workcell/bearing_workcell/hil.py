"""USB-only camera relay. The bench stays on loopback. No actuator topic is relayed."""
import argparse
from contextlib import contextmanager
import os
from select import select
import signal
import socket
import struct
import subprocess
import sys
from threading import Thread
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, CompressedImage

from .camera import BELT_TOPIC, TOPIC, Camera, hil_encoding, require_belt_profile
from .settings import BENCH, CFG, NET, local_only, resolution, timeout


def require_simulation():
    """Never register simulated workcell endpoints on the physical cell."""
    if CFG['system']['mode'] not in ('sim', 'mock'):
        raise RuntimeError('Simulated USB services require sim or mock mode')


def finish_worker(process, name, *, limit='inspect_service', check=True):
    """Wait for SSH EOF, reap a hung child and preserve any earlier trial failure."""
    seconds = timeout(limit)
    try:
        status = process.wait(timeout=seconds)
    except subprocess.TimeoutExpired as exc:
        process.kill()
        try:
            process.wait(timeout=seconds)
        except subprocess.TimeoutExpired as pending:
            raise TimeoutError(f'COM_TIMEOUT: {name} did not exit after kill') from pending
        if check:
            raise TimeoutError(f'COM_TIMEOUT: {name} required forced shutdown') from exc
        return
    if check and status != 0:
        raise RuntimeError(f'{name} exited with status {status}')


def usb_environment(side, *, discover_local=False):
    reverse = 'jetson' if side == 'pc' else 'pc'
    own, peer = NET[f'hil_{side}_ip'], NET[f'hil_{reverse}_ip']
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as test:
        test.bind((own, 0))
    # The observer and B controller can both run on the laptop. The Jetson
    # does not relay discovery between them when multicast is disabled.
    local_peer = f'<Peer address="{own}"/>' if discover_local else ''
    profile = f"""<CycloneDDS><Domain>
      <General><Interfaces><NetworkInterface address="{own}"/></Interfaces>
        <AllowMulticast>false</AllowMulticast></General>
      <Discovery><ParticipantIndex>auto</ParticipantIndex>
        <Peers><Peer address="{peer}"/>{local_peer}</Peers></Discovery>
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


def send_pair(sock, frame, info):
    meta = serialize_message(info)
    image = serialize_message(frame)
    # Native PNGs can exceed the OS maximum Unix datagram size.
    sock.sendall(struct.pack('!II', len(meta), len(image)) + meta + image)


def read_pairs(stream, *, belt=False):
    while True:
        header = stream.read(8)
        if not header:
            return
        if len(header) != 8:
            raise ConnectionError('Incomplete camera relay header')
        info_size, image_size = struct.unpack('!II', header)
        w, h = BENCH['belt_camera']['image_px'] if belt else resolution(False)
        if not 0 < info_size <= 65536 or not 0 < image_size <= 4*w*h+65536:
            raise ValueError('Unexpected serialized camera pair length')
        meta, payload = stream.read(info_size), stream.read(image_size)
        if len(meta) != info_size or len(payload) != image_size:
            raise ConnectionError('Camera relay ended mid-frame')
        yield deserialize_message(payload, CompressedImage), deserialize_message(meta, CameraInfo)


def vision_matched(node, publisher, message_type):
    """A recorder or a partially discovered graph cannot arm the camera."""
    readers = node.get_subscriptions_info_by_topic(publisher.topic_name)
    return (publisher.get_subscription_count() == len(readers)
            and sum(r.node_name == 'jetson_sim_vision' and r.node_namespace == '/'
                    and r.topic_type == message_type for r in readers) == 1)


def signal_receiver_ready(sock, node, frames, infos):
    """Wait for both USB reader matches, or EOF if the parent cancels startup."""
    deadline = monotonic() + timeout('pick_place_action')
    while rclpy.ok():
        if monotonic() >= deadline:
            raise TimeoutError('COM_TIMEOUT: no matching Jetson camera readers')
        if select([sock], [], [], 0.05)[0]:
            return False
        if (vision_matched(node, frames, 'sensor_msgs/msg/CompressedImage')
                and vision_matched(node, infos, 'sensor_msgs/msg/CameraInfo')):
            sock.sendall(b'R')
            return True
    return False


def await_receiver(sender, stopping):
    """Bound discovery using the same startup budget as the Jetson observer."""
    deadline = monotonic() + timeout('pick_place_action')
    while not stopping():
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError('COM_TIMEOUT: Jetson image and CameraInfo subscriptions not ready')
        if select([sender], [], [], min(remaining, timeout('camera_frame')))[0]:
            if sender.recv(1) != b'R':
                raise ConnectionError('USB publisher closed or invalid readiness signal')
            return not stopping()
    return False


def forward(sock, *, belt=False):
    """A separate participant on the USB NIC only. Do not expose Modbus or /so101."""
    if belt:
        require_belt_profile()
    os.environ.update(usb_environment('pc'))
    rclpy.init()
    node = rclpy.create_node('part_a_usb_camera')
    qos = qos_profile_sensor_data
    base = BELT_TOPIC if belt else TOPIC
    frames = node.create_publisher(CompressedImage, base + '/image_raw/compressed', qos)
    infos = node.create_publisher(CameraInfo, base + '/camera_info', qos)
    try:
        if not signal_receiver_ready(sock, node, frames, infos):
            return
        with sock.makefile('rb') as stream:
            for frame, info in read_pairs(stream, belt=belt):
                if not rclpy.ok():
                    break
                hil_encoding(frame, info, belt=belt)
                infos.publish(info)
                frames.publish(frame)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@contextmanager
def relay_signals():
    """Let the main loop finish its frame before the executor and ROS guards close."""
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    prior = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        yield lambda: stopping
    finally:
        for sig, handler in prior.items():
            signal.signal(sig, handler)


@contextmanager
def usb_publisher(*, belt=False):
    """Close the stream before waiting for the child, including on setup failure."""
    receiver, sender = socket.socketpair()
    with receiver, sender:
        sender.settimeout(timeout('camera_frame'))
        command = [sys.executable, '-m', 'bearing_workcell.hil', '--fd', str(receiver.fileno())]
        if belt:
            command.append('--belt')
        process = subprocess.Popen(command, pass_fds=[receiver.fileno()], start_new_session=True)
        receiver.close()
        try:
            yield process, sender
        finally:
            sender.close()
            try:
                process.wait(timeout=timeout('inspect_service'))
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=timeout('inspect_service'))
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=timeout('inspect_service'))
                raise RuntimeError('COM_TIMEOUT: USB publisher did not close on EOF')
            if process.returncode:
                raise RuntimeError(f'USB publisher exited with code {process.returncode}')


def relay(native=False, *, belt=False):
    local_only()
    if belt:
        require_belt_profile()
        native = True
    options = {'belt': True} if belt else {}
    usb_environment('pc')
    with relay_signals() as stopping, usb_publisher(**options) as (process, sender):
        # Subscribe on loopback only after the USB child is ready. Never queue
        # pre-warmup frames or block sendall against a waiting child.
        print('Waiting for Jetson image and CameraInfo subscriptions', flush=True)
        if not await_receiver(sender, stopping):
            return
        # Avoid concurrent SIGINT guard triggering while the executor is destroyed.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        try:
            node = rclpy.create_node('part_a_camera_tap')
            try:
                stream_camera(node, native, stopping, process, sender, **options)
            finally:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()


def stream_camera(node, native, stopping, process, sender, *, belt=False):
    camera = Camera(node, compressed=True, native_png=native, belt=belt)
    encoding = 'png' if native else 'jpeg'
    with spinning(node):
        printed = False
        while not stopping() and rclpy.ok():
            if process.poll() is not None:
                raise RuntimeError('USB publisher stopped')
            try:
                frame, info = camera.pair(fresh=True)
            except TimeoutError:
                if stopping():
                    break
                node.get_logger().warning('COM_TIMEOUT: waiting for local camera pair')
                continue
            if belt:
                for suffix in ('/image_raw/compressed', '/camera_info'):
                    sources = node.get_publishers_info_by_topic(BELT_TOPIC + suffix)
                    if [(p.node_namespace, p.node_name) for p in sources] != [('/belt_inspection', 'belt_rgb')]:
                        raise RuntimeError('Expected one Gazebo belt camera source')
            if hil_encoding(frame, info, belt=belt) != encoding:
                raise ValueError('Gazebo camera format differs from the selected HIL profile')
            send_pair(sender, frame, info)
            if not printed:
                node.get_logger().info(f'HIL camera relay active: {info.width}x{info.height} {encoding} + CameraInfo')
                printed = True


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--fd', type=int)
    parser.add_argument('--native', action='store_true', help='Require native PNG from the Gazebo camera')
    parser.add_argument('--belt', action='store_true', help='Relay only the D435i belt camera (implies --native)')
    args = parser.parse_args()
    try:
        if args.fd is None:
            relay(args.native, belt=args.belt)
        else:
            with socket.socket(fileno=args.fd) as channel:
                forward(channel, belt=args.belt)
    except KeyboardInterrupt:
        pass
