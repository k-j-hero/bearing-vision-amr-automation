"""Local bench probe. No production master, register mirror, or experiment log."""
import argparse
from pathlib import Path
from threading import Thread
from time import monotonic, sleep

import cv2
import numpy as np
from pymodbus.client import ModbusTcpClient
from pymodbus.exceptions import ModbusException
import rclpy
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.executors import MultiThreadedExecutor

from .overhead import marker_dictionary, project
from .arm import SO101
from .camera import Camera
from .cell import spin
from .conveyor import State
from .settings import BENCH, CFG, LOCAL, OFFSETS, PORT, TRAJECTORY, UNIT, local_only, timeout


def feed(client):
    """Return seconds for a new feed, or None when resuming a completed feed."""
    def request(method, *args):
        begin = monotonic()
        try:
            result = method(*args, slave=UNIT)
        except (OSError, ModbusException) as exc:
            raise TimeoutError('COM_TIMEOUT') from exc
        if result.isError() or monotonic()-begin > timeout('modbus_io'):
            raise TimeoutError('COM_TIMEOUT')
        return result

    def command(n):
        request(client.write_register, 0, n)

    def status():
        return request(client.read_holding_registers, 1, 1).registers[0]

    poll = BENCH['poll_ms']/1000

    def acknowledge_done():
        command(0)
        deadline = monotonic() + timeout('modbus_io')
        while True:
            current = status()
            if monotonic() > deadline:
                raise TimeoutError('COM_TIMEOUT')
            if current == State.IDLE:
                return
            if current != State.DONE:
                raise RuntimeError('No IDLE after DONE')
            sleep(poll)

    initial = status()
    if initial == State.DONE:
        acknowledge_done()
        return None  # The previous request already delivered the part for inspection.
    if initial != State.IDLE:
        raise RuntimeError('Bench not idle. Check for an active job or FAULT')
    command(0)
    if status() != State.IDLE:
        raise RuntimeError('No IDLE acknowledgement')
    start = monotonic()
    command(1)
    if status() != State.MOVING:
        raise RuntimeError('No MOVING acknowledgement')
    while True:
        current = status()
        if monotonic()-start >= timeout('conveyor_step'):
            raise TimeoutError('COM_TIMEOUT')
        if current == State.DONE:
            break
        if current != State.MOVING:
            raise RuntimeError('Conveyor FAULT')
        sleep(poll)
    # A repeated REQ must not issue a second feed.
    command(1)
    sleep(poll*2)
    if status() != State.DONE:
        raise RuntimeError('DONE was not held')
    acknowledge_done()
    return monotonic()-start


def measure_ring(bgr, info, part):
    """Projection sanity check with known simulation extrinsics, not calibration."""
    x, y, z = OFFSETS['conveyor_pick_zone']
    _, _, cz = OFFSETS['camera_d435i']
    _, diameter, height, _ = BENCH['bearings'][part]
    # Silhouette includes both faces. OGRE's centred raster spans 0..width-1.
    scale = info.k[0] / (cz-z-height/2)
    center = project((x, y, z+height/2), info)
    radius = scale*diameter/2
    u, v = np.rint(center).astype(int)
    margin = int(radius*1.55)
    roi = bgr[v-margin:v+margin+1, u-margin:u+margin+1]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY+cv2.THRESH_OTSU)[1]
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in sorted(contours, key=cv2.contourArea, reverse=True):
        if len(contour) < 5:
            continue
        (a, b), axes, _ = cv2.fitEllipse(contour)
        measured = min(axes)/2
        error = np.linalg.norm([a+u-margin-center[0], b+v-margin-center[1]]) / scale
        if (error < BENCH['pick_tolerance_m'] and 0.8*radius < measured < 1.2*radius
                and mask[round(b), round(a)] == 0):
            return error * 1000, 2000*measured / scale
    raise RuntimeError('No visible ring at pickup')


def check(node, args):
    arm = SO101(node)
    qos = QoSProfile(depth=2) if args.diagnostic_reliable else qos_profile_sensor_data
    camera = Camera(node, compressed=not args.raw, image_qos=qos)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    thread = Thread(target=spin, args=(executor,), daemon=True)
    thread.start()
    client = ModbusTcpClient(LOCAL, port=PORT, timeout=timeout('modbus_io'), retries=0)
    try:
        start = arm.ready()
        names = node.get_node_names()
        target = node.get_subscriptions_info_by_topic(TRAJECTORY)
        if (names.count('part_a_bench') != 1 or len(target) != 1 or
                target[0].node_name not in ('part_a_bench', 'joint_trajectory_controller')):
            raise RuntimeError('Expected a single local Part A bench')
        mock = target[0].node_name == 'part_a_bench'
        if not mock and 'gazebo' not in names:
            raise RuntimeError('Gazebo is not running')
        if not client.connect():
            raise TimeoutError('COM_TIMEOUT')
        camera.read(fresh=True)
        for cycle in range(args.cycles):
            elapsed = feed(client)
            bgr, info = camera.read(fresh=True)
            step = 'resumed DONE→IDLE' if elapsed is None else f'0→1→3→0 {elapsed:.3f}s'
            print(f'#{cycle+1} {step} | BGR {bgr.shape} + CameraInfo', flush=True)
            if not mock:
                corners, ids, _ = cv2.aruco.ArucoDetector(marker_dictionary()).detectMarkers(bgr)
                if ids is None or BENCH['marker_id'] not in ids:
                    raise RuntimeError('CAL_MARKER_MISS')
                print(f'ArUco {ids.ravel().tolist()} | centre {corners[0].mean(axis=1).round(1)} px')
                err, diameter = measure_ring(bgr, info, args.part)
                print(f'pickup offset {err:.2f} mm | apparent OD {diameter:.2f} mm', flush=True)
            if args.save:
                directory = Path(CFG['system']['log_dir'])
                if directory != Path('logs/dev') or not Path('bearing_ws/src/bearing_workcell').is_dir():
                    raise RuntimeError('Run --save from the repository root with dev_test configuration')
                directory.mkdir(parents=True, exist_ok=True)
                path = directory / f'bench-{args.part}-{info.header.stamp.sec}-{info.header.stamp.nanosec}.png'
                if path.exists() or not cv2.imwrite(str(path), bgr):
                    raise RuntimeError('Cannot save new frame')
                print(path, flush=True)
        arm.move(BENCH['approach_rad'])
        arm.move(start)
        print('PASS | SO-101 approach and return, six joints confirmed', flush=True)
    finally:
        client.close()
        executor.shutdown()
        thread.join(timeout('modbus_io'))


def main():
    local_only()
    parser = argparse.ArgumentParser()
    parser.add_argument('--raw', action='store_true', help='match hil:=false')
    parser.add_argument("--diagnostic-reliable", action="store_true", help="local raw diagnostics only")
    parser.add_argument('--part', choices=list(BENCH['bearings']), default='608ZZ')
    parser.add_argument('--cycles', type=int, default=1)
    parser.add_argument('--save', action='store_true')
    args = parser.parse_args()
    if args.diagnostic_reliable and not args.raw:
        parser.error("use --diagnostic-reliable only with --raw")
    if args.cycles < 1:
        parser.error('--cycles must be positive')
    rclpy.init()
    node = rclpy.create_node('part_a_probe')
    try:
        check(node, args)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
