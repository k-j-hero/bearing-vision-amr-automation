"""Render three independent Gazebo views and measure held-out points on two planes."""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
from math import pi, radians
from pathlib import Path
from time import monotonic
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from bearing_workcell.calibration import Calibration
from bearing_workcell.evidence import dev_path
from bearing_workcell.fixture import world
from bearing_workcell.geometry import shape, vec
from bearing_workcell.settings import BENCH, OFFSETS, timeout


def development_folder(folder):
    """Even a failed replay writes errors.json. Check its destination first."""
    path = dev_path(folder).resolve()
    dev_path(path/'errors.json')
    return path


def targets():
    """Return held-out discs as (name, top centre in metres, scene colour, HSV hue)."""
    pick_x, pick_y, belt_height = OFFSETS['conveyor_pick_zone']
    return [
        ('table_left', (0.035, 0.080, 0.0002), '1 0 1', 150),
        ('table_right', (0.125, 0.115, 0.0002), '0 1 1', 90),
        ('belt_pick', (pick_x, pick_y, belt_height + 0.0002), '1 1 0', 30),
        ('belt_offset', (pick_x - 0.030, pick_y - 0.015, belt_height + 0.0002), '0 1 0', 60),
    ]


def camera_poses():
    x, y, z = OFFSETS['camera_d435i']
    return [
        (x, y, z, 0, pi / 2, BENCH['camera_yaw_rad']),
        (x + 0.008, y - 0.010, z + 0.028, radians(2), pi / 2 - radians(4), pi + radians(3)),
        (x - 0.009, y + 0.004, z - 0.018, radians(-2), pi / 2 + radians(3), pi - radians(4)),
    ]


def make_scene(folder):
    folder = development_folder(folder)
    folder.mkdir(exist_ok=False, parents=True)
    xml = ET.fromstring(world(False, folder.resolve(), '608ZZ', suction=False))
    scene = xml.find('world')
    for model in scene.findall('model'):
        if model.get('name') != 'test_cell':
            scene.remove(model)

    worktable = scene.find("model[@name='test_cell']/link")
    retained_shapes = {'table', 'belt', 'housing', 'paper', 'aruco'}
    for element in list(worktable):
        if element.tag in ('visual', 'collision'):
            name = element.get('name')
            if name not in retained_shapes and not name.startswith('bit_'):
                worktable.remove(element)

    table_height = OFFSETS['table_height_abs']
    scene_targets = targets()
    for name, (x, y, z), colour, _ in scene_targets:
        # The reference height is the top face of a 0.1 mm thick disc.
        centre = (x, y, table_height + z - 0.00005)
        shape(worktable, name, centre, (0.0035, 0.0001), colour, False)

    template = worktable.find('sensor')
    worktable.remove(template)
    poses = camera_poses()
    for index, (x, y, z, roll, pitch, yaw) in enumerate(poses):
        sensor = deepcopy(template)
        sensor.set('name', f'view_{index}')
        sensor.find('pose').text = vec((x, y, table_height + z, roll, pitch, yaw))
        sensor.find('update_rate').text = '2'
        plugin = sensor.find('plugin')
        plugin.set('name', f'test_rgb_{index}')
        plugin.find('ros/namespace').text = f'/calibration_{index}'
        ET.SubElement(plugin, 'camera_name').text = 'rgb'
        plugin.find("ros/parameter[@name='.color.image_raw.format']").set('name', '.rgb.image_raw.format')
        worktable.append(sensor)

    truth = {
        'camera_poses_relative_to_table': poses,
        'targets': [{'name': name, 'xyz': xyz, 'hue': hue} for name, xyz, _, hue in scene_targets],
    }
    (folder / 'fixture.world').write_text(ET.tostring(xml, encoding='unicode'))
    (folder / 'truth.json').write_text(json.dumps(truth, indent=2))


def capture_view(node, folder, index):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from bearing_workcell.camera import hil_encoding
    from bearing_workcell.evidence import metadata

    images = {}
    camera_infos = {}

    def receive(message):
        header = message.header
        key = (header.stamp.sec, header.stamp.nanosec, header.frame_id)
        buffer = camera_infos if isinstance(message, CameraInfo) else images
        buffer[key] = message
        if len(buffer) > 4:
            del buffer[next(iter(buffer))]

    topic = f'/calibration_{index}/rgb'
    subscriptions = [
        node.create_subscription(CompressedImage, f'{topic}/image_raw/compressed', receive, qos_profile_sensor_data),
        node.create_subscription(CameraInfo, f'{topic}/camera_info', receive, qos_profile_sensor_data),
    ]
    try:
        deadline = monotonic() + timeout('inspect_service')
        while not (images.keys() & camera_infos.keys()):
            if monotonic() > deadline:
                raise TimeoutError(f'COM_TIMEOUT: view {index} unavailable: {node.get_topic_names_and_types()}')
            rclpy.spin_once(node, timeout_sec=0.25)
        key = max(images.keys() & camera_infos.keys())
        message = images[key]
        info = metadata(camera_infos[key])
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)

    if hil_encoding(message, camera_infos[key]) != 'png':
        raise ValueError('Use full-resolution lossless calibration images')
    frame = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
    if frame is None or frame.shape[:2] != (info['height'], info['width']):
        raise ValueError('Invalid calibration frame dimensions')

    path = folder / f'view-{index}.png'
    meta = path.with_suffix('.json')
    if (path.exists() or path.is_symlink() or meta.exists() or meta.is_symlink()
            or not cv2.imwrite(str(path), frame)):
        raise RuntimeError(f'Cannot create {path}')
    info['sha256'] = sha256(path.read_bytes()).hexdigest()
    meta.write_text(json.dumps(info, indent=2))
    print('Captured', index, frame.shape, flush=True)


def capture(folder):
    import rclpy

    folder = development_folder(folder)
    rclpy.init()
    node = rclpy.create_node('calibration_target_recorder')
    try:
        for index in range(len(camera_poses())):
            capture_view(node, folder, index)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def measure_view(folder, index, reference_targets):
    path = folder / f'view-{index}.png'
    info = SimpleNamespace(**json.loads(path.with_suffix('.json').read_text()))
    if sha256(path.read_bytes()).hexdigest() != info.sha256:
        raise ValueError(f'Capture digest mismatch for {path.name}')
    image = cv2.imread(str(path))
    if image is None:
        raise ValueError(f'Cannot decode {path.name}')
    calibration = Calibration.from_frame(image, info)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    for target in reference_targets:
        hue = target['hue']
        mask = cv2.inRange(hsv, (hue - 4, 150, 80), (hue + 4, 255, 255))
        count, _, stats, centres = cv2.connectedComponentsWithStats(mask, connectivity=8)
        discs = [label for label in range(1, count) if stats[label, cv2.CC_STAT_AREA] > 24]
        if len(discs) != 1:
            raise ValueError(f"View {index}, {target['name']}: expected one disc, got {len(discs)}")
        pixel = centres[discs[0]]
        truth = np.asarray(target['xyz'])
        measured = calibration.intersect(pixel, float(truth[2]))
        yield {
            'view': index,
            'target': target['name'],
            'truth_m': truth.tolist(),
            'pixel': pixel.tolist(),
            'measured_m': measured.tolist(),
            'error_mm': float(np.linalg.norm(measured - truth) * 1000),
        }


def evaluate(folder):
    folder = development_folder(folder)
    measurements = []
    report = {'passed': False, 'measurements': measurements}
    try:
        truth = json.loads((folder / 'truth.json').read_text())
        expected_names = sorted(name for name, _, _, _ in targets())
        if sorted(target['name'] for target in truth['targets']) != expected_names:
            raise ValueError(f'Expected one reference target for each of {expected_names}')
        view_count = len(camera_poses())
        if len(truth['camera_poses_relative_to_table']) != view_count:
            raise ValueError(f'Expected {view_count} camera poses in truth.json')

        for index in range(view_count):
            measurements.extend(measure_view(folder, index, truth['targets']))
        expected_count = view_count * len(expected_names)
        report['passed'] = len(measurements) == expected_count and all(
            row['error_mm'] < 1.5 for row in measurements
        )
    except (OSError, KeyError, AttributeError, TypeError, ValueError, cv2.error) as error:
        report['error'] = str(error)
        raise
    finally:
        # Replace any previous successful report when this replay is incomplete.
        (folder / 'errors.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report))
    return report['passed']


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step', choices=('make', 'capture', 'evaluate'))
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    if args.step == 'make':
        make_scene(args.folder)
    elif args.step == 'capture':
        capture(args.folder)
    else:
        raise SystemExit(0 if evaluate(args.folder) else 1)
