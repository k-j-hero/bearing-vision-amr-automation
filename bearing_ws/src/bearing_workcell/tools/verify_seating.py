"""Check occupied SLOT_A pockets from the simulated overhead camera, live on Jetson or offline."""
import argparse
from contextlib import contextmanager
from hashlib import sha256
import json
from pathlib import Path
import os
import platform
import socket
import sys
from time import monotonic
from types import SimpleNamespace

import cv2
import numpy as np
import yaml

from bearing_workcell.inspection import marker_center
from bearing_workcell.calibration import Calibration, CalibrationError
from bearing_workcell.evidence import dev_path, read_records
from bearing_workcell.settings import BENCH, OFFSETS, timeout
from bearing_workcell.tray import pockets


def pocket(image_hsv, info, idx, pose, *, xy=None, bench=BENCH):
    tray = bench['tray']
    diameter = bench['bearings']['608ZZ']
    x, y = pockets()[idx] if xy is None else xy
    xyz = np.array(OFFSETS['slot_a_origin']) + [x, y, tray['floor_m'] + diameter[2]]
    expected = pose.project(xyz)
    scale = pose.scale_at(xyz)
    # Include room for a ring whose centre is outside the 3 mm seating tolerance.
    radius = round(scale * (diameter[1] / 2 + 2 * bench['handoff']['part_tolerance_m']))
    x, y = np.rint(expected).astype(int)
    if min(x, y, info.width - 1 - x, info.height - 1 - y) < radius:
        raise ValueError('Projected tray pocket lies outside the image')
    roi = image_hsv[y-radius:y+radius+1, x-radius:x+radius+1]
    mask = cv2.inRange(roi, (0, 0, 28), (179, 135, 255))
    contours, tree = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    candidates = []
    for i, contour in enumerate(contours):
        # The independent verifier requires both an outer contour and a bore,
        # to avoid mistaking a bright solid spot on the blue tray for a bearing.
        child = tree[0][i][2]
        if tree[0][i][3] >= 0 or child < 0 or len(contour) < 5:
            continue
        hole_area = cv2.contourArea(contours[child]) / scale**2
        hole_radius = np.sqrt(hole_area / np.pi)
        if not diameter[0] / 4 <= hole_radius <= diameter[0] * .75:
            continue
        center, axes, _ = cv2.fitEllipse(contour)
        outer_radius = (sum(axes) / 4) / scale
        if not .008 <= outer_radius <= .014:
            continue
        center = np.asarray(center) + [x-radius, y-radius]
        candidates.append(dict(center_px=center.tolist(), offset_mm=float(np.linalg.norm(pose.intersect(center, xyz[2]) - xyz)*1000),
                               radius_mm=float(outer_radius*1000), bore_radius_mm=float(hole_radius*1000)))
    return dict(idx=idx, expected_xy_px=expected.tolist(), candidates=candidates)


def verify(payload, name, metadata, count, *, archive_pose=None, archive_bench=None):
    if archive_bench is None:
        bench, centres = BENCH, pockets()
    else:
        # Keep replay-only dependencies out of the live Jetson worker.
        from audit_trial import recorded_layout
        bench, centres = archive_bench, recorded_layout(archive_bench).pockets
    data = metadata.get('camera', metadata)
    info = SimpleNamespace(**data)
    checksum = sha256(payload).hexdigest()
    if metadata.get('sha256', checksum) != checksum:
        raise ValueError('Image digest differs from capture metadata')
    image = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
    if (image is None or image.shape[:2] != (info.height, info.width) or
            info.width <= 0 or info.height <= 0 or info.frame_id != 'camera_d435i_optical_frame' or len(info.k) != 9 or
            not np.isfinite(info.k).all() or min(info.k[0], info.k[4]) <= 0):
        raise ValueError('Expected a simulated overhead camera frame and matching intrinsics')
    failures = []
    if archive_pose is None:
        try:
            pose = Calibration.from_frame(image, info)
            marker_error = pose.rms_px
        except CalibrationError:
            pose = None
            marker_error = None
            failures.append('marker reference missing or moved')
    else:
        pose = archive_pose(info)
        origin = (0., 0., 0.)
        marker = marker_center(image)
        marker_error = None if marker is None else float(np.linalg.norm(marker-pose.project(origin)))
        if marker_error is None or marker_error > bench['pick_tolerance_m'] * pose.scale_at(origin):
            failures.append('marker reference missing or moved')
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    measurements = [pocket(hsv, info, i, pose, xy=xy, bench=bench)
                    for i, xy in enumerate(centres)] if pose is not None else []
    for cell in measurements:
        i, candidates = cell['idx'], cell['candidates']
        if i < count:
            if len(candidates) != 1:
                failures.append(f'pocket {i}: expected one ring, found {len(candidates)}')
            elif candidates[0]['offset_mm'] > bench['handoff']['part_tolerance_m']*1000:
                failures.append(f'pocket {i}: center offset exceeds fixture tolerance')
        elif candidates:
            failures.append(f'pocket {i}: expected empty')
    return dict(image=name, sha256=checksum, sim_stamp_ns=info.stamp_ns,
                expected_filled=count, pockets=measurements, marker_error_px=marker_error,
                calibration_method='aruco_solvepnp' if archive_pose is None else 'archived_fixed',
                passed=not failures, failures=failures)


def file_frame(path, meta, count, *, archive_pose=None, archive_bench=None):
    return verify(path.read_bytes(), path.name, meta, count, archive_pose=archive_pose,
                  archive_bench=archive_bench)


@contextmanager
def live_camera():
    import rclpy
    from bearing_workcell.camera import Camera
    from bearing_workcell.hil import spinning, usb_environment

    os.environ.update(usb_environment('jetson'))
    rclpy.init()
    node = rclpy.create_node('part_a_jetson_seating_check')
    try:
        camera = Camera(node, compressed=True)
        with spinning(node):
            yield node, camera
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def fresh_capture(node, camera, after_stamp, deadline):
    from bearing_workcell.camera import hil_encoding
    from bearing_workcell.evidence import metadata
    from bearing_workcell.jetson import check_source

    while monotonic() < deadline:
        try:
            frame, info = camera.pair(fresh=True)
        except TimeoutError:
            continue
        check_source(node)
        codec = hil_encoding(frame, info)
        details = metadata(info)
        details['source_file'] = 'source.png' if codec == 'png' else 'source.jpg'
        if details['stamp_ns'] > after_stamp and monotonic() < deadline:
            return bytes(frame.data), details
    raise TimeoutError('No fresh matching frame from the simulated HIL camera')


def measure(node, camera, count, folder, after_stamp, budget):
    deadline = monotonic() + budget
    report = dict(scope='live Jetson HIL optical verification', passed=False, frames=[])
    try:
        data, details = fresh_capture(node, camera, after_stamp, deadline)
        if folder:
            (folder/details['source_file']).write_bytes(data)
            (folder/'camera.json').write_text(json.dumps(details, indent=2))
        row = verify(data, details['source_file'], details, count)
        report.update(frames=[row], passed=row['passed'])
        if not row['passed']:
            report['fail_code'] = ('CAL_MARKER_MISS' if 'marker reference missing or moved' in row['failures']
                                   else 'JIG_GRASP_FAIL')
        if monotonic() >= deadline:
            raise TimeoutError('Board seating verification exceeded its budget')
    except (OSError, ValueError, RuntimeError, cv2.error) as exc:
        report.update(passed=False, fail_code='COM_TIMEOUT' if isinstance(exc, OSError) else 'JIG_GRASP_FAIL',
                      failures=[str(exc)])
    if folder:
        (folder/'result.json').write_text(json.dumps(report, indent=2))
    return report


def serve():
    device = Path('/proc/device-tree/model').read_text().strip('\0\n')
    if platform.machine() != 'aarch64' or 'Jetson' not in device:
        raise RuntimeError('Expected a Jetson board')
    with live_camera() as (node, camera):
        fresh_capture(node, camera, -1, monotonic()+timeout('pick_place_action'))
        print(json.dumps(dict(ready=True, host=socket.gethostname())), flush=True)
        for line in sys.stdin:
            req = json.loads(line)
            count = req['count']
            run_name = req['run_name']
            if not (type(count) is int and 1 <= count <= 6 and run_name.startswith('trial-')
                    and Path(run_name).name == run_name):
                raise ValueError('Invalid seating request')
            folder = Path('logs/dev') / (run_name+'-seats') / f'pocket-{count}'
            dev_path(folder).mkdir(mode=0o700, parents=True, exist_ok=False)
            budget = min(req['budget_s'], timeout('workcell_verify_place'))
            report = measure(node, camera, count, folder, req['after_stamp'], budget)
            print(json.dumps(dict(saved=str(folder), result=report), allow_nan=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    input_group = parser.add_mutually_exclusive_group(required=True)
    input_group.add_argument('--trial', type=Path)
    input_group.add_argument('--image', type=Path)
    input_group.add_argument('--live', action='store_true', help='use the simulated USB relay on Jetson')
    input_group.add_argument('--serve', action='store_true', help='persistent Jetson HIL verification worker')
    parser.add_argument('--save', type=Path, help='new directory for live source, CameraInfo and result')
    parser.add_argument('--camera', type=Path, help='CameraInfo JSON or inspection record')
    parser.add_argument('--count', type=int, choices=range(7), help='expected occupied prefix, numbered 0 to 5')
    args = parser.parse_args()
    if args.serve:
        if args.camera or args.count is not None or args.save:
            parser.error('--serve receives each request on stdin')
        serve()
        return 0
    if args.live:
        if args.camera or args.count is None:
            parser.error('--live requires --count and obtains CameraInfo from the simulated relay')
        if args.save:
            dev_path(args.save).mkdir(mode=0o700, parents=True, exist_ok=False)
        try:
            with live_camera() as (node, camera):
                result = measure(node, camera, args.count, args.save, -1, timeout('pick_place_action'))
        except (OSError, ValueError, RuntimeError, cv2.error) as exc:
            result = dict(scope='live Jetson HIL optical verification', passed=False, frames=[], failures=[str(exc)])
            if args.save:
                (args.save/'result.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(result), flush=True)
        return 0 if result['passed'] else 1
    if args.save:
        parser.error('--save applies to live capture only')
    if args.trial:
        if args.camera or args.count is not None:
            parser.error('--trial reads its own metadata and pocket sequence')
        events = read_records(args.trial, 'telemetry')
        checks = [e for e in events if e['phase']=='verify'][:6]
        if [e['idx'] for e in checks] != list(range(6)):
            parser.error('Need one verification frame after each of the six placements')
        snapshot = args.trial/'bench.yaml'
        bench = yaml.safe_load(snapshot.read_text()) if snapshot.is_file() else None
        archive_pose = None
        if bench is not None and 'marker_surface_z_m' not in bench:
            from archive_projection import ArchivedTopView
            archive_pose = ArchivedTopView
        rows = [file_frame(args.trial/f'seated-{i}.png', check['camera'], i+1,
                           archive_pose=archive_pose, archive_bench=bench)
                for i, check in enumerate(checks)]
        stamps = [r['sim_stamp_ns'] for r in rows]
        if not all(a < b for a,b in zip(stamps, stamps[1:])):
            parser.error('Expected six chronologically ordered camera frames')
    else:
        if args.camera is None or args.count is None:
            parser.error('--image requires --camera and --count')
        rows = [file_frame(args.image, json.loads(args.camera.read_text()), args.count)]
    result = dict(scope='offline simulated overhead optical verification', passed=all(r['passed'] for r in rows),
                  frames=rows)
    print(json.dumps(result, indent=2))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
