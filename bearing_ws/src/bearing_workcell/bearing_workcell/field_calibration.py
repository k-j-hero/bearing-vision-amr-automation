"""F-A07/F-A15a. Teach from independent measurements. Never writes shared settings or drives hardware."""
import argparse
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import yaml

from .calibration import Calibration, CalibrationError, marker_corners
from .evidence import dev_path, dump, metadata
from .field_camera import FRAME_ID
from .hardware import SERVO
from .settings import BENCH, OFFSETS, VISION, resolution
from .tray_profile import SUCTION_V2, TEAM_PRINT, profile_for

# docs/08 F-A07/F-A15a. Both are strict upper bounds, in metres.
VISION_LIMIT = .0015
TEACH_LIMIT = .002
SLOTS = ('SLOT_A', 'SLOT_B')


def _array(value, shape, name):
    data = np.asarray(value)
    if data.shape != shape or data.dtype.kind not in 'iuf' or not np.isfinite(data).all():
        raise CalibrationError(f'Invalid {name}, expected finite numbers of shape {shape}')
    return data.astype(float)


def _positive(value, name, *, zero=False):
    if type(value) not in (int, float) or not np.isfinite(value) or value < 0 or (value == 0 and not zero):
        raise CalibrationError(f'Invalid {name} in metres')
    return float(value)


def _in_view(points, info):
    if not np.isfinite(points).all() or np.any(points < 0) or np.any(points >= [info.width, info.height]):
        raise CalibrationError('Projected field target outside the source image')


def field_pose(bgr, info, *, marker_side_m, marker_surface_z_m, marker_axes='x_down_y_right'):
    """Recover the pose for the measured black square and its height above the table."""
    side = _positive(marker_side_m, 'marker_side_m')
    height = _positive(marker_surface_z_m, 'marker_surface_z_m', zero=True)
    if (bgr.dtype != np.uint8 or bgr.shape != (info.height, info.width, 3)
            or (info.width, info.height) != resolution(False)
            or info.header.frame_id != FRAME_ID or not info.distortion_model):
        raise CalibrationError('Expected the native colour frame with optical calibration')
    # Axes are relative to the upright decoded pattern, independent of camera roll.
    if marker_axes == 'x_right_y_up':
        # The printed placement mat maps (-X,-Y) to the marker's bottom left.
        pose = Calibration.from_corners(np.roll(marker_corners(bgr), 1, axis=0), info)
    elif marker_axes == 'x_down_y_right':
        pose = Calibration.from_frame(bgr, info)
    else:
        raise CalibrationError('Confirm marker_axes against the mat: x_right_y_up or x_down_y_right')
    _in_view(pose.marker_pixels, info)
    # Rectify only for a glare check. Test the central half of the black
    # perimeter modules, excluding white marker bits and the paper margin.
    warped = cv2.getPerspectiveTransform(pose.marker_pixels.astype(np.float32),
                                         np.float32([[0, 0], [120, 0], [120, 120], [0, 120]]))
    marker = cv2.warpPerspective(bgr, warped, (120, 120))
    y, x = np.indices((120, 120))
    edge = np.minimum.reduce((x, y, 120-x, 120-y))
    hsv = cv2.cvtColor(marker, cv2.COLOR_BGR2HSV)[(edge >= 5) & (edge < 15)]
    spec = BENCH['inspection']
    hot = (hsv[:, 2] >= spec['saturated_value']) & (hsv[:, 1] <= spec['max_saturation'])
    if hot.mean() > VISION['glare_threshold']:
        raise CalibrationError('Reflections on the marker border')
    # The marker pixels and orientation are unchanged by a similarity about
    # the marker centre. Re-express the camera origin relative to the table.
    origin = (pose.origin - [0., 0., BENCH['marker_surface_z_m']]) * (side/BENCH['marker_side_m'])
    origin[2] += height
    return replace(pose, origin=origin, tvec=(-pose.rotation @ origin).reshape(3, 1))


def _geometry(reference, measured, name, limit):
    """Check orientation and scale, without warping any of the observations."""
    a = reference-reference.mean(axis=0)
    b = measured-measured.mean(axis=0)
    for points in (a, b):
        if (len(points) < 3 or len(np.unique(points, axis=0)) != len(points)
                or np.linalg.svd(points, compute_uv=False)[-1] <= limit):
            raise CalibrationError(f'{name}: repeated, collinear or narrowly spaced points')
    u, singular, vt = np.linalg.svd(a.T @ b)
    rotation = u @ vt
    if np.linalg.det(rotation) <= 0:
        raise CalibrationError(f'{name}: reflected axes or point order')
    scale = float(singular.sum() / np.square(a).sum())
    if abs(scale - 1) * SERVO['radial_window_m'][1] >= limit:
        raise CalibrationError(f'{name}: inconsistent measurement scale {scale:.6f}')
    return rotation, scale


def _error(label, expected, observed, limit, uncertainty):
    errors = np.linalg.norm(expected-observed, axis=1)
    peak = float(errors.max())
    if not np.isfinite(peak) or peak + uncertainty >= limit:
        raise CalibrationError(f'{label}: max error {peak*1000:.4f} mm plus uncertainty exceeds limit')
    return peak * 1000


def _validate_plane(pose, info, rows, height, name, uncertainty, side):
    # These are independent controls, never fitted during solvePnP.
    data = _array(rows, (len(rows), 4), name)
    xy, pixels = data[:, :2], data[:, 2:]
    _in_view(pixels, info)
    if len(rows) < 3 or np.any(np.max(np.abs(xy), axis=1) <= side/2):
        raise CalibrationError(f'{name}: need separate controls outside the reference marker')
    measured = pose.intersect(pixels, height)[:, :2]
    _, scale = _geometry(xy, measured, name, VISION_LIMIT)
    return {'max_mm': _error(name, xy, measured, VISION_LIMIT, uncertainty), 'scale': scale}


def _fit_base(fit, checks, uncertainty):
    # Columns are measured base XYZ, independently measured table XYZ.
    fit = _array(fit, (len(fit), 6), 'base_fit_m')
    checks = _array(checks, (len(checks), 6), 'base_check_m')
    a, b = fit[:, :3], fit[:, 3:]
    rotation, scale = _geometry(a[:, :2], b[:, :2], 'base', TEACH_LIMIT)
    if len(checks) < 1:
        raise CalibrationError('Independent base check required')
    for first, last in ((a, checks[:, :3]), (b, checks[:, 3:])):
        if np.any(np.linalg.norm(first[:, None, :2]-last[:, :2], axis=2) <= TEACH_LIMIT):
            raise CalibrationError('Independent base check overlaps teaching points')
    r = np.eye(3)
    r[:2, :2] = rotation
    origin = (b-a @ r).mean(axis=0)
    summary = dict(scale=scale,
                   fit_max_mm=_error('base fit', b, a @ r+origin, TEACH_LIMIT, uncertainty),
                   check_max_mm=_error('base check', checks[:, 3:], checks[:, :3] @ r+origin,
                                       TEACH_LIMIT, uncertainty))
    return origin, float(np.arctan2(r[0, 1], r[0, 0])), summary


def _target(pose, info, base, center, half, top):
    radius = np.linalg.norm(center[:2]-base[:2])
    low, high = SERVO['radial_window_m']
    if not low <= radius <= high:
        raise CalibrationError(f'Teaching point outside SO-101 radial window ({radius*1000:.2f} mm)')
    corners = np.array([[dx, dy, z] for dx in (-half, half) for dy in (-half, half)
                        for z in (0., top)])
    _in_view(pose.project(center+corners), info)


def calibrate(bgr, info, measurements):
    """Build a review-only offset candidate. All input lengths are metres."""
    m = measurements
    try:
        tray = profile_for(m)
    except ValueError as exc:
        raise CalibrationError(str(exc)) from exc
    uncertainty = _positive(m['measurement_uncertainty_m'], 'measurement_uncertainty_m', zero=True)
    marker = {key: m[key] for key in ('marker_side_m', 'marker_surface_z_m')}
    if 'marker_axes' in m:  # Preserve the original interpretation of archived surveys.
        marker['marker_axes'] = m['marker_axes']
    pose = field_pose(bgr, info, **marker)
    belt = _positive(m['conveyor_surface_z_m'], 'conveyor_surface_z_m')
    floor = _positive(m['tray_floor_m'], 'tray_floor_m')
    heights = m['bearing_heights_m']
    if set(heights) != set(BENCH['bearings']) | {'DUMMY_608'}:
        raise CalibrationError('Missing or unknown bearing heights')
    heights = {part: _positive(h, part) for part, h in heights.items()}
    highest = max(heights.values())
    if not (highest < belt and floor < tray.top_m
            and pose.origin[2] > belt+highest):
        raise CalibrationError('Invalid bearing, tray, conveyor or camera height')
    if tray.name == SUCTION_V2 and abs(floor-tray.seat_m)+uncertainty >= TEACH_LIMIT:
        raise CalibrationError('Measured seat height differs from suction_tray_v2')
    checks = {name: _validate_plane(pose, info, m['camera_checks'][name], z, name,
                                    uncertainty, marker['marker_side_m'])
              for name, z in (('table', 0.), ('belt', belt))}
    base, yaw, checks['base'] = _fit_base(m['base_fit_m'], m['base_check_m'], uncertainty)
    pick = np.r_[_array(m['pick_xy_m'], (2,), 'pick_xy_m'), belt]
    _target(pose, info, base, pick, BENCH['inspection']['roi_m']/2, highest)
    offsets = dict(so101_base=base.tolist(), camera_d435i=pose.origin.tolist(),
                   conveyor_pick_zone=pick.tolist())
    grid = np.column_stack((tray.pockets(), [floor]*6))
    taught = {}
    if set(m['pockets_m']) != set(SLOTS):
        raise CalibrationError('Expected both slots')
    for slot in SLOTS:
        centers = _array(m['pockets_m'][slot], (6, 3), slot)
        # Fit translation to four corners. Keep the two middle pockets independent.
        corners = [0, 2, 3, 5]
        anchor = (centers-grid)[corners].mean(axis=0)
        key = slot.lower()+'_origin'
        closest = min(('slot_a_origin', 'slot_b_origin'),
                      key=lambda k: np.linalg.norm(anchor-OFFSETS[k]))
        if closest != key:
            raise CalibrationError(f'{slot}: check slot assignment')
        _geometry(grid[:, :2], centers[:, :2], slot, TEACH_LIMIT)
        checks[slot] = dict(max_mm=_error(slot, grid+anchor, centers, TEACH_LIMIT, uncertainty))
        for center in centers:
            _target(pose, info, base, center, BENCH['tray']['pocket_diameter_m']/2, highest)
        offsets[key] = anchor.tolist()
        taught[slot] = centers.tolist()
    if np.all(np.abs(np.subtract(offsets['slot_a_origin'], offsets['slot_b_origin']))[:2]
              < [BENCH['tray']['width_m'], BENCH['tray']['depth_m']]):
        raise CalibrationError('Tray footprints overlap')
    # Keep unlabelled legacy captures reproducible under apply's exact comparison.
    profile = {'tray_profile': tray.name} if 'tray_profile' in m else {}
    return dict(**profile, status='candidate_only', marker=marker, workspace_offsets_m=offsets,
                vision=dict(conveyor_surface_z_m=belt, bearing_height_m=heights['608ZZ']),
                pick_top_z_m={part: belt+h for part, h in heights.items()},
                pockets_m=taught, tray_floor_m=floor, base_yaw_rad=yaw,
                measurement_uncertainty_m=uncertainty, checks=checks,
                marker_rms_px=pose.rms_px, marker_pixels=pose.marker_pixels.tolist(),
                camera=metadata(info))


def template(tray_profile=TEAM_PRINT):
    tray = profile_for(dict(tray_profile=tray_profile))
    return dict(tray_profile=tray.name, marker_side_m=None, marker_surface_z_m=None,
                marker_axes=None, measurement_uncertainty_m=None,
                conveyor_surface_z_m=None, tray_floor_m=None, pick_xy_m=[None]*2,
                bearing_heights_m={name: None for name in (*BENCH['bearings'], 'DUMMY_608')},
                camera_checks={name: [[None]*4 for _ in range(3)] for name in ('table', 'belt')},
                base_fit_m=[[None]*6 for _ in range(3)], base_check_m=[[None]*6],
                pockets_m={s: [[None]*3 for _ in range(6)] for s in SLOTS})


def _save_capture(folder, bgr, info, serial):
    ok, data = cv2.imencode('.png', bgr)
    if not ok:
        raise CalibrationError('Could not encode source image')
    record = dict(camera=metadata(info), serial=serial, sha256=sha256(data).hexdigest())
    dev_path(folder).mkdir(parents=True, exist_ok=False)
    with (folder/'source.png').open('xb') as stream:
        stream.write(data)
    dump(folder/'camera.json', record, exclusive=True)


def _fit(folder, measurements):
    meta = json.loads((folder/'camera.json').read_text())
    source = (folder/'source.png').read_bytes()
    if sha256(source).hexdigest() != meta['sha256']:
        raise CalibrationError('Frame and camera record differ')
    bgr = cv2.imdecode(np.frombuffer(source, np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        raise CalibrationError('Missing calibration image')
    data = meta['camera']
    sec, ns = divmod(data['stamp_ns'], 10**9)
    header = SimpleNamespace(frame_id=data['frame_id'], stamp=SimpleNamespace(sec=sec, nanosec=ns))
    readings = measurements.read_bytes()
    result = calibrate(bgr, SimpleNamespace(header=header, **data), json.loads(readings))
    result.update(source_sha256=meta['sha256'], serial=meta['serial'],
                  measurements_sha256=sha256(readings).hexdigest())
    return result


def _stage_config(path, profile, args):
    """Reproduce the reviewed fit, then copy only the measured fields into a new YAML."""
    if profile is None or path.suffix != '.yaml':
        raise CalibrationError('Supply --config and a new local --out file ending in .yaml')
    survey = dev_path(args.survey)
    folder = dev_path(args.capture or survey.parent/'frame')
    measurements = dev_path(args.measurements or survey.parent/'measurements.json')
    for name in ('camera.json', 'source.png'):
        dev_path(folder/name)
    candidate = json.loads(survey.read_text())
    fresh = _fit(folder, measurements)
    if (not isinstance(fresh['serial'], str) or not fresh['serial'].strip()
            or json.dumps(fresh, sort_keys=True, allow_nan=False)
            != json.dumps(candidate, sort_keys=True, allow_nan=False)):
        raise CalibrationError('Survey differs from the current measurements and capture')
    for section in ('workspace_offsets_m', 'vision'):
        profile[section].update(fresh[section])
    content = yaml.safe_dump(profile, sort_keys=False, allow_unicode=True)
    with path.open('x') as output:
        output.write(content)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path,
                        help='Local real/dev_test copy of the team configuration')
    commands = parser.add_subparsers(dest='command', required=True)
    blank = commands.add_parser('template')
    blank.add_argument('--tray-profile', choices=(TEAM_PRINT, SUCTION_V2), default=TEAM_PRINT)
    commands.add_parser('capture').add_argument('--serial', required=True)
    fit = commands.add_parser('fit')
    fit.add_argument('--capture', type=Path, required=True)
    fit.add_argument('--measurements', type=Path, required=True)
    apply = commands.add_parser('apply', help='Recheck the survey and stage a new local YAML')
    apply.add_argument('--survey', type=Path, required=True)
    apply.add_argument('--capture', type=Path, help='Default: frame/ next to the survey')
    apply.add_argument('--measurements', type=Path, help='Default: measurements.json next to the survey')
    parser.add_argument('--out', type=Path, required=True, help='New path inside logs/dev')
    args = parser.parse_args(argv)
    try:
        profile = None
        if args.config:
            from .field_host import activate
            profile = yaml.safe_load(args.config.read_text())
            activate(profile)
        path = dev_path(args.out)
        if args.command == 'apply':
            _stage_config(path, profile, args)
        elif args.command == 'capture':
            from .field_camera import D435i
            if path.exists() or not args.serial.strip():
                raise CalibrationError('Expected a serial number and a new capture directory')
            with D435i.from_team_config(args.serial) as camera:
                frame = camera.capture()
                bgr, info = frame.bgr_info()
                camera.check(frame)
                _save_capture(path, bgr, info, frame.serial)
        else:
            result = template(args.tray_profile) if args.command == 'template' else _fit(args.capture, args.measurements)
            dump(path, result, exclusive=True)
        print(path)
    except (KeyError, ValueError, TypeError, OSError, cv2.error, yaml.YAMLError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
