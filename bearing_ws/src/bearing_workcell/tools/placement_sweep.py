"""Offline 608ZZ installation sensitivity, one axis at a time. No ROS or actuation.

From the project root, source .vscode/part-a.bash then run
python bearing_ws/src/bearing_workcell/tools/placement_sweep.py logs/dev/placement.json

Compare a stale pose and nominal fixtures with a freshly fitted marker plus
independently surveyed fixture datums. No true offset enters the corrected
planner. The same observed bearing is used for both. Survey pixels are synthetic
and unobstructed. Stop jitter never moves the fixed belt datum. Read the reasons,
including the original fixture guards, before interpreting TCP residuals.
"""
import argparse
from functools import lru_cache
import json
from math import cos, radians, sin, tan
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

from bearing_workcell.calibration import Calibration, CalibrationError
from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.kinematics import forward, solve
from bearing_workcell.settings import BENCH, CFG, OFFSETS, VISION, resolution
from bearing_workcell.tray import T, TrayProfile

# docs/08 F-A07, F-A14. The fixture's physical radial clearance is stricter.
CAL_MM, POCKET_MM = 1.5, 2.
_, OD, HEIGHT, _ = BENCH['bearings']['608ZZ']
GAP = (T['pocket_diameter_m'] - OD)/2
H = BENCH['handoff']
SLOTS = ('slot_a_origin', 'slot_b_origin')
BELT = np.array(OFFSETS['conveyor_pick_zone'])
BASE = np.array(OFFSETS['so101_base'])
AXES = dict(zip('xyz', np.eye(3)))
SCHEDULE = {
    'camera_height_mm': ('z', (10, 20, 30)),
    'camera_tilt_deg': ('xy', (1, 3, 5)),
    'conveyor_mm': ('xy', (5, 10, 20)),
    'base_mm': ('xy', (5, 10)),
    'tray_mm': ('xy', (2, 5, 10)),
    'stop_mm': ('y', (1, 3, 5)),
}


def cases():
    yield 'nominal', '-', 0
    for factor, (axes, values) in SCHEDULE.items():
        for axis in axes:
            for magnitude in values:
                for sign in (-1, 1):
                    yield factor, axis, sign*magnitude


def camera(height=0., tilt=(0., 0., 0.)):
    """Independent pinhole generation. Tilt is a rotation about a table axis at the lens."""
    w, h = resolution(False)
    f = w/(2*tan(BENCH['camera_hfov_rad']/2))
    k = np.array([[f, 0., (w-1)/2], [0., f, (h-1)/2], [0., 0., 1.]])
    origin = np.array(OFFSETS['camera_d435i']) + [0., 0., height]
    yaw = BENCH['camera_yaw_rad']
    s, c = sin(yaw), cos(yaw)
    optical = np.array([[s, -c, 0.], [-c, -s, 0.], [0., 0., -1.]])
    rotation = optical @ cv2.Rodrigues(np.asarray(tilt, float))[0].T

    def project(points):
        uvw = (np.asarray(points) - origin) @ rotation.T @ k.T
        if np.any(uvw[..., 2] <= 0):
            raise CalibrationError('Behind camera')
        return uvw[..., :2]/uvw[..., 2:]

    return SimpleNamespace(width=w, height=h, k=k.ravel(), d=[]), project


def marker():
    h, z = BENCH['marker_side_m']/2, BENCH['marker_surface_z_m']
    return np.array([[-h, -h, z], [-h, h, z], [h, h, z], [h, -h, z]])


def sample(pixels, step_px, info, label):
    if step_px:
        pixels = np.rint(pixels/step_px)*step_px
    if np.any(pixels < 0) or np.any(pixels >= [info.width, info.height]):
        raise CalibrationError(f'{label} outside camera field')
    return pixels


def roi_contains(pose, zone, rim_pixels, info):
    """Match the full inspection window and check both circular silhouette edges."""
    centre = zone + [0., 0., VISION['bearing_height_m']/2]
    xy = np.rint(pose.project(centre))
    half = round(pose.scale_at(centre)*BENCH['inspection']['roi_m']/2)
    lo, hi = xy-half, xy+half
    return bool(np.all(lo >= 0) and np.all(hi <= [info.width, info.height])
                and np.all(rim_pixels >= lo) and np.all(rim_pixels < hi))


@lru_cache(maxsize=2048)
def fk(x, y, z, grip):
    # solve() is bound to the nominal base. Convert FK back to table axes
    # relative to the mount before translating by the physical base position.
    q = solve(x, y, z, grip)
    tcp, _ = forward(q[:-1])
    a = BENCH['base_yaw_rad']
    return np.array([[cos(a), -sin(a), 0.], [sin(a), cos(a), 0.], [0., 0., 1.]]) @ tcp


def tcp_check(target, truth, base_est, base_true, approach_z):
    """Check pre-position and low waypoint, not contact physics or path collision."""
    corrected = target - (base_est - BASE)
    try:
        fk(*corrected[:2], approach_z, H['open_rad'])
        tcp = fk(*corrected, H['hold_rad']) + base_true
    except ValueError as exc:
        return dict(ik_error=str(exc), tcp_xy_mm=None)
    return dict(tcp_xy_mm=float(1000*np.linalg.norm((tcp-truth)[:2])),
                tcp_delta_mm=((tcp-truth)*1000).tolist())


def evaluate(factor, axis, value, step_px=.25):
    if (factor, axis, value) not in cases() or not 0 <= step_px <= 1:
        raise ValueError('Unknown installation case or invalid pixel quantization')

    def shift(key):
        if key != factor:
            return np.zeros(3)
        return AXES[axis]*(radians(value) if key.endswith('_deg') else value/1000)

    info, render = camera(shift('camera_height_mm')[2], shift('camera_tilt_deg'))
    _, fixed = camera()
    base = BASE + shift('base_mm')
    belt = BELT + shift('conveyor_mm')
    tray_shift = shift('tray_mm')
    pick = belt + shift('stop_mm') + [0., 0., HEIGHT/2]
    # Two virtual survey points across the belt, upstream from the stop.
    upstream = np.array([0., BENCH['belt_end_margin_m']-BENCH['belt_length_m']/2, 0.])
    edges = np.array([[-1., 0., 0.], [1., 0., 0.]])*BENCH['belt_width_m']/2
    angle = np.linspace(0., 2*np.pi, 96, endpoint=False)
    ring = np.stack((OD/2*np.cos(angle), OD/2*np.sin(angle), np.zeros_like(angle)), axis=1)
    rim_pixels = render(pick + np.vstack((ring+[0., 0., HEIGHT/2], ring-[0., 0., HEIGHT/2])))

    def observe(points, label):
        return sample(render(points), step_px, info, label)

    def measure(reteach):
        # Apply identical pixel quantization to the stored and current marker.
        corners = sample((render if reteach else fixed)(marker()), step_px, info, 'marker')
        pose = Calibration.from_corners(corners, info)
        centre = pose.intersect(observe(pick, 'bearing'), BELT[2]+HEIGHT/2)
        base_est = pose.intersect(observe(base, 'base'), BASE[2]) if reteach else BASE
        zone = BELT
        if reteach:
            points = pose.intersect(observe(belt + upstream + edges, 'belt edge'), BELT[2])
            zone = points.mean(0) - upstream
        pick_error = float(1000*np.linalg.norm(centre-pick))
        offset = float(np.linalg.norm((centre-zone)[:2]))
        # Diagnostic counterfactuals even when the inspection ROI or stop guard blocks.
        pick_fk = tcp_check(centre, pick, base_est, base, H['lift_pose_m'])
        measured_shift = dict(base=((base_est-BASE)*1000).tolist(), belt=((zone-BELT)*1000).tolist())
        results = []
        for key in SLOTS:
            nominal = np.array(OFFSETS[key])
            actual = nominal + tray_shift
            taught = pose.intersect(observe(actual, key), nominal[2]) if reteach else nominal
            measured_shift[key] = ((taught-nominal)*1000).tolist()
            for index, (x, y) in enumerate(TrayProfile.TEAM.pockets()):
                # Held-out targets on the table plane, independent of the centre survey.
                datum = actual + [x, y, 0.]
                observed = pose.intersect(observe(datum, f'{key}/{index}'), nominal[2])
                drop = [x, y, T['floor_m'] + HEIGHT/2 + H['drop_clearance_m']]
                result = tcp_check(taught+drop, actual+drop, base_est, base, H['pre_place_m'])
                results.append(dict(slot=key, pocket_idx=index,
                                    table_error_mm=float(1000*np.linalg.norm(observed-datum)),
                                    **result))
        roi = roi_contains(pose, zone, rim_pixels, info)
        table_error = max(row['table_error_mm'] for row in results)
        reachable = [row['tcp_xy_mm'] for row in results if row['tcp_xy_mm'] is not None]
        worst = max(reachable, default=None)
        blocked = []
        if not roi:
            blocked.append('incomplete_inspection_roi')
        if max(table_error, pick_error) >= CAL_MM:
            blocked.append('calibration_residual')
        if offset > BENCH['pick_tolerance_m']:
            blocked.append('stop_window')
        if pick_fk['tcp_xy_mm'] is None or len(reachable) != len(results):
            blocked.append('ik_unreachable')
        if pick_fk['tcp_xy_mm'] is not None and pick_fk['tcp_xy_mm'] > BENCH['pick_tolerance_m']*1000:
            blocked.append('pick_tcp_offset')
        if worst is not None and worst >= POCKET_MM:
            blocked.append('pocket_tcp_offset')
        if worst is not None and worst >= GAP*1000:
            blocked.append('insufficient_radial_clearance')
        # Original shared offsets are never changed. Re-teaching is hypothetical.
        return dict(marker_rms_px=pose.rms_px, pick_error_mm=pick_error,
                    table_max_mm=table_error, stop_offset_mm=1000*offset, full_roi=roi,
                    stop_margin_mm=1000*(BENCH['pick_tolerance_m']-offset),
                    planner_offset_mm=measured_shift,
                    fixed_stop_window=bool(np.linalg.norm((centre-BELT)[:2])
                                           <= BENCH['pick_tolerance_m']),
                    fixed_grid_window=bool(np.linalg.norm(tray_shift) < GAP),
                    pick=pick_fk, pocket_reachable=len(reachable), max_release_tcp_xy_mm=worst,
                    pockets=results, geometry_blocks=blocked)

    row = dict(factor=factor, axis=axis, value=value,
               true_stop_error_mm=float(1000*np.linalg.norm((pick-belt)[:2])))
    for label in ('before', 'after'):
        try:
            row[label] = measure(label == 'after')
        except CalibrationError as exc:
            row[label] = dict(geometry_blocks=['missing_observation'], observation_error=str(exc))
    return row


def report(path, step_px):
    if CFG['system']['mode'] != 'sim' or not 0 <= step_px <= 1:
        raise ValueError('Use sim with pixel step in [0, 1], zero for ideal pixels')
    path = dev_path(path)
    if path.suffix != '.json' or path.exists():
        raise ValueError('Choose a new .json path in logs/dev')
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = [evaluate(*case, step_px=step_px) for case in cases()]
    totals = {}
    for key in ('nominal', *SCHEDULE):
        group = [row for row in rows if row['factor'] == key]
        totals[key] = dict(cases=len(group), **{
            label+'_blocked': sum(bool(row[label]['geometry_blocks']) for row in group)
            for label in ('before', 'after')})
    payload = dict(
        scope='Offline pinhole and waypoint geometry only. No image detection, motion, grip or seating.',
        comparison='Stale nominal pose vs fresh PnP and synthetic base, upstream belt and tray centre surveys.',
        limits='Known planes and intrinsics. Unoccluded datums. No deflection, carry slip or collision model.',
        axes='Table X/Y tilts about the lens. Tray shift applied to both grids. Stop error along belt Y.',
        interpretation='Blocked rows include hypothetical FK. Fixed windows use unchanged fixture offsets.',
        part='608ZZ', frame='worktable_marker_frame', image_px=resolution(False),
        pixel_quantization_px=step_px, stop_window_mm=BENCH['pick_tolerance_m']*1000,
        calibration_limit_mm=CAL_MM, tcp_limit_mm=POCKET_MM, radial_gap_mm=GAP*1000,
        cases=len(rows), summary=totals, rows=rows)
    dump(path, payload, exclusive=True)
    return totals


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--pixel-step-px', type=float, default=.25,
                        help='Synthetic coordinate quantization, 0 for ideal subpixel observations')
    args = parser.parse_args()
    print(json.dumps(report(args.output, args.pixel_step_px), indent=2))
