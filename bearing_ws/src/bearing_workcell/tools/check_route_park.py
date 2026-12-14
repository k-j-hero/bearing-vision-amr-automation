"""Offline static line-of-sight check of an SO-101 park pose in the fixed Gazebo cell."""
import argparse
from functools import lru_cache
import json
from math import tan
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from audit_trial import check
from bearing_workcell.calibration import marker_corners
from bearing_workcell.fixture import world
from bearing_workcell.kinematics import _rotation, forward
from bearing_workcell.overhead import project
from bearing_workcell.settings import ARM, BENCH, OFFSETS, SHARE, VISION, model, resolution
from bearing_workcell.tray import T, TrayProfile


DISTAL = ('wrist_link', 'gripper_link', 'moving_jaw_so101_v1_link')


def check_park_frame(bgr, camera, previous_stamp):
    """Require a new native frame with the configured worktable marker."""
    width, height = resolution(False)
    check(camera['stamp_ns'] > previous_stamp, 'Stale park image')
    check(camera['frame_id'] == 'camera_d435i_optical_frame'
          and (camera['width'], camera['height']) == (width, height)
          and bgr.shape == (height, width, 3), 'Wrong park camera or resolution')
    marker_corners(bgr)  # Raises CalibrationError on absent or ambiguous markers.


def transform(xyz, rpy):
    matrix = np.eye(4)
    matrix[:3, :3] = _rotation(*rpy)
    matrix[:3, 3] = xyz
    return matrix


def origin(element):
    return transform(*(np.fromstring(element.find('origin').get(k), sep=' ') for k in ('xyz', 'rpy')))


@lru_cache(maxsize=None)
def vertices(name):
    """Read the unscaled binary STL visuals shipped with the calibrated URDF."""
    link = model().find(f"link[@name='{name}']")
    clouds = []
    for visual in link.findall('visual'):
        mesh = visual.find('geometry/mesh')
        check(mesh is not None and 'scale' not in mesh.attrib, 'Unexpected SO-101 mesh')
        raw = (SHARE/'models/so101'/mesh.get('filename')).read_bytes()
        count = int.from_bytes(raw[80:84], 'little')
        check(count and len(raw) == 84 + 50*count, 'Invalid binary STL')
        triangles = np.frombuffer(raw, dtype=[('normal', '<3f4'), ('xyz', '<9f4'), ('attr', '<u2')], offset=84)
        xyz = np.unique(triangles['xyz'].reshape(-1, 3), axis=0)
        clouds.append(np.c_[xyz, np.ones(len(xyz))] @ origin(visual).T)
    return np.concatenate(clouds)


def pose(angles):
    q = np.asarray(angles, dtype=float)
    check(q.shape == (len(ARM),) and np.isfinite(q).all(), 'Expected six finite joint angles')
    robot = model()
    base = transform(OFFSETS['so101_base'], (0, 0, BENCH['base_yaw_rad']))
    chain = base
    link = 'base_link'
    points = {link: (vertices(link) @ base.T)[:, :3]}
    for name, angle in zip(ARM, q):
        joint = robot.find(f"joint[@name='{name}']")
        limits = joint.find('limit')
        check(float(limits.get('lower')) <= angle <= float(limits.get('upper')), 'Joint limit: '+name)
        check(joint.find('parent').get('link') == link and joint.find('axis').get('xyz') == '0 0 1',
              'Unexpected SO-101 kinematic chain')
        link = joint.find('child').get('link')
        chain = chain @ origin(joint) @ transform((0, 0, 0), (0, 0, angle))
        points[link] = (vertices(link) @ chain.T)[:, :3]
    tcp = (base @ np.r_[forward(q[:-1])[0], 1])[:3]
    return tcp, points


def separation(hull, centre, side):
    """Separating-axis gap for a square and a projected convex link, in plane units."""
    edges = np.roll(hull, -1, axis=0) - hull
    normals = edges[:, ::-1]*[1, -1]
    axes = np.vstack((np.eye(2), normals/np.linalg.norm(normals, axis=1, keepdims=True)))
    span = (hull-centre) @ axes.T
    return float(np.max(np.maximum(span.min(0), -span.max(0)) - side/2*np.abs(axes).sum(1)))


def regions():
    x, y, z = OFFSETS['conveyor_pick_zone']
    yield 'inspection', (x, y, z+VISION['bearing_height_m']/2), BENCH['inspection']['roi_m']
    yield 'marker', (0, 0, BENCH['marker_surface_z_m']), BENCH['marker_side_m']
    for slot in ('slot_a', 'slot_b'):
        x, y, z = OFFSETS[slot+'_origin']
        for dx, dy in TrayProfile.TEAM.pockets():
            yield slot, (x+dx, y+dy, z+T['floor_m']+VISION['bearing_height_m']), T['pocket_diameter_m']


def frame_margin(centre, width, length):
    """Signed margin to nearest image boundary for a tabletop-aligned rectangle."""
    w, h = resolution(False)
    f = w/(2*tan(BENCH['camera_hfov_rad']/2))
    info = SimpleNamespace(width=w, height=h, k=[f, 0., 0., 0., f])
    x, y, z = centre
    corners = np.array([project((x+i*width/2, y+j*length/2, z), info)
                        for i in (-1, 1) for j in (-1, 1)])
    return float(min(corners.min(), ([w-1, h-1]-corners).min()))


def evaluate(angles):
    tcp, points = pose(angles)
    camera = np.array(OFFSETS['camera_d435i'])
    hulls = []
    for xyz in points.values():
        check(np.isfinite(xyz).all() and np.all(xyz[:, 2] < camera[2]), 'Invalid projected mesh')
        rays = (xyz[:, :2]-camera[:2])/(camera[2]-xyz[:, 2:3])
        hulls.append(cv2.convexHull(rays.astype(np.float32)).reshape(-1, 2))
    gaps = {}
    for label, centre, side in regions():
        check(frame_margin(centre, side, side) > 0, 'Outside camera frame: '+label)
        gap = min(separation(hull*(camera[2]-centre[2]), centre[:2]-camera[:2], side) for hull in hulls)
        check(gap > 0, 'Projected arm obscures '+label)
        gaps[label] = min(gaps.get(label, float('inf')), gap*1000)
    low = min(points[k][:, 2].min() for k in ('wrist_link', 'gripper_link', 'moving_jaw_so101_v1_link'))
    check(min(tcp[2], low) >= BENCH['handoff']['lift_pose_m'], 'Insufficient parked tool height')
    check(angles[-1] >= BENCH['handoff']['open_rad'], 'Closed parked gripper')
    return dict(angles_rad=list(angles), tcp_mm=(tcp*1000).round(3).tolist(),
                min_wrist_jaw_z_mm=round(float(low)*1000, 3),
                projected_gap_mm={k: round(v, 3) for k, v in gaps.items()})


def compare(candidate):
    x, y, z = OFFSETS['conveyor_pick_zone']
    length = BENCH['belt_length_m']
    belt = (x, y-length/2+BENCH['belt_end_margin_m'], z)
    return dict(reference=evaluate(BENCH['park_rad']), candidate=evaluate(candidate),
                full_belt_in_frame=frame_margin(belt, BENCH['belt_width_m'], length) >= 0,
                scope='Nominal parked visuals and fixed targets only. No path, contact or physical camera test.',
                passed=True)


def raster_gap(pixels, size):
    """Signed separating-axis gap between a projected link and the full raster.

    Pixel centres span [0, width-1]. Include the outer half pixel on each edge.
    A link crossing even one edge cannot pass just because its vertices are outside.
    """
    size = np.asarray(size, dtype=float)
    points = np.asarray(pixels, dtype=float) - (size-1)/2
    # OpenCV finds potential axes in float32. Recheck the strongest axis using
    # every original float64 point so rounding cannot hide a protruding tip.
    indices = cv2.convexHull(points.astype(np.float32), returnPoints=False).ravel()
    hull = points[indices]
    edges = np.roll(hull, -1, axis=0) - hull
    normals = edges[:, ::-1]*[1, -1]
    lengths = np.linalg.norm(normals, axis=1)
    check(len(hull) >= 3 and np.all(lengths > 0), 'Degenerate projected link')
    axes = np.vstack((np.eye(2), normals/lengths[:, None]))
    span = hull @ axes.T
    radius = np.abs(axes) @ (size/2)
    best = np.argmax(np.maximum(span.min(0), -span.max(0))-radius)
    full = np.einsum('ij,j->i', points, axes[best])
    return float(max(full.min(), -full.max())-radius[best])


@lru_cache(maxsize=1)
def ng_plate():
    """Read the entire reject plate footprint from the same fixed fixture SDF."""
    text = world(False, Path.cwd(), '608ZZ', suction=False, route_fixture=True, route_feed=True)
    ng = ET.fromstring(text).find("world/model[@name='test_cell']/link/visual[@name='ng']")
    xyz = np.fromstring(ng.findtext('pose'), sep=' ')
    width, length, height = np.fromstring(ng.findtext('geometry/box/size'), sep=' ')
    check(not xyz[3:].any(), 'Unexpected NG plate orientation')
    return (xyz[0], xyz[1], xyz[2]+height/2-OFFSETS['table_height_abs']), (width, length)


def frustum(angles, *, camera_delta_m=(0., 0., 0.)):
    """Screen all visual meshes against the nominal native RGB field of view.

    Camera offsets are tabletop translations only. The fixed base and proximal
    links remain in the scene; score the wrist and both jaws separately.
    """
    delta = np.asarray(camera_delta_m, dtype=float)
    check(delta.shape == (3,) and np.isfinite(delta).all(), 'Expected a finite camera offset')
    size = np.asarray(resolution(False))
    w, h = size.tolist()
    f = w/(2*tan(BENCH['camera_hfov_rad']/2))
    info = SimpleNamespace(width=w, height=h, k=[f, 0., 0., 0., f])
    camera = np.asarray(OFFSETS['camera_d435i']) + delta
    tcp, links = pose(angles)
    margins, visible, hulls = {}, [], []
    for name, xyz in links.items():
        check(np.isfinite(xyz).all() and np.all(xyz[:, 2] < camera[2]), 'Invalid projected mesh')
        uv = project((xyz-delta).T, info).T
        margins[name] = raster_gap(uv, size)
        if np.any(((uv >= -.5) & (uv <= size-.5)).all(axis=1)):
            visible.append(name)
        rays = (xyz[:, :2]-camera[:2])/(camera[2]-xyz[:, 2:3])
        hulls.append(cv2.convexHull(rays.astype(np.float32)).reshape(-1, 2))
    targets = [(key, centre, (side, side)) for key, centre, side in regions()]
    targets.append(('ng_zone', *ng_plate()))
    frames, gaps = {}, {}
    for key, centre, sides in targets:
        margin = frame_margin(np.asarray(centre)-delta, *sides)
        frames[key] = min(frames.get(key, float('inf')), margin)
        # Express each viewing cone on the target's plane, then scale both
        # axes by the rectangular footprint to reuse the square SAT check.
        gap = min(separation(hull*(camera[2]-centre[2])/sides,
                             (centre[:2]-camera[:2])/sides, 1.) for hull in hulls)
        gaps[key] = min(gaps.get(key, float('inf')), gap)
    minimum = min(margins[name] for name in DISTAL)
    targets_clear = min(*gaps.values(), *frames.values()) > 0
    return dict(distal_clear=minimum > 0, min_distal_px=minimum, link_margins_px=margins,
                whole_arm_clear=min(margins.values()) > 0, links_with_vertices_in_frame=visible,
                resolution_px=[w, h], camera_delta_m=delta.tolist(), target_frame_px=frames,
                targets_clear=targets_clear, tcp_mm=(tcp*1000).tolist(),
                passed=minimum > 0 and targets_clear)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--candidate', type=float, nargs=len(ARM), required=True)
    parser.add_argument('--frustum', action='store_true', help='Require entire wrist and jaws outside the RGB raster')
    parser.add_argument('--camera-delta-m', type=float, nargs=3, metavar=('DX', 'DY', 'DZ'))
    args = parser.parse_args()
    if args.camera_delta_m is not None and not args.frustum:
        parser.error('--camera-delta-m requires --frustum')
    try:
        result = compare(args.candidate)
        if args.frustum:
            result['frustum'] = frustum(args.candidate, camera_delta_m=args.camera_delta_m or (0., 0., 0.))
            result['passed'] = result['frustum']['passed']
    except ValueError as exc:
        result = dict(passed=False, reason=str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result['passed'] else 1)
