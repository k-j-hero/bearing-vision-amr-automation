"""Offline static line-of-sight check of an SO-101 park pose in the fixed Gazebo cell."""
import argparse
from functools import lru_cache
import json
from math import tan
from types import SimpleNamespace

import cv2
import numpy as np

from audit_trial import check
from bearing_workcell.kinematics import _rotation, forward
from bearing_workcell.overhead import project
from bearing_workcell.settings import ARM, BENCH, OFFSETS, SHARE, VISION, model, resolution
from bearing_workcell.tray import T, TrayProfile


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


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--candidate', type=float, nargs=len(ARM), required=True)
    args = parser.parse_args()
    try:
        result = compare(args.candidate)
    except ValueError as exc:
        result = dict(passed=False, reason=str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result['passed'] else 1)
