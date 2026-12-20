"""Replay both fixed-fixture carry commands offline. No ROS graph or simulator."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from audit_trial import check
from bearing_workcell.arm import joint_limits
from bearing_workcell.fixture import world
from bearing_workcell.hil_action import PARTS
from bearing_workcell.kinematics import _frames, _rotation, solve
from bearing_workcell.route_motion import RouteArm
from bearing_workcell.settings import ARM, BENCH, CFG, OFFSETS
from bearing_interfaces.action import PickPlace


H = BENCH['handoff']


def obstacles():
    """SDF boxes in the worktable frame. Enclose the inclined ramp in its AABB."""
    text = world(False, Path.cwd(), '608ZZ', suction=False, route_fixture=True, route_feed=True)
    boxes = []
    for model in ET.fromstring(text).findall('world/model'):
        name = model.get('name')
        pose = np.fromstring(model.findtext('pose', '0 0 0 0 0 0'), sep=' ')
        check(not pose[3:].any(), 'Unexpected model rotation')
        pose[2] -= OFFSETS['table_height_abs']
        if name == 'tread':
            pose[1] = OFFSETS['conveyor_pick_zone'][1]  # stopped position
        for link in model.findall('link'):
            check(link.find('pose') is None, 'Unexpected link offset')
            for obj in link.findall('collision'):
                size = obj.findtext('geometry/box/size')
                check(size is not None, 'Unexpected collision shape')
                half = np.fromstring(size, sep=' ')/2
                xyz = pose + np.fromstring(obj.findtext('pose', '0 0 0 0 0 0'), sep=' ')
                if xyz[3:5].any():
                    half = np.abs(_rotation(*xyz[3:])) @ half
                    xyz[5] = 0.
                boxes.append((name+'/'+obj.get('name'), xyz[:3], half, xyz[5]))
    return boxes


def interpolate(command, samples):
    """Cubic Hermite interpolation, retaining every controller knot and both endpoints."""
    check(command.joint_names == list(ARM), 'Unexpected joint order')
    knots = command.points
    times = np.array([p.time_from_start.sec+p.time_from_start.nanosec/1e9 for p in knots])
    check(times[0] == 0 and np.all(np.diff(times) > 0), 'Invalid trajectory times')
    q = np.array([p.positions for p in knots])
    v = np.array([p.velocities for p in knots])
    check(q.shape == v.shape == (len(times), len(ARM)) and np.isfinite([q, v]).all(),
          'Invalid command')
    stamps = np.union1d(times, np.linspace(0, times[-1], samples))
    i = np.clip(np.searchsorted(times, stamps)-1, 0, len(times)-2)
    duration = (times[i+1]-times[i])[:, None]
    u = (stamps-times[i])[:, None]/duration
    delta = q[i+1]-q[i]
    c2 = 3*delta-duration*(2*v[i]+v[i+1])
    c3 = -2*delta+duration*(v[i]+v[i+1])
    return q[i]+u*(duration*v[i]+u*(c2+u*c3))


def path(angles, *, rotation=False):
    """Batched URDF forward kinematics for the attachment point and cylinder axis."""
    pose = np.eye(4)
    pose[:3, :3] = _rotation(0, 0, BENCH['base_yaw_rad'])
    pose[:3, 3] = OFFSETS['so101_base']
    for transform, angle in zip(_frames()[0], angles[:, :-1].T, strict=True):
        turn = np.tile(np.eye(4), (len(angle), 1, 1))
        turn[:, 0, 0] = turn[:, 1, 1] = np.cos(angle)
        turn[:, 1, 0], turn[:, 0, 1] = np.sin(angle), -np.sin(angle)
        pose = pose @ transform @ turn
    return pose[:, :3, :] @ np.r_[H['tcp_m'], 1.], pose[:, :3, :3] if rotation else pose[:, :3, 2]


def clearance(points, axes, part, boxes):
    """Minimum vertical gap where horizontal footprints intersect. Bound slight tilt."""
    proxy = '608ZZ' if part == 'DUMMY_608' else part
    _, diameter, height, _ = BENCH['bearings'][proxy]
    tilt = np.linalg.norm(axes[:, :2], axis=1)
    radius = diameter/2 + height/2*tilt
    half = height/2*np.abs(axes[:, 2]) + diameter/2*tilt
    low, high = points[:, 2]-half, points[:, 2]+half
    best, obstacle = float('inf'), None
    bottom, top = low.min(), high.max()
    for name, centre, size, yaw in boxes:
        if max(bottom-centre[2], centre[2]-top)-size[2] >= best:
            continue
        # Lower bound eliminates tray walls once a closer obstacle is known.
        gap = np.maximum(low-centre[2]-size[2], centre[2]-size[2]-high)
        if gap.min() >= best:
            continue
        c, s = np.cos(yaw), np.sin(yaw)
        offset = (points[:, :2]-centre[:2]) @ np.array([[c, -s], [s, c]])
        outside = np.maximum(np.abs(offset)-size[:2], 0.)
        near = (outside**2).sum(axis=1) <= radius**2
        if near.any() and gap[near].min() < best:
            best, obstacle = float(gap[near].min()), name
    check(obstacle is not None, 'Missing supporting fixture')
    return best*1000, obstacle


def targets():
    from bearing_workcell.route_action import destination
    for slot in ('SLOT_A', 'SLOT_B', 'NG_ZONE'):
        for index in ([-1] if slot == 'NG_ZONE' else range(CFG['system']['tray_capacity'])):
            goal = PickPlace.Goal(part_type='608ZZ', pick_mode='DETERMINISTIC', target_slot=slot,
                                  pocket_idx=index, verdict='NG' if index < 0 else 'OK')
            x, y, _ = destination(goal)
            yield f'{slot}/{index}', solve(x, y, H['pre_place_m'], H['hold_rad'])


def audit(samples=501, sweep=False):
    check(samples >= 501, 'At least 501 command samples required')
    boxes = obstacles()
    arm = RouteArm.__new__(RouteArm)
    arm.limits = joint_limits()
    x, y, _ = OFFSETS['conveyor_pick_zone']
    offsets = [(0., 0.)]
    if sweep:
        angles = np.arange(8)*np.pi/4
        offsets.extend(BENCH['pick_tolerance_m']*np.column_stack((np.cos(angles), np.sin(angles))))
    summary = {}
    goals = list(targets())
    for label, planner in [('before', arm.planned_move), ('after', arm.planned_transfer)]:
        failed, cases = 0, 0
        minimum = float('inf')
        for dx, dy in offsets:
            arm.position = solve(x+dx, y+dy, H['lift_pose_m'], H['hold_rad'])
            for goal, target in goals:
                command, duration = planner(target)
                q = interpolate(command, samples)
                check(np.allclose(q[[0, -1]], [arm.position, target], atol=1e-8, rtol=0)
                      and np.allclose(q[:, -1], H['hold_rad']), 'Wrong endpoints or grip')
                points, axes = path(q)
                for part in PARTS:
                    gap, obstacle = clearance(points, axes, part, boxes)
                    cases += 1
                    failed += int(gap <= 0)
                    if gap < minimum:
                        minimum = gap
                        worst = dict(part=part, goal=goal, obstacle=obstacle,
                                     offset_mm=np.round(np.array([dx, dy])*1000, 3).tolist(),
                                     duration_s=round(duration, 4))
        summary[label] = dict(cases=cases, nonpositive=failed, min_vertical_gap_mm=round(minimum, 4),
                              worst=worst)
    return dict(**summary, samples=samples, starts=len(offsets), passed=minimum > 0,
                scope='Sampled attached cylinder against fixed SDF boxes on lift-to-preplace only. '
                      'Excludes descent, robot links, dynamic contacts and physical tolerances.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples', type=int, default=501)
    parser.add_argument('--sweep', action='store_true', help='Also sample eight stops on the pickup boundary')
    args = parser.parse_args()
    result = audit(args.samples, args.sweep)
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result['passed'] else 1)
