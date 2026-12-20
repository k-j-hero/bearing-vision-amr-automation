"""Replay printed-tray SO-101 trajectories in Gazebo, with no hardware I/O.

Link poses are kinematic, in worktable_marker_frame. Dimensions in metres.
Each gripper proxy bounds the STL in slabs normal to the finger's long axis.
"""
from functools import lru_cache
from math import ceil

import numpy as np

from bearing_workcell.arm import joint_limits
from bearing_workcell.kinematics import TCP, _frames, _rotation, solve
from bearing_workcell.route_motion import RouteArm
from bearing_workcell.settings import ARM, BENCH, OFFSETS, SHARE, model
from bearing_workcell.tray_policy import release_steps
from check_team_tray import meshes, transformed
from print_routes import NOMINAL, RELIEF, print_ticks

_LINKS = ('arm_shoulder', 'arm_upper', 'arm_lower', 'arm_wrist', 'arm_fixed', 'arm_moving')
_PLACE = ('carry', 'approach', 'insert', 'open', 'withdraw', 'raise')


def _slabs(triangles, axis):
    """Bounds in each slice, including triangle edges crossing both slice planes."""
    z = triangles[:, :, axis]
    cuts = z.min() + .001*np.array([0., .5, 1., 2., 3., 4., 5., 6., 8., 11., 15.,
                                   20., 25., 30., 40., 50., 55., 60., 65.])
    cuts = np.r_[cuts[cuts < z.max()], z.max()]
    for low, high in zip(cuts, cuts[1:]):
        section = triangles[(z.max(axis=1) >= low) & (z.min(axis=1) <= high)]
        depth = section[:, :, axis]
        pieces = [section[(depth >= low) & (depth <= high)]]
        for plane in (low, high):
            side = depth < plane
            i, j = np.where(side != np.roll(side, -1, axis=1))
            v = section[i, j]
            edge = section[i, (j+1) % 3]-v
            pieces.append(v + edge*((plane-v[:, axis])/edge[:, axis])[:, None])
        points = np.vstack(pieces)
        if len(points):
            yield points.min(axis=0), points.max(axis=0)


def _boxes(robot, joint):
    name = robot.find(f'joint[@name="{joint}"]/child').get('link')
    for node in robot.findall(f'link[@name="{name}"]/collision'):
        mesh = node.find('geometry/mesh')
        data = np.fromfile(SHARE/'models/so101'/mesh.get('filename'), offset=84, dtype=[
            ('n', '<f4', 3), ('xyz', '<f4', (3, 3)), ('tag', '<u2')])
        scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
        points = transformed(data['xyz']*scale, node.find('origin'))
        yield points.min(axis=(0, 1)), points.max(axis=(0, 1))


def _xyz(vector):
    return ' '.join(f'{x:.12g}' for x in vector)


@lru_cache(maxsize=2)
def arm_models(kinematic=False):
    """SDF for externally posed links. Static links need explicit pair queries."""
    robot = model()
    fixed, moving, _ = meshes()
    groups = [_boxes(robot, joint) for joint in ARM[:4]] + [_slabs(fixed, 2), _slabs(moving, 1)]
    result = []
    for name, boxes in zip(_LINKS, groups, strict=True):
        parts = []
        for idx, (low, high) in enumerate(boxes):
            if np.any(high <= low):
                raise ValueError('Invalid proxy box for '+name)
            parts.append(f'<collision name="section_{idx}"><pose>{_xyz((low+high)/2)} 0 0 0</pose>'
                         f'<geometry><box><size>{_xyz(high-low)}</size></box></geometry></collision>')
        if not parts:
            raise ValueError('Missing proxy for '+name)
        result.append(f'<model name="{name}"><static>{str(not kinematic).lower()}</static>'
                      f'<link name="link"><kinematic>{str(kinematic).lower()}</kinematic>'
                      '<gravity>false</gravity>' + ''.join(parts) + '</link></model>')
    return ''.join(result)


def _pick(case):
    """Start open at lift height. Move the fixed face into contact during closing."""
    x, y, belt = OFFSETS['conveyor_pick_zone']
    x -= case['bias_mm']*.001
    z = belt + BENCH['bearings'][case['spec']][2]/2
    high = BENCH['handoff']['lift_pose_m']
    q = case['hold_rad']
    opened = BENCH['handoff']['open_rad']
    arm = RouteArm.__new__(RouteArm)
    arm.limits = joint_limits()
    arm.position = solve(x+RELIEF*.001, y, high, opened)
    for phase, target, middle in (
            ('descend', solve(x+RELIEF*.001, y, z, opened),
             solve(x+RELIEF*.001, y, (z+high)/2, opened)),
            ('close', solve(x, y, z, q), None),
            ('lift', solve(x, y, high, q), solve(x, y, (z+high)/2, q))):
        cmd, _ = arm.planned_move(target) if middle is None else arm.planned_descent(middle, target)
        yield dict(phase=phase, knots=[dict(t_ns=p.time_from_start.sec*10**9+p.time_from_start.nanosec,
                                          q_rad=p.positions, velocity_rad_s=p.velocities)
                                     for p in cmd.points])
        arm.position = target


def _samples(path, dt, *, tick_diameter=None):
    """Hermite replay on a fixed physics grid, stretching each phase by <1 step."""
    phases, chunks = [], []
    previous = None
    for segment in path:
        knots = segment['knots']
        t = np.array([k['t_ns'] for k in knots])*1e-9
        q = np.array([k['q_rad'] for k in knots], dtype=float)
        v = np.array([k['velocity_rad_s'] for k in knots], dtype=float)
        if (len(t) < 2 or t[0] != 0 or not np.all(np.diff(t) > 0) or q.shape != (len(t), len(ARM))
                or v.shape != q.shape or not np.isfinite([q, v]).all()
                or (previous is not None and not np.allclose(previous, q[0], atol=1e-10, rtol=0))):
            raise ValueError('Invalid or discontinuous trajectory')
        previous = q[-1]
        stamps = np.linspace(0., t[-1], ceil(t[-1]/dt)+1)
        i = np.maximum(np.searchsorted(t, stamps)-1, 0)
        span = np.diff(t)[i, None]
        u = (stamps-t[i])[:, None]/span
        d = q[i+1]-q[i]
        a = 3*d-span*(2*v[i]+v[i+1])
        b = -2*d+span*(v[i]+v[i+1])
        points = q[i]+u*(span*v[i]+u*(a+u*b))
        if tick_diameter is not None:
            points = print_ticks(points, segment['phase'], tick_diameter)
        chunks.append(points[int(bool(chunks)):])
        phases.extend([segment['phase']]*len(chunks[-1]))
    return phases, np.vstack(chunks)


def _poses(matrix):
    """XYZ and wxyz quaternion. Use the largest diagonal for stability near pi."""
    a, b, c = matrix[:, 0, :3].T
    d, e, f = matrix[:, 1, :3].T
    g, h, i = matrix[:, 2, :3].T
    cross = np.array([[1+a+e+i, h-f, c-g, d-b], [h-f, 1+a-e-i, b+d, c+g],
                      [c-g, b+d, 1-a+e-i, f+h], [d-b, c+g, f+h, 1-a-e+i]])
    index = np.argmax(cross.diagonal(), axis=1)
    quat = cross[index, :, np.arange(len(index))]
    quat /= np.linalg.norm(quat, axis=1, keepdims=True)
    return np.column_stack((matrix[:, :3, 3], quat))


@lru_cache(maxsize=1)
def _hinge():
    origin = model().find('joint[@name="gripper"]/origin')
    frame = np.eye(4)
    frame[:3, :3] = _rotation(*map(float, origin.get('rpy').split()))
    frame[:3, 3] = np.fromstring(origin.get('xyz'), sep=' ')
    return frame


def generate(case, dt=.001, ticks=False):
    """Return stage labels and worktable poses per step. Payload is the grip frame."""
    if not 0 < dt or not np.isfinite(dt) or tuple(s['phase'] for s in case['path']) != _PLACE:
        raise ValueError('Expected positive dt and a complete printed-tray route')
    phases, q = _samples([*_pick(case), *case['path']], dt,
                         tick_diameter=NOMINAL[case['spec']] if ticks else None)
    k = phases.index('open')
    hold = release_steps(dt)
    phases[k:k] = ['hold']*hold
    q = np.vstack((q[:k], np.repeat(q[k-1:k], hold, axis=0), q[k:]))
    base = np.eye(4)
    base[:3, :3] = _rotation(0, 0, BENCH['base_yaw_rad'])
    base[:3, 3] = OFFSETS['so101_base']
    poses = {}
    for name, frame, angle in zip(_LINKS, [*_frames()[0], _hinge()], q.T, strict=True):
        turn = np.tile(np.eye(4), (len(q), 1, 1))
        turn[:, 0, 0] = turn[:, 1, 1] = np.cos(angle)
        turn[:, 1, 0], turn[:, 0, 1] = np.sin(angle), -np.sin(angle)
        base = base @ frame @ turn
        poses[name] = _poses(base)
    grip = poses['arm_fixed'].copy()
    axis = TCP.copy()
    axis[0] -= case['bias_mm']*.001
    # Use the full wrist rotation for the eccentric centre, including during lift.
    w = grip[:, 3]
    u = grip[:, 4:]
    vector = np.cross(u, axis)
    grip[:, :3] += axis+2*(w[:, None]*vector+np.cross(u, vector))
    poses['payload'] = grip
    return phases, poses
