"""SO-101 collision surfaces from the installed URDF, in metres."""
from functools import lru_cache

import numpy as np

from .kinematics import TCP, _rotation
from .settings import SHARE, model


def transformed(points, origin):
    angles = np.fromstring(origin.get('rpy'), sep=' ')
    shift = np.fromstring(origin.get('xyz'), sep=' ')
    return points @ _rotation(*angles).T + shift


def meshes():
    robot = model()
    files = {}
    for name in ('gripper_link', 'moving_jaw_so101_v1_link'):
        faces = []
        for shape in robot.findall(f'link[@name="{name}"]/collision'):
            mesh = shape.find('geometry/mesh')
            path = SHARE/'models/so101'/mesh.get('filename')
            raw = path.read_bytes()
            count = int.from_bytes(raw[80:84], 'little')
            data = np.frombuffer(raw, offset=84, dtype=[
                ('n', '<f4', 3), ('xyz', '<f4', (3, 3)), ('tag', '<u2')])
            if not count or count != len(data) or not np.isfinite(data['xyz']).all():
                raise ValueError(f'Invalid collision mesh: {path.name}')
            scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
            faces.append(transformed(data['xyz']*scale, shape.find('origin')))
        files[name] = np.concatenate(faces)
    hinge = robot.find('joint[@name="gripper"]')
    if hinge.find('axis').get('xyz') != '0 0 1':
        raise ValueError('Expected SO-101 Z hinge')
    return files['gripper_link'], files['moving_jaw_so101_v1_link'], hinge.find('origin')


def under(tris, z):
    """Vertices of each triangle clipped at z. Include crossings on long edges."""
    tri = tris[tris[:, :, 2].min(axis=1) <= z]
    low = tri[:, :, 2] <= z
    face, index = np.where(low != np.roll(low, -1, axis=1))
    a = tri[face, index]
    v = tri[face, (index+1) % 3] - a
    return np.vstack((tri[low], a + v*((z-a[:, 2])/v[:, 2])[:, None]))


# A vertex (x, y, z) under the wall top H satisfies x <= (x - k*z) + k*H.
# A positive slope avoids charging the wrist's full width at the fingertip.
# Any nonnegative k gives a conservative bound. Check both signs of both axes.
SLOPE = .4
NORMALS = np.array([[1., 0., -SLOPE], [-1., 0., -SLOPE],
                    [0., 1., -SLOPE], [0., -1., -SLOPE]])


@lru_cache(maxsize=16)
def jaw_support(low, high):
    """Upper bounds for +/-X and +/-Y minus slope*Z about the TCP, in metres.

    Each triangle has its extremum at a vertex for a fixed opening. As the
    hinge rotates, a projected vertex follows a*cos(q) + b*sin(q) + c. Check
    the endpoints and all interior maxima, including while opening in place.
    """
    if not -np.pi <= low <= high <= np.pi:
        raise ValueError('Invalid gripper angle range')
    fixed, moving, hinge = meshes()
    fixed = fixed.reshape(-1, 3)-TCP
    x, y, z = moving.reshape(-1, 3).T
    rot = _rotation(*map(float, hinge.get('rpy').split()))
    shift = np.fromstring(hinge.get('xyz'), sep=' ')-TCP
    limits = []
    for normal in NORMALS:
        u, v, w = normal @ rot
        a, b = u*x+v*y, v*x-u*y
        phase = np.arctan2(b, a)
        ends = np.maximum(a*np.cos(low)+b*np.sin(low), a*np.cos(high)+b*np.sin(high))
        swept = np.where((low <= phase) & (phase <= high), np.hypot(a, b), ends)
        limits.append(max(np.max(fixed @ normal), np.max(swept+w*z)+normal @ shift))
    radius = max(np.linalg.norm(fixed, axis=1).max(),
                 np.linalg.norm(shift)+np.linalg.norm(moving, axis=2).max())
    # Either vertical wrist orientation may be taught along the slot's X axis.
    return np.repeat(np.max(np.reshape(limits, (2, 2)), axis=1), 2), float(radius)
