"""Procedural test geometry. Distances are metres, incl. binary STL vertices."""
from math import cos, pi, sin
import struct
import xml.etree.ElementTree as ET

from .settings import BENCH, OFFSETS, bearing_position


NG_PLATE_HEIGHT_M = 0.010


def vec(values):
    return ' '.join(map(str, values))


def tag(parent, name, value):
    ET.SubElement(parent, name).text = str(value)


def shape(link, name, xyz, size, color, solid=True, rpy=(0, 0, 0)):
    for kind in (('visual', 'collision') if solid else ('visual',)):
        obj = ET.SubElement(link, kind, name=name)
        tag(obj, 'pose', vec((*xyz, *rpy)))
        geo = ET.SubElement(obj, 'geometry')
        if isinstance(size, str):
            tag(ET.SubElement(geo, 'mesh'), 'uri', size)
        elif len(size) == 3:
            tag(ET.SubElement(geo, 'box'), 'size', vec(size))
        else:
            cylinder = ET.SubElement(geo, 'cylinder')
            tag(cylinder, 'radius', size[0])
            tag(cylinder, 'length', size[1])
        if kind == 'visual':
            material = ET.SubElement(obj, 'material')
            for key in ('ambient', 'diffuse'):
                tag(material, key, color + ' 1')
            if isinstance(size, str):
                tag(material, 'specular', '0.48 0.48 0.48 1')


def ring_mesh(path, inner, outer, height, bevel):
    """Revolve a chamfered cross-section so light passes through the bore."""
    n = 96
    h, b = height/2, bevel
    profile = [(inner+b, -h), (outer-b, -h), (outer, -h+b), (outer, h-b),
               (outer-b, h), (inner+b, h), (inner, h-b), (inner, -h+b)]

    def section(i):
        angle = 2*pi*i/n
        return [(r*cos(angle), r*sin(angle), z) for r, z in profile]

    with path.open('wb') as stream:
        stream.write(struct.pack('<80sI', b'Part A local test ring', n*len(profile)*2))
        for i in range(n):
            a, b = section(i), section(i+1)
            for j in range(len(profile)):
                for p, q, r in [(a[j-1], b[j-1], b[j]), (a[j-1], b[j], a[j])]:
                    stream.write(struct.pack('<12fH', 0, 0, 0, *p, *q, *r, 0))
    return path.as_uri()


def add_bearing(root, part, directory, body_name='bearing', position=None):
    proxy = '608ZZ' if part == 'DUMMY_608' else part
    di, od, width, mass = BENCH['bearings'][proxy]
    ri, ro = di/2, od/2
    iz = mass*(ri**2+ro**2)/2
    ix = iz/2 + mass*width**2/12
    ring = ET.SubElement(root.find('world'), 'model', name=body_name)
    tag(ring, 'pose', vec((*(position or bearing_position(0, proxy)), 0, 0, 0)))
    link = ET.SubElement(ring, 'link', name='body')
    inertial = ET.SubElement(link, 'inertial')
    tag(inertial, 'mass', mass)
    inertia = ET.SubElement(inertial, 'inertia')
    for axis, value in [('ixx', ix), ('iyy', ix), ('izz', iz)]:
        tag(inertia, axis, value)
    # docs/08: cylinder contact proxy, visible steel races and recessed ZZ shields.
    cylinder = ET.SubElement(ET.SubElement(ET.SubElement(link, 'collision', name='body'),
                                         'geometry'), 'cylinder')
    tag(cylinder, 'radius', ro)
    tag(cylinder, 'length', width)
    rim = (ro-ri)*0.24
    for name, low, high, height, color in [
            ('inner', ri, ri+rim, width, '0.72 0.76 0.79'),
            ('shield', ri+rim, ro-rim, width-0.0007, '0.42 0.49 0.55'),
            ('outer', ro-rim, ro, width, '0.76 0.79 0.83')]:
        mesh = ring_mesh(directory / (part+name+'.stl'), low, high, height, 0.00015)
        shape(link, name, (0, 0, 0), mesh, '0.80 0.78 0.52' if part=='DUMMY_608' else color, False)


def conveyor(root, link, *, gate_open=False):
    x, y, z = OFFSETS['conveyor_pick_zone']
    z += OFFSETS['table_height_abs']
    length, width = BENCH['belt_length_m'], BENCH['belt_width_m']
    mid = y - length/2 + BENCH['belt_end_margin_m']
    end = mid + length/2
    body = BENCH['body_width_m']
    chute = BENCH['body_length_m'] - length
    white, black, steel = '0.78 0.77 0.72', '0.046 0.048 0.057', '0.35 0.4 0.45'
    shape(link, 'housing', (x, mid, z-0.033), (body-0.012, length-0.02, 0.052), white)
    shape(link, 'belt', (x, mid, z-0.002), (width, length, 0.004), black, False)
    # Moving collision surface, independent of the stationary visual belt.
    tread = ET.SubElement(root.find('world'), 'model', name='tread')
    tag(tread, "allow_auto_disable", "false")
    tag(tread, 'pose', vec((x, bearing_position(0)[1], z-0.002, 0, 0, 0)))
    carrier = ET.SubElement(tread, 'link', name='surface')
    tag(carrier, 'kinematic', 'true')
    tag(carrier, 'gravity', 'false')
    plate = ET.SubElement(ET.SubElement(ET.SubElement(carrier, 'collision', name='top'),
                                       'geometry'), 'box')
    tag(plate, 'size', vec((width, 0.055, 0.004)))
    for side in (-1, 1):
        sy = mid+side*(length/2-0.012)
        shape(link, f'roller{side}', (x, sy, z-0.012), (0.0119, width),
              black, False, (0, pi/2, 0))
        sx = x+side*(width+body)/4
        for k in range(3):
            shape(link, f'guard{side}_{k}', (sx, mid+(k-1)*length/3, z-0.017),
                  ((body-width)/2, length/3-0.002, 0.044 if k != 1 else 0.035), white)
        for j in (-1, 1):
            shape(link, f'axle{side}_{j}', (x+side*body/2, mid+j*(length/2-0.012), z-0.012),
                  (0.004, 0.003), steel, False, (0, pi/2, 0))
        shape(link, f'chute{side}', (sx, end+chute/2, z-0.015), (0.006, chute, 0.046), white)
    shape(link, 'ramp', (x, end+chute/2, z-0.024), (body, chute, 0.005),
          white, True, (-0.34, 0, 0))
    shape(link, 'splitter', (x, end+chute/2, z-0.018), (0.004, chute, 0.03), white)
    shape(link, 'motor', (x-body/2-0.016, mid-length/2+0.02, z-0.027),
          (0.035, 0.041, 0.042), '0.08 0.09 0.105')
    shape(link, 'gate_servo', (x, end+0.019, z-0.005), (0.013, 0.025, 0.023), '0.03 0.20 0.6')
    # Only the opt-in hand-fed simulation parks the gate along the outlet.
    # Keep the blade and its collision geometry. The diagonal rest position
    # overlaps a 608ZZ at the positive XY corner of the wider feed window.
    gx, gy, yaw = (.033, .018, pi/2) if gate_open else (.025, -.006, pi/4)
    # In the open fixture the underside must also clear the 8 mm chute wall.
    gate_height = .012 if gate_open else .009
    shape(link, 'gate', (x+gx, end+gy, z+gate_height), (0.009, 0.066, 0.005),
          white, True, (0, 0, yaw))
    shape(link, 'pivot', (x, end+0.018, z+0.013), (0.003, 0.004), steel, False)
