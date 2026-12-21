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
    """V3 without the detachable outlet. Keep gate_open for older world builders."""
    x, _, surface = OFFSETS['conveyor_pick_zone']
    table = OFFSETS['table_height_abs']
    z = table + surface
    mid = bearing_position(0.5)[1]
    length, width = BENCH['belt_length_m'], BENCH['belt_width_m']
    span = BENCH['roller_spacing_m']
    body, frame = BENCH['body_width_m'], BENCH['body_length_m']
    height = BENCH['frame_height_m']
    mount, exposed = BENCH['motor_mount_m'], BENCH['motor_exposed_m']
    # Estimate the wrapped roller radius from the visible ends (17 mm on V3).
    radius = (length - span)/2
    axis_z = z - radius
    thickness = 0.004  # contact proxy shared with GazeboBelt and the full-cell demo
    base = surface - 2*radius - thickness
    rail_top = min(surface-thickness, height)
    if not (0 < width < body and 0 < span < length <= frame < 2*span
            and 0 < base < rail_top and mount > 0 and exposed > 0):
        raise ValueError('Invalid V3 conveyor dimensions')
    white, black = '0.78 0.77 0.72', '0.046 0.048 0.057'
    shape(link, 'housing', (x, mid, table+base/2), (body, frame, base), white)
    # Only the straight run between the axes is flat. The two cylinders
    # complete the visible length and have no stationary contact surface.
    shape(link, 'belt', (x, mid, z-thickness/2), (width, span, thickness), black, False)
    shape(link, 'return_belt', (x, mid, axis_z-radius+thickness/2),
          (width, span, thickness), black, False)
    # Approximate the recessed white centre rails between full-height end guards.
    end_length = frame - span
    rail_width = (body-width)/2
    for side in (-1, 1):
        shape(link, f'roller{side}', (x, mid+side*span/2, axis_z), (radius, width),
              black, False, (0, pi/2, 0))
        sx = x + side*(width+rail_width)/2
        for segment in (-1, 0, 1):
            sy = mid + segment*span/2
            run = end_length if segment else span-end_length
            top = height if segment else rail_top
            shape(link, f'guard{side}_{segment+1}', (sx, sy, table+(base+top)/2),
                  (rail_width, run, top-base), white)
    # On the photographed mat the drive is on the +Y roller (SO-101 end),
    # projecting towards the wall (+X). The motor cross-section is approximate.
    drive_y, edge = mid+span/2, x+body/2
    section = 0.042
    shape(link, 'motor_mount', (edge+mount/2, drive_y, axis_z), (mount, section, section), white)
    shape(link, 'motor', (edge+mount+exposed/2, drive_y, axis_z),
          (exposed, section, section), '0.08 0.09 0.105')

    # Keep the moving contact patch within the flat run at both nominal stops.
    tread = ET.SubElement(root.find('world'), 'model', name='tread')
    tag(tread, "allow_auto_disable", "false")
    tag(tread, 'pose', vec((x, bearing_position(0)[1], z-thickness/2, 0, 0, 0)))
    carrier = ET.SubElement(tread, 'link', name='surface')
    tag(carrier, 'kinematic', 'true')
    tag(carrier, 'gravity', 'false')
    plate = ET.SubElement(ET.SubElement(ET.SubElement(carrier, 'collision', name='top'),
                                       'geometry'), 'box')
    tag(plate, 'size', vec((width, 2*BENCH['belt_end_margin_m'], thickness)))
