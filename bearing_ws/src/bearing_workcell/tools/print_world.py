"""Static collision fixtures for the headless Classic print trial, in table metres.

There is no ROS graph, admission signal or attachment in these models. The caller
supplies the measured/simulated pocket centres in world XY, already rotated.
Yaw rotates the individual grooves, tray base and handle about their own centres.
"""
from math import asin, cos, isfinite, pi, sin, tan
import xml.etree.ElementTree as ET

from bearing_workcell.geometry import NG_PLATE_HEIGHT_M, conveyor, tag, vec
from bearing_workcell.handoff_fixture import collision
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.team_tray import (BASE, FOOT_W, GROOVE, LIP, OUTER, SLOT_W, SLOT_X,
                                         STEM_D, STEM_H, STEM_W, TOP, T)


def _static(root, name, xyz=(0., 0., 0.)):
    model = ET.SubElement(root, 'model', name=name)
    tag(model, 'static', 'true')
    tag(model, 'pose', vec((*xyz, 0, 0, 0)))
    return ET.SubElement(model, 'link', name='body')


def _stopped(root):
    table = _static(root, 'table')
    top = OFFSETS['table_height_abs']
    collision(table, 'table', (.60, .80, top), -top/2, xy=(.06, .05))
    x, y, z = OFFSETS['ng_zone']
    collision(table, 'ng', (*BENCH['ng_plate_m'], NG_PLATE_HEIGHT_M),
              z+NG_PLATE_HEIGHT_M/2, xy=(x, y))
    # Reuse the existing belt guards, ramp, gate, housing and actual tread size.
    # Only the exercise's independent moving tread is fixed at its pickup stop.
    template = ET.fromstring('<sdf><world><link/></world></sdf>')
    source = template.find('world/link')
    conveyor(template, source)
    belt = _static(root, 'belt')
    for obj in source.findall('collision'):
        pose = [float(x) for x in obj.findtext('pose').split()]
        pose[2] -= top
        obj.find('pose').text = vec(pose)
        belt.append(obj)
    tread = template.find('world/model[@name="tread"]')
    size = tuple(map(float, tread.findtext('link/collision/geometry/box/size').split()))
    x, y, z = OFFSETS['conveyor_pick_zone']
    collision(belt, 'tread', size, z-size[2]/2, xy=(x, y))


def _pocket(tray, i, row, yaw):
    x, y, seat, rim, diameter = (row[k]/1000 for k in
                                  ('x_mm', 'y_mm', 'seat_z_mm', 'rim_z_mm', 'bore_mm'))
    bottom = rim-TOP
    groove = bottom+GROOVE
    inner = diameter/2
    if not groove < seat < rim or not SLOT_W/2 < inner < OUTER:
        raise ValueError('Invalid printed groove, seat or bore')
    # Solid proxies fill the through-hole just as the cylindrical bearing does.
    # The narrow X seat stops at the cutouts, whose lower floor is 10 mm down.
    collision(tray, f'groove_{i}', (OUTER, GROOVE), bottom+GROOVE/2, xy=(x, y))
    collision(tray, f'seat_{i}', (2*SLOT_X, diameter, seat-groove), (seat+groove)/2,
              xy=(x, y), yaw=yaw)
    # The print has 48 chords per retained arc. Enclose the full straight bore,
    # including the lead-in, at the smallest inradius of the actual chord faces.
    # Tangential overlap closes the joints even at the outer radius.
    cut = asin(SLOT_W/diameter)
    span = pi-2*cut
    face = inner*cos(span/96)
    count = 12
    step = span/count
    radius = (face+OUTER)/2
    size = (OUTER-face, 2*OUTER*tan(step/2), rim-seat)
    for side in range(2):
        for n in range(count):
            a = yaw+side*pi+cut+(n+.5)*step
            xy = x+radius*cos(a), y+radius*sin(a)
            collision(tray, f'rim_{i}_{side*count+n}', size, (seat+rim)/2, xy=xy, yaw=a)

    # Each U cut is straight, not a wedge. Cover the material between its
    # parallel sides and the first/last radial boundary at the outer radius.
    y0 = SLOT_W/2
    y1 = OUTER*sin(cut)
    x0 = inner*cos(cut)
    x1 = (OUTER**2-y0**2)**.5
    for corner, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        u, v = sx*(x0+x1)/2, sy*(y0+y1)/2
        xy = x+u*cos(yaw)-v*sin(yaw), y+u*sin(yaw)+v*cos(yaw)
        collision(tray, f'rim_{i}_end_{corner}', (x1-x0, y1-y0, rim-seat),
                  (seat+rim)/2, xy=xy, yaw=yaw)


def fixtures(survey, spec, target, *, neighbours=True):
    """Return SDF model siblings. target=None includes every prior for world reuse."""
    slots = ('SLOT_A', 'SLOT_B')
    pockets = survey['pockets']
    expected = {f'{slot}/{i}' for slot in slots for i in range(6)}
    if (set(pockets) != expected or spec not in BENCH['bearings']
            or target is not None and target not in expected):
        raise ValueError('Expected a known part and two complete six-place trays')
    root = ET.Element('world')
    _stopped(root)
    _, od, height, _ = BENCH['bearings']['608ZZ']
    for slot in slots:
        suffix = slot[-1].lower()
        yaw = survey.get('yaw_rad', {}).get(slot, 0.)
        if not isfinite(yaw):
            raise ValueError('Invalid tray yaw')
        tray = _static(root, 'tray_'+suffix)
        rows = [pockets[f'{slot}/{i}'] for i in range(6)]
        xy = tuple(sum(row[key] for row in rows)/6000 for key in ('x_mm', 'y_mm'))
        rim = max(row['rim_z_mm'] for row in rows)/1000
        for name, width, depth, z, h in (
            ('base', T['width_m'], T['depth_m'], rim-TOP, BASE),
            ('handle_foot', FOOT_W, STEM_D, rim-TOP+BASE, TOP-BASE),
            ('handle_stem', STEM_W, STEM_D, rim, STEM_H-LIP),
            ('handle_lip', STEM_W+2*LIP, STEM_D, rim+STEM_H-LIP, LIP)):
            collision(tray, name, (width, depth, h), z+h/2, xy=xy, yaw=yaw)
        for i, row in enumerate(rows):
            _pocket(tray, i, row, yaw)
            if neighbours and target != f'{slot}/{i}':
                xyz = row['x_mm']/1000, row['y_mm']/1000, row['seat_z_mm']/1000+height/2
                prior = _static(root, f'prior_{suffix}_{i}', xyz)
                collision(prior, 'prior', (od/2, height), 0.)
    return ''.join(ET.tostring(child, encoding='unicode') for child in root)
