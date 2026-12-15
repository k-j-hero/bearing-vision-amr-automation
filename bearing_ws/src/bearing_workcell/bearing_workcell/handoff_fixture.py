"""Independent, opt-in A test. No /cell/handover_tray server and no Part B code."""
import xml.etree.ElementTree as ET
from math import asin, atan2, cos, dist, hypot, sin, pi

from .geometry import add_bearing, shape, tag, vec
from .settings import BENCH, OFFSETS
from .tray import T, TrayProfile


H = BENCH['handoff']
RADIAL_GAP = (T['pocket_diameter_m'] - BENCH['bearings']['608ZZ'][1])/2
# Test nest only. Reserve radial clearance for diagonal drift and arm tracking.
STOP_GAP = RADIAL_GAP / 4


def verify_team_datums(pos, origin):
    """Check the virtual grip frame and all six pockets before a simulated lift."""
    x, y, z = origin
    plane = z + T['floor_m'] + BENCH['bearings']['608ZZ'][2]/2
    expected = {'pad': (x, y, z + TrayProfile.TEAM.contact_m)}
    for i, (dx, dy) in enumerate(TrayProfile.TEAM.pockets()):
        expected[f'pocket_{i}'] = (x+dx, y+dy, plane)
    for link, goal in expected.items():
        error = dist(pos('trial_slot_a::' + link), goal)
        if not error <= H['pad_tolerance_m']:
            raise RuntimeError(f'Team datum {link} off by {error*1000:.2f} mm')


def collision(link, name, size, z, *, xy=(0, 0), yaw=0):
    child = ET.SubElement(link, 'collision', name=name)
    tag(child, 'pose', vec((*xy, z, 0, 0, yaw)))
    geom = ET.SubElement(child, 'geometry')
    if len(size) == 3:
        tag(ET.SubElement(geom, 'box'), 'size', vec(size))
    else:
        cyl = ET.SubElement(geom, 'cylinder')
        tag(cyl, 'radius', size[0])
        tag(cyl, 'length', size[1])


def datum(tray, name, xyz):
    link = ET.SubElement(tray, 'link', name=name)
    tag(link, 'pose', vec((*xyz, 0, 0, 0)))
    tag(link, 'gravity', 'false')
    inertial = ET.SubElement(link, 'inertial')
    tag(inertial, 'mass', 0.001)
    inertia = ET.SubElement(inertial, 'inertia')
    for axis in ['ixx', 'iyy', 'izz']:
        tag(inertia, axis, 1e-7)
    joint = ET.SubElement(tray, 'joint', name='mount_'+name, type='fixed')
    tag(joint, 'parent', 'plate')
    tag(joint, 'child', name)


def pocket_walls(base, centres, floor, *, prefix='', color=None):
    """Use the printable pocket depth above the bearing seat on both fixtures."""
    height = T['collar_height_m']
    inner = T['pocket_diameter_m']/2
    radius = inner + T['wall_m']/2
    span = 0.004
    # The innermost box corner must clear the same finger slot as the mesh.
    start = atan2(span/2, inner) + asin(T['slot_width_m']/2 / hypot(inner, span/2))
    for i, (dx, dy) in enumerate(centres):
        for j in range(12):
            angle = start + (j%6)*(pi-2*start)/5 + (j//6)*pi
            xy = (dx+cos(angle)*radius, dy+sin(angle)*radius)
            name = f'{prefix}guide_{i}_{j}'
            size = (T['wall_m'], span, height)
            if color is None:  # The open tray already has a visual mesh.
                collision(base, name, size, floor+height/2, xy=xy, yaw=angle)
            else:
                shape(base, name, (*xy, floor+height/2), size, color, rpy=(0, 0, angle))


def tray_inertia(base, floor):
    mass = H['dry_mass_kg']
    inertial = ET.SubElement(base, 'inertial')
    tag(inertial, 'mass', mass)
    tag(inertial, 'pose', vec((0, 0, floor, 0, 0, 0)))
    inertia = ET.SubElement(inertial, 'inertia')
    ix, iy = mass*T['depth_m']**2/12, mass*T['width_m']**2/12
    for axis, value in [('ixx', ix), ('iyy', iy), ('izz', ix+iy)]:
        tag(inertia, axis, value)


def add_handoff(root, directory, mesh, count):
    world = root.find('world')
    ET.SubElement(world, 'plugin', name='model_attachment_plugin',
                  filename='libgazebo_model_attachment_plugin_lib.so')
    table = OFFSETS['table_height_abs']
    x, y, z = OFFSETS['slot_a_origin']
    z += table
    tray = ET.SubElement(world, 'model', name='trial_slot_a')
    tag(tray, 'pose', vec((x, y, z, 0, 0, 0)))
    # The passive side stops reach the printed collar. The plate can lift vertically.
    bench = world.find("model[@name='test_cell']/link")
    stop_height = T['collar_height_m']
    stop_z = z + stop_height/2
    for sign in (-1, 1):
        shape(bench, f'loc_x{sign}', (x+sign*(T['width_m']/2+0.0015+STOP_GAP), y, stop_z),
              (0.003, 0.068, stop_height), '0.25 0.27 0.3')
        shape(bench, f'loc_y{sign}', (x, y+sign*(T['depth_m']/2+0.0015+STOP_GAP), stop_z),
              (0.094, 0.003, stop_height), '0.25 0.27 0.3')
    base = ET.SubElement(tray, 'link', name='plate')
    shape(base, 'print', (0, 0, 0), mesh.as_uri(), '0.04 0.42 0.78', False)
    floor = T['floor_m']
    collision(base, 'floor', (T['width_m'], T['depth_m'], floor), floor/2)
    centres = TrayProfile.TEAM.pockets()
    pocket_walls(base, centres, floor)
    tray_inertia(base, floor)
    height = BENCH['bearings']['608ZZ'][2]
    # The legacy 'pad' link is only a target frame. No physical surface or vacuum.
    contact = TrayProfile.TEAM.contact_m
    datum(tray, 'pad', (0, 0, contact))
    for i, (dx, dy) in enumerate(centres):
        datum(tray, f'pocket_{i}', (dx, dy, floor + height/2))
        if i == 0:
            continue  # the conveyor's original 'bearing' fills pocket zero
        if i < count:
            pos = (-0.10, -0.26 + i*0.035, table+height/2)
        else:
            pos = (x+dx, y+dy, z+floor+height/2)
        add_bearing(root, '608ZZ', directory, f'piece_{i}', pos)
    tool = ET.SubElement(world, 'model', name='handoff_test_cup')
    # The parked tool sits off to the side, clear of both the arm and camera rays.
    tag(tool, 'pose', vec((x-H['transport_m'], y, z+contact+H['cup_clearance_m'], 0, 0, 0)))
    tag(tool, 'allow_auto_disable', 'false')
    cup = ET.SubElement(tool, 'link', name='tip')
    tag(cup, 'gravity', 'false')
    tag(cup, 'kinematic', 'true')
    shape(cup, 'rim', (0, 0, 0.003), (T['cup_diameter_m']/2, 0.006), '0.12 0.12 0.14', False)
    shape(cup, 'hose', (0, 0, 0.021), (0.005, 0.032), '0.65 0.66 0.65', False)
    shape(cup, 'holder', (0, 0, 0.045), (0.013, 0.024), '0.8 0.25 0.07', False)
