"""The photographed bench as a backdrop for the live observer. Lengths here are millimetres.

Only looks and positions live here. The robots, trays and bearings are the observer's own models.
"""
from itertools import count
import json
from math import atan2, cos, hypot, pi, radians, sin
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from .geometry import tag, vec
from .settings import BENCH, OFFSETS
from .twin_cell import DOBOT_HOME, docked_base, free_link, logistics_share

C = json.loads((Path(__file__).resolve().parents[1]/'config/field_look.json').read_text())
KEEP = ('so101', 'dobot_view', 'tb3_view', 'tray_', 'part_', 'lamp_')
DROP = ('lamp_count_a', 'lamp_count_b', 'lamp_marker_seen')     # the bearings show the counts
CAMERA = 'look'
BLACK, INK, WHITE, ALU, DARK = '16191e', '080a0e', 'eeeee6', 'b1b6bc', '30363b'


def apply():
    """Move the configured cell to the photographed one. Call before anything reads OFFSETS."""
    def m(*v):
        return [x/1000 for x in v]
    arm = C['so101']
    BENCH['base_yaw_rad'] = radians(arm['yaw_deg'])
    OFFSETS.update(so101_base=m(*arm['xy'], arm['z']), dobot_base=m(*C['dobot'], 0),
                   slot_a_origin=m(*C['trays'][0], 0), slot_b_origin=m(*C['trays'][1], 0),
                   conveyor_pick_zone=m(*C['pick_xy'], C['belt_top']), ng_zone=m(*C['ng_zone'], 0),
                   tb3_dock_deck=m(*C['dock_deck'], 20), dock_marker_wall=m(*C['dock_marker'], 0),
                   table_height_abs=-C['floor']/1000)


class Rest:
    """A robot without a signal stands where it was last seen, or parked. Its live lamp stays off."""
    LAMPS = C['live_lamps']

    def __init__(self, ticks=None):
        x, y, yaw = docked_base()
        self.pose = dict(arm=[(t-2048)*2*pi/4096 for t in ticks or C['park_ticks']], dobot=list(DOBOT_HOME),
                         tb3=[x, y, yaw])

    def fill(self, state):
        self.pose.update({k: state[k] for k in self.pose if k in state})
        return {**state, **self.pose}

    @classmethod
    def lamps(cls, state, hidden):
        z = OFFSETS['table_height_abs']+.004
        return {'live_'+k: (x/1000, y/1000, z, 0.) if k in state else hidden
                for k, (x, y) in cls.LAMPS.items()}


def rot(roll=0., pitch=0., yaw=0.):
    (a, b, c), (x, y, z) = map(cos, (roll, pitch, yaw)), map(sin, (roll, pitch, yaw))
    return np.array([[c*b, c*y*x-z*a, c*y*a+z*x], [z*b, z*y*x+c*a, z*y*a-c*x], [-y, b*x, b*a]])


def rpy(r):
    if abs(r[2, 0]) > 1-1e-12:
        return 0., -np.sign(r[2, 0])*pi/2, atan2(-r[0, 1], r[1, 1])
    return atan2(r[2, 1], r[2, 2]), atan2(-r[2, 0], hypot(r[0, 0], r[1, 0])), atan2(r[1, 0], r[0, 0])


UP, SIDE = rot(), rot(pitch=pi/2)


class Fixtures:
    def __init__(self, link):
        self.link, self.n = link, count()

    def part(self, name, at, size, color, r=UP, clear=0., scale=None):
        """size: a box, (radius, length) of a cylinder, or a mesh path."""
        v = ET.SubElement(self.link, 'visual', name=f'{name}_{next(self.n)}')
        tag(v, 'pose', vec((*(float(x)/1000 for x in at), *map(float, rpy(r)))))
        geo = ET.SubElement(v, 'geometry')
        if isinstance(size, Path):
            mesh = ET.SubElement(geo, 'mesh')
            tag(mesh, 'uri', size.as_uri())
            if scale:
                tag(mesh, 'scale', vec((scale,)*3))
        elif len(size) == 3:
            tag(ET.SubElement(geo, 'box'), 'size', vec(float(x)/1000 for x in size))
        else:
            cylinder = ET.SubElement(geo, 'cylinder')
            tag(cylinder, 'radius', size[0]/1000)
            tag(cylinder, 'length', size[1]/1000)
        paint = ET.SubElement(v, 'material')
        for key in ('ambient', 'diffuse'):
            tag(paint, key, vec((*(x/255 for x in bytes.fromhex(color)), 1)))
        tag(paint, 'specular', '.05 .05 .05 1')
        if clear:
            tag(v, 'transparency', clear)

    def rod(self, a, b, radius, color, clear=0.):
        a, b = np.array(a, float), np.array(b, float)
        x, y, z = b-a
        self.part('rod', (a+b)/2, (radius, float(np.linalg.norm(b-a))), color, rot(0, atan2(hypot(x, y), z), atan2(y, x)),
                  clear)

    def tag_code(self, name, x, y, z, side, number, turn=False):
        import cv2
        self.part(name, (x, y, z), (side*1.4, side*1.4, .12), 'ffffff')
        self.part(name, (x, y, z+.13), (side, side, .13), '070609')
        codes = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
        cell = side/6
        for row, col in np.argwhere(draw(codes, number, 6)):
            dx, dy = (2.5-row, 2.5-col) if turn else (col-2.5, 2.5-row)
            self.part(name, (x+dx*cell, y+dy*cell, z+.26), (cell, cell, .12), 'ffffff')

    def table(self):
        for name, at, size, color in [
                ('plate', (-64, 66.5, -6), (692, 357, 11), 'ced1d0'), ('wing', (128.5, 337.5, -6), (307, 185, 11), 'ced1d0'),
                ('anchor', (-163, -160, -6), (52, 99, 10), 'd1d3d4'), ('belt_plate', (204, -191, -6), (198, 196, 11), 'd3d5d1'),
                ('mast_rail', (-55, -213, -6), (321, 48, 11), 'd1d3cf'), ('mat', (-9, 74.5, -.25), (558, 341, .5), 'edeee9'),
                ('mat_back', (122.5, 325, -.25), (295, 160, .5), 'edeee9'), ('ng', (*C['ng_zone'], 5), (85, 80, 10), 'c62018')]:
            self.part(name, at, size, color)
        for x, y, w, d, colors in [
                (-330, 200, 115, 90, ['edb700']*3+['cb3422']),
                (-330, 47, 115, 216, ['ad0b22', '1256a2', 'c63b28', '185598']),
                (202, 195, 116, 406, ['cb3422']*4),
                (202, -136, 116, 243, ['148144', '1358a8', 'bd2f22', '174fa3'])]:
            for tier, color in enumerate(colors):
                z = -32.5-tier*42
                self.part('riser', (x, y, z), (w, d, 42), 'efece3')
                for row in range(3):
                    for face, length in enumerate((d, w)):
                        n = round(length/27)
                        pitch = length/n
                        for k in range(n+1):
                            low, high = max(0, (k-(row % 2)/2)*pitch), min(length, (k+1-(row % 2)/2)*pitch)
                            if high-low < 4:
                                continue
                            c, h = (low+high-length)/2, z+14*(1-row)
                            if face == 0:
                                self.part('brick', (x-w/2-.6, y+c, h), (1.2, high-low-1.9, 12.15), color)
                            else:
                                self.part('brick', (x+c, y-d/2-.6, h), (high-low-1.9, 1.2, 12.15), color)
        for x in range(-250, 261, 50):
            end = 245 if x < -25 else 405
            self.part('line', (x, (end-92)/2, .03), (.45, end+92, .05), 'bfc4c8')
        for y in range(-90, 350, 50):
            start = -288 if y < 245 else -25
            self.part('line', ((start+266)/2, y, .035), (266-start, .46, .05), 'bec3c7')
        self.tag_code('id0', 0, 0, .12, 50, 0)
        # Forked shoe under the SO-101.
        x, y = C['clamp']
        for side in (-1, 1):
            for i, (lo, hi) in enumerate([(-11, 1), (-19, 7), (-27, 45), (-44, 45), (-46, 45), (-42, 45), (-29, 45),
                                          (-15, 45), (-1, 45)]):
                self.part('clamp', (x+(lo+hi)/2, y+side*(i+.5)*7, 5), (hi-lo, 7, 10), '101218')
            self.part('keeper', (x+26, y+side*64, 13), (38, 13, 10), '191c20')

    def conveyor(self):
        x, y = C['conveyor']
        top = C['belt_top']
        self.part('chassis', (x, y, 9), (146, 229, 18), WHITE)
        self.part('belt', (x, y, top-2.1), (100, 226, 4.2), '101114')
        self.part('return', (x, y, 23), (100, 226, 4), '101114')
        for s in (-1, 1):
            end = y+s*113
            self.part('roller', (x, end, 38), (17, 100), INK, SIDE)
            for t in (-1, 1):
                self.part('end_guard', (x+62*t, end, 31), (30.7, 24), WHITE, SIDE)
                self.part('end_plate', (x+62*t, end-30*s, 31), (24, 60, 61.4), WHITE)
                self.part('axle', (x+74.5*t, end, 31), (7.6, 3), ALU, SIDE)
            self.part('rail', (x+61*s, y, 27), (19, 109, 19), WHITE)
            self.part('inlay', (x+72*s, y, 29), (4, 106, 9), 'd2d4ce')
        self.part('motor_plate', (x+79, y+113, 35), (10, 46, 46), WHITE)
        self.part('motor', (x+98, y+113, 35), (28, 42, 42), DARK)

    def cameras(self):
        x, y = C['top_mast']
        a, b, z = C['top_board']
        tilt = radians(C['top_tilt_deg'])
        top = z-(b-y)*sin(tilt)/cos(tilt)
        self.part('clip', (x, y, 8), (70, 46, 16), BLACK)
        self.part('post', (x, y, top/2), (21, 31, top), BLACK, clear=.54)       # or it hides the arm
        r = rot(roll=tilt)
        self.part('beam', ((x+a)/2, (b+y)/2, (z+top)/2), (22, (b-y)/cos(tilt)+15, 10), BLACK, r)
        for name, dz, size, color in [('pcb', 6, (36, 35, 2), '475536'), ('mount', -7, (23, 24, 6), INK),
                                      ('lens', -17, (9, 18), BLACK), ('ring', -29, (11, 12), INK)]:
            self.part(name, np.array((a, b, z))+r @ [0, 0, dz], size, color, r)
        x, y, z = C['d435i']
        self.part('post_foot', (x, y, -167.5), (52, 50, 28), BLACK)
        self.part('post_aluminium', (x, y, (z-174)/2), (7, z+132), ALU)
        r = rot(pitch=-radians(C['d435i_tilt_deg']))
        for dx, radius, width, depth, color in [(0, 12, 66, 25, 'e0e1db'), (-13, 9, 66, 1.8, INK)]:
            self.part('shell', np.array((x, y, z))+r @ [dx, 0, 0], (depth, width, 2*radius), color, r)
            for s in (-1, 1):
                self.part('corner', np.array((x, y, z))+r @ [dx, s*33, 0], (radius, depth), color, r @ SIDE)
        for i in (-27, -10, 8, 27):
            self.part('eye', np.array((x, y, z))+r @ [-14.5, i, 0], (4.2, 1.4), '111921', r @ SIDE)

    def pump(self):
        x, y = C['dobot']
        self.part('pump', (x-186, y-53, 26), (114, 105, 52), WHITE)
        self.part('pump_label', (x-186, y-53, 52.5), (104, 95, 1), BLACK)
        self.part('pump_button', (x-219, y-27, 53.6), (4, 1), 'c13925')

    def dock(self):
        x, y = C['dock_plan']
        z, ink, thin = C['floor']+1, '84878b', 'b8b9bc'
        self.part('plan', (x-6, y+10, z), (590, 486, .1), 'f1f0ed')

        def line(a, b, width=1., color=ink):
            dx, dy = b[0]-a[0], b[1]-a[1]
            self.part('dock_line', (x+a[0]+dx/2, y+a[1]+dy/2, z+.12), (hypot(dx, dy), width, .12), color,
                      rot(yaw=atan2(dy, dx)))

        def outline(points, color=ink):
            for a, b in zip(points, points[1:]+points[:1]):
                line(a, b, color=color)
        outline([(-295, -225), (282, -225), (282, 247), (-295, 247)], thin)
        outline([(134, 85), (92, 129), (-92, 129), (-134, 85), (-134, -85), (-92, -129), (92, -129), (134, -85)])
        outline([(-84, -72), (84, -72), (84, 72), (-84, 72)], thin)
        line((-295, 0), (241, 0))
        for s in (-1, 1):
            self.part('wheel_mark', (x+64, y+s*144, z+.15), (65, 17, .15), '292a2c')
        self.marker_stand()
        guide = logistics_share()/'meshes/print_bambu/03b_dock_guide_right_v1_mm.stl'
        if guide.is_file():
            self.part('guide', (*C['dock_guide'], C['floor']), guide, 'a6a6a2', scale=.001)

    def marker_stand(self):
        """Upright ID10 facing the TB3, with the red blocks behind it. Placed by eye from the photos."""
        x, y = C['dock_marker']
        z = -40
        self.part('stack', (x+75, y+10, C['floor']+80), (115, 216, 160), 'cb3422')
        for row in range(12):
            self.part('joint', (x+17, y+10, C['floor']+13.3*(row+1)), (1, 214, 1.8), 'efece3')
        self.part('stand', (x+8, y, (z+C['floor'])/2), (8, 30, z-C['floor']), WHITE)
        self.part('stand', (x+10, y, z), (3, 70, 70), 'ffffff')
        self.upright_code(x+8.4, y, z, 50, 10)

    def upright_code(self, x, y, z, side, number):
        """A marker in the YZ plane, read from -X."""
        import cv2
        self.part('stand', (x, y, z), (.4, side, side), '070609')
        codes = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
        cell = side/6
        for row, col in np.argwhere(draw(codes, number, 6)):
            self.part('stand', (x-.4, y+(2.5-col)*cell, z+(2.5-row)*cell), (.4, cell, cell), 'ffffff')

    def lane(self):
        x, y = C['dock_deck']
        z, far = C['floor']+.6, C['lane']
        self.part('floor', (0, 0, C['floor']-10), (32000, 32000, 20), '83999f')
        self.part('start', (x-far, y, z), (420, 400, .4), '2a7480')
        for i in range(2, 6):
            self.part('stripe', (x-180-200*i, y, z), (80, 9, .4), 'f4f4f0')
        for s in (-1, 1):
            self.part('border', (x-100-far/2, y+s*203, z), (far, 12, .4), 'f0b51f')


def clear(space):
    """Drop the plain bench and its lights. The moving models and their lamps stay."""
    for model in space.findall('model'):
        if not model.get('name').startswith(KEEP) or model.get('name') in DROP:
            space.remove(model)
    for old in space.findall('scene')+space.findall('light'):
        space.remove(old)


def aim(eye, target, roll=0., lift=0.):
    eye = np.array(eye, float)
    dx, dy, dz = np.array(target)-eye
    return vec((*((eye+[0, 0, lift])/1000), radians(roll), atan2(-dz, hypot(dx, dy)), atan2(dy, dx)))


def dress(root, namespace, camera):
    """Replace the plain bench with the photographed one, and add the overview camera when asked."""
    space = root.find('world')
    clear(space)
    space.append(ET.fromstring('<scene><ambient>.59 .59 .59 1</ambient><background>.51 .60 .65 1</background>'
                               '<shadows>false</shadows></scene>'))
    for name, direction, level in (('key', '.48 .3 -1', .405), ('fill', '1 .85 -.16', .16)):
        space.append(ET.fromstring(f'<light type="directional" name="{name}"><direction>{direction}</direction>'
                                   f'<diffuse>{level} {level} {level} 1</diffuse></light>'))
    fixed = ET.SubElement(space, 'model', name='field_layout')
    tag(fixed, 'static', 'true')
    tag(fixed, 'pose', vec((0, 0, -C['floor']/1000, 0, 0, 0)))
    link = ET.SubElement(fixed, 'link', name='fixtures')
    draw = Fixtures(link)
    for step in (draw.table, draw.conveyor, draw.cameras, draw.pump, draw.dock, draw.lane):
        step()
    for key in C['live_lamps']:
        Fixtures(free_link(space, 'live_'+key)).part('lamp', (0, 0, 0), (13, 8), '18e060')
    prints = [(space.find(f"model[@name='tray_{s}']"), '.59 .588 .576 1') for s in 'ab']
    prints.append((space.find("model[@name='tb3_view']//visual[@name='deck']"), '.62 .64 .64 1'))
    prints.append((space.find("model[@name='so101']"), '.09 .09 .10 1'))
    prints += [(link, '.09 .09 .10 1' if 'wrist' in link.get('name') else '.90 .90 .88 1')
               for link in space.findall("model[@name='dobot_view']/link")]
    for item, color in prints:              # colours of the real prints
        for paint in item.iter('material'):
            for key in ('ambient', 'diffuse'):
                paint.find(key).text = color
    view = aim(C['eye'], C['target'], C['roll_deg'], -C['floor'])
    overview(space, namespace, camera, view, C['hfov_rad'], C['pixels'])


def overview(space, namespace, camera, view, fov, pixels):
    """Start the window at this view, and render it for a picture when asked."""
    gui = space.find('gui')
    if gui is not None:
        space.remove(gui)
    space.append(ET.fromstring(f'<gui><camera name="user_camera"><pose>{view}</pose></camera></gui>'))
    if camera:
        width, height = pixels
        # Classic renders a sensor of a static model in the world frame of that model.
        model = ET.SubElement(space, 'model', name='overview')
        tag(model, 'static', 'true')
        tag(model, 'pose', view)
        ET.SubElement(model, 'link', name='eye').append(ET.fromstring(
            f'<sensor name="{CAMERA}" type="camera"><always_on>true</always_on><update_rate>12</update_rate>'
            f'<camera><horizontal_fov>{fov}</horizontal_fov><image><width>{width}</width>'
            f'<height>{height}</height><format>R8G8B8</format></image><clip><near>.02</near><far>14</far></clip></camera>'
            f'<plugin name="look_rgb" filename="libgazebo_ros_camera.so"><ros><namespace>{namespace}</namespace></ros>'
            f'<camera_name>{CAMERA}</camera_name><frame_name>look_optical</frame_name></plugin></sensor>'))
