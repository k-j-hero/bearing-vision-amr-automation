"""The look of part B's web viewer (scripts/digital_twin) for the live observer. Lengths are millimetres.

Only looks and positions live here. Shapes repeat that page, in brighter colours so the machines
stand out. Robot, tray and dock positions come from the same teaching files. Its text labels, buttons and cards have no Gazebo counterpart.
"""
from functools import lru_cache
import json
from math import atan2, cos, hypot, pi, radians, sin, tan
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from . import field_look, kinematics
from .field_look import SIDE, Fixtures, rot
from .geometry import tag, vec
from .settings import BENCH, OFFSETS
from .twin_cell import DECK_BACK, free_link, logistics_share

TOP = 180.                          # table top above the floor
DOBOT = (-150., 165.)
CUP = 59.7                          # suction cup beyond the taught flange, radially
CONVEYOR = (191.4, -131.)
BELT_TOP = 58.                      # above the table
POCKETS = [(x, y) for y in (-27, 27) for x in (35, 0, -35)]     # part B's P0..P5 on a tray
MARKER_DX, CAMERA_X, CAMERA_Z = 198.08, 140., 103.     # docking camera in front of the body origin
BODY_X = 4.2                        # tray deck centre in front of the body origin
PARK_TICKS = (1024, 1750, 2250, 3050, 1056, 2280)      # SO-101 left 90 deg, DEC-068
PARK_DOBOT = [-pi/2, .26, 1.25, pi/2-1.51]             # Dobot right 90 deg, DEC-068
LAMPS = {'arm': (85, 25), 'dobot': (-60, -45), 'tb3': (-215, 218)}
EYE, TARGET, PIXELS, VFOV = (850, -680, 720), (20, 140, 200), (1280, 720), 42.
TOP_EYE, TOP_TARGET, TOP_VFOV = (-215, 375, 2600), (-215.1, 375, 180), 27.     # down, with the way the TB3 drives
BENCH_GREY, MAT, WALL, BELT, STEEL = '8794a3', 'cdd5dd', 'eef2f6', '30363f', '5b6b80'
SKY, GREEN, AMBER, BRASS, SLATE = '0284c7', '059669', 'd97706', 'd4a438', '64748b'


@lru_cache(None)
def layout():
    """Taught flange points to cup positions, and the arm base that puts its taught pockets on the trays.

    The page aims the URDF's gripper frame at the pockets. That point lies 11 mm beside the one where the jaws
    hold a bearing, so this base differs from the page by about as much.
    """
    config = logistics_share()/'config'
    taught = yaml.safe_load((config/'dobot_teach_real.yaml').read_text())
    poses = json.loads((config/'so101_12pockets_ik_real.json').read_text())['poses']
    reject = json.loads((config/'so101_teach_real.json').read_text())['poses']['NG_ZONE']

    def cup(flange):
        r = hypot(*flange[:2])
        return np.array(DOBOT)+np.array(flange[:2])*(r+CUP)/r

    def jaws(ticks):
        return 1000*kinematics.forward([(t-2048)*2*pi/4096 for t in ticks[:5]])[0][:2]
    trays = {s: cup(taught['slots_mm'][s]) for s in ('SLOT_A', 'SLOT_B')}
    p = np.array([jaws(poses[f'{s}_P{i}_PLACE']) for s in trays for i in range(6)])
    q = np.array([at+xy for at in trays.values() for xy in POCKETS])
    h = (p-p.mean(0)).T @ (q-q.mean(0))                 # rigid fit
    yaw = atan2(h[0, 1]-h[1, 0], h[0, 0]+h[1, 1])
    turn = rot(yaw=yaw)[:2, :2]
    base = q.mean(0)-turn @ p.mean(0)
    seat = taught['tb3_dock_mm'][2]-taught['slots_mm']['SLOT_A'][2]
    return dict(a=trays['SLOT_A'], b=trays['SLOT_B'], arm=base, yaw=yaw, pick=base+turn @ jaws(poses['CONV_PICK']),
                ng=base+turn @ jaws(reject), dock=cup(taught['tb3_dock_mm']), seat=seat)


def apply():
    """Move the configured cell to the web viewer's measured layout. Call before anything reads OFFSETS."""
    def m(xy, z=0.):
        return [float(v)/1000 for v in (*xy, z)]
    at = layout()
    BENCH['base_yaw_rad'] = float(at['yaw'])
    marker = at['dock']+[CAMERA_X+MARKER_DX, 0]
    OFFSETS.update(so101_base=m(at['arm']), dobot_base=m(DOBOT), slot_a_origin=m(at['a']), slot_b_origin=m(at['b']),
                   conveyor_pick_zone=m(at['pick'], BELT_TOP), ng_zone=m(at['ng']),
                   tb3_dock_deck=m(at['dock'], at['seat']), dock_marker_wall=m(marker), table_height_abs=TOP/1000)


class Rest(field_look.Rest):
    """Silent robots stand in the agreed parking poses, with their live lamps off."""
    LAMPS = LAMPS

    def __init__(self, ticks=None):
        super().__init__(ticks or PARK_TICKS)
        self.pose['dobot'] = list(PARK_DOBOT)


class Scenery(Fixtures):
    def frame(self, at, size, color, radius=.6):
        """The twelve edges of an upright box."""
        x, y, z = (np.array([-.5, .5])*s+c for s, c in zip(size, at))
        for i in (0, 1):
            for j in (0, 1):
                self.rod((x[0], y[i], z[j]), (x[1], y[i], z[j]), radius, color)
                self.rod((x[i], y[0], z[j]), (x[i], y[1], z[j]), radius, color)
                self.rod((x[i], y[j], z[0]), (x[i], y[j], z[1]), radius, color)

    def dashes(self, a, b, color, dash=9, gap=6, width=1.6):
        a, b = np.array(a, float), np.array(b, float)
        length = float(np.linalg.norm(b-a))
        turn = rot(yaw=atan2(*(b-a)[1::-1]))
        for s in np.arange(0, length, dash+gap):
            e = min(s+dash, length)
            self.part('dash', a+(b-a)*(s+e)/2/length, (e-s, width, .6), color, turn)

    def fan(self, at, radius, start, sweep, color):
        """Parking sector on the table top, see-through."""
        v = ET.SubElement(self.link, 'visual', name=f'fan_{next(self.n)}')
        tag(v, 'pose', vec((*(float(c)/1000 for c in at), 0, 0, 0)))
        line = ET.SubElement(ET.SubElement(v, 'geometry'), 'polyline')
        for x, y in [(0, 0)]+[(radius*cos(t), radius*sin(t)) for t in np.linspace(start, start+sweep, 25)]+[(0, 0)]:
            tag(line, 'point', vec((float(x)/1000, float(y)/1000)))
        tag(line, 'height', .0004)
        paint = ET.SubElement(v, 'material')
        for key in ('ambient', 'diffuse'):
            tag(paint, key, vec((*(c/255 for c in bytes.fromhex(color)), 1)))
        tag(v, 'transparency', .88)

    def floor(self):
        self.part('floor', (0, 0, -10), (8000, 8000, 20), 'b9c4cf')
        for i in range(-10, 11):
            color = '7c8a99' if i == 0 else 'a3b0bd'
            self.part('grid', (i*100, 0, .3), (1.6, 2000, .4), color)
            self.part('grid', (0, i*100, .3), (2000, 1.6, .4), color)

    def bench(self):
        self.part('slab', (160, 140, 90), (360, 440, 180), BENCH_GREY)
        self.part('slab', (-130, 80, 89.95), (220, 320, 179.9), BENCH_GREY)
        self.part('mat', (55, 145, TOP+.2), (560, 420, .4), MAT)
        for i in range(17):
            self.part('mat_line', (-225+35*i, 145, TOP+.42), (.9, 420, .1), 'b0bbc6')
            self.part('mat_line', (55, -65+26.25*i, TOP+.42), (560, .9, .1), 'b0bbc6')
        x, y, _ = (1000*v for v in OFFSETS['ng_zone'])
        self.part('ng', (x, y, TOP+2), (88, 68, 4), 'dc2626')
        corners = [(x+sx*44, y+sy*34, TOP+6) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        for a, b in zip(corners, corners[1:]+corners[:1]):
            self.dashes(a, b, 'fee2e2')
        self.tag_code('id0', 0, 0, TOP+1.8, 40, 0)
        prints = logistics_share()/'meshes/print_bambu'
        self.part('slot_frame', (45, 165, TOP), prints/'06_table_dual_slot_unified_v1_mm.stl', SKY, clear=.75, scale=.001)

    def conveyor(self):
        x, y = CONVEYOR
        self.part('belt', (x, y, 209), (112, 295, 58), BELT)
        for s in (-1, 1):
            self.part('wall', (x+68*s, y, 214), (24, 305, 68), WALL)
            self.part('cap', (x, y+152*s, 212), (34, 160), WALL, SIDE)
        self.part('motor', (x+101, y+110, 214), (42, 42, 42), '475569')
        px, py, _ = (1000*v for v in OFFSETS['conveyor_pick_zone'])
        ring = [(px+13*cos(t), py+13*sin(t), TOP+BELT_TOP+1) for t in np.linspace(0, 2*pi, 25)]
        for a, b in zip(ring, ring[1:]):
            self.rod(a, b, 1.6, GREEN)

    def camera(self, eye, target, fov, color):
        """Housing along the picture's width, and the edges of what it sees."""
        eye, target = np.array(eye, float), np.array(target, float)
        ahead = target-eye
        far = float(np.linalg.norm(ahead))
        ahead /= far
        right = np.cross(ahead, [0, 0, 1])
        right /= np.linalg.norm(right)
        up = np.cross(right, ahead)
        turn = np.column_stack((right, up, -ahead))
        self.part('camera', eye, (90, 25, 25), color, turn)
        self.part('lens', eye+13*ahead, (6, 6), '0f172a', turn)
        h = tan(radians(fov/2))*far
        w = h*16/9
        corners = [target+sx*w*right+sy*h*up for sx, sy in ((-1, 1), (1, 1), (1, -1), (-1, -1))]
        for a, b in zip(corners, corners[1:]+corners[:1]):
            self.rod(eye, a, .5, color, .55)
            self.rod(a, b, .5, color, .55)

    def cameras(self):
        self.camera((19, 45, 634), (45, 165, 180), 44, SKY)
        self.camera((354, -134, 433), (191.4, -110, 229), 42.5, GREEN)

    def dock(self):
        x, y = (1000*v for v in OFFSETS['dock_marker_wall'][:2])
        self.part('marker_wall', (x+7, y, 90), (14, 160, 180), '475569')
        self.upright_code(x, y, CAMERA_Z, 50, 10)
        a, b = (1000*v for v in OFFSETS['tb3_dock_deck'][:2])
        self.rod((a+CAMERA_X, b, CAMERA_Z), (x, y, CAMERA_Z), .5, AMBER)
        prints = logistics_share()/'meshes/print_bambu'
        for s, name in ((-1, '03a_dock_guide_left_v1_mm.stl'), (1, '03b_dock_guide_right_v1_mm.stl')):
            self.part('guide', (a+45, b+184*s, 0), prints/name, SLATE, scale=.001)

    def safety(self):
        """The shared zone and parking sectors as drawn on the page. Pictures only, nothing is judged here."""
        (ax, ay, _), (bx, by, _) = (1000*np.array(OFFSETS[k]) for k in ('slot_a_origin', 'slot_b_origin'))
        zone = ((ax+bx)/2, (ay+by)/2, 258), (165, 275, 155)
        self.part('corridor', *zone, SKY, clear=.93)
        self.frame(*zone, SKY)
        x, y = DOBOT
        self.dashes((x-110, y-140, TOP+4), (x+110, y-140, TOP+4), GREEN, 12, 8)
        self.fan((x, y, TOP+1.2), 200, -.85*pi, .55*pi, GREEN)
        x, y, _ = 1000*np.array(OFFSETS['so101_base'])
        self.fan((x, y, TOP+1.8), 180, BENCH['base_yaw_rad']-.65*pi, .35*pi, GREEN)


def waffle(model):
    """The two-tier TB3 of the web viewer on the observer's moving link. Returns False without its meshes."""
    try:
        meshes = Path(get_package_share_directory('turtlebot3_description'))/'meshes'
    except PackageNotFoundError:
        return False
    files = [meshes/n for n in ('bases/waffle_pi_base.stl', 'wheels/left_tire.stl', 'wheels/right_tire.stl',
                                'sensors/lds.stl')]
    if not all(f.is_file() for f in files):
        return False
    link = model.find('link')
    for old in link.findall('visual'):
        link.remove(old)
    draw, back, low = Fixtures(link), 1000*DECK_BACK, 10        # the link is base_link, 10 mm above the floor

    def part(name, x, y, z, size, color, **kw):
        draw.part(name, (x-back, y, z-low), size, color, **kw)
    base, left, right, lidar = files
    part('base', 0, 0, 10, base, '3f4a59', scale=.001)
    part('tire', 64, 144, 33, left, '20262e', scale=.001)
    part('tire', 64, -144, 33, right, '20262e', scale=.001)
    part('lidar', 0, 0, 132, lidar, '475569', scale=.001)
    part('camera', CAMERA_X, 0, CAMERA_Z, (14, 25, 24), '10b981')
    deck = 1000*(OFFSETS['tb3_dock_deck'][2]+OFFSETS['table_height_abs'])-4
    plate, hull = deck-30, 101.5
    part('plate', BODY_X, 0, plate-2, (168, 144, 4), STEEL)
    for x in (-76, 76):
        for y in (-64, 64):
            part('spacer', BODY_X+x, y, (hull+plate-4)/2, (3.3, plate-4-hull), BRASS)
            part('spacer', BODY_X+x, y, deck-15, (3.4, 30), BRASS)
    part('deck', BODY_X, 0, deck, logistics_share()/'meshes/tray/waffle_pi_tray_deck_m3_v3_m.stl', 'd97706')
    return True


def paint(item, color):
    value = vec((*(c/255 for c in bytes.fromhex(color)), 1))
    for old in item.findall('material'):
        item.remove(old)
    material = ET.SubElement(item, 'material')
    for key in ('ambient', 'diffuse'):
        tag(material, key, value)
    tag(material, 'specular', '.12 .12 .12 1')


def dress(root, namespace, camera, top=False):
    """Replace the plain bench with the web viewer's scene, and add the overview camera when asked.

    From the top the two camera housings are left out, because they would cover the arms.
    """
    space = root.find('world')
    field_look.clear(space)
    space.append(ET.fromstring('<scene><ambient>.62 .63 .65 1</ambient><background>.80 .86 .91 1</background>'
                               '<shadows>false</shadows></scene>'))
    for name, direction, color in (('key', '-1 1.2 -1.9', '.50 .50 .50'), ('rim', '1.1 -.9 -.8', '.10 .17 .20')):
        space.append(ET.fromstring(f'<light type="directional" name="{name}"><direction>{direction}</direction>'
                                   f'<diffuse>{color} 1</diffuse></light>'))
    fixed = ET.SubElement(space, 'model', name='field_layout')
    tag(fixed, 'static', 'true')
    draw = Scenery(ET.SubElement(fixed, 'link', name='fixtures'))
    for step in (draw.floor, draw.bench, draw.conveyor, draw.dock, draw.safety, *([] if top else [draw.cameras])):
        step()
    for key in LAMPS:
        Fixtures(free_link(space, 'live_'+key)).part('lamp', (0, 0, 0), (8, 8), '18e060')
    waffle(space.find("model[@name='tb3_view']"))
    for letter, color in (('a', '10b981'), ('b', '3b82f6')):
        for item in space.findall(f"model[@name='tray_{letter}']//visual"):
            paint(item, color)
    for item in space.findall("model[@name='so101']//visual"):
        paint(item, '2b323c' if 'sts3215' in (item.findtext('.//uri') or '') else 'f59e0b')
    for item in space.findall("model[@name='dobot_view']//visual"):
        uri = item.findtext('.//uri') or ''
        paint(item, SKY if 'suction' in uri else '3b4450' if 'Link4' in uri or 'Link2' in uri else 'f3f5f8')
    eye, target, tall = (TOP_EYE, TOP_TARGET, TOP_VFOV) if top else (EYE, TARGET, VFOV)
    fov = 2*atan2(tan(radians(tall/2))*PIXELS[0], PIXELS[1])
    field_look.overview(space, namespace, camera, field_look.aim(eye, target), fov, PIXELS)
