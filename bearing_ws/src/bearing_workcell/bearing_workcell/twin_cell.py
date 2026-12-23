"""Dobot, TB3, trays and bearings for the read-only Gazebo observer. No field I/O here.

Robot poses are measured. Trays and bearings have no trackers: they follow the measured
gripper, suction cup or AMR deck, combined with the master's slot states and counts.
"""
from math import atan2, cos, hypot, pi, sin
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from . import kinematics
from .geometry import add_bearing, shape, tag, vec
from .settings import BENCH, OFFSETS, timeout
from .tray_profile import V2

SLOTS = {'SLOT_A': 'slot_a_origin', 'SLOT_B': 'slot_b_origin'}
DOBOT = tuple(f'dobot_joint_{i}' for i in range(1, 5))
PART = 'part_live'
HIDDEN = (0., 0., -1., 0.)
DECK_BACK = .064                    # deck centre behind base_link
# Dobot Magician links as in bearing_logistics.dobot_adapter (m)
REAR, FORE, REACH, DROP, SHOULDER = .135, .147, .060, .055, .311
# Part B's measured home, firmware joints (0.00, 3.02, 13.71, 0.00) deg: between the two trays.
DOBOT_HOME = [0., .0527, pi/2+.2393-.0527, -.2393]
FEED_M, FEED_S = .200, 6.23         # conveyor RPi staging values, 9950 steps
JAW_CHANGE = .02


def logistics_share():
    """Part B's models: the installed copy, or the source tree when the install predates them."""
    source = Path(__file__).resolve().parents[2]/'bearing_logistics'
    try:
        share = Path(get_package_share_directory('bearing_logistics'))
    except PackageNotFoundError:
        return source
    return share if (share/'meshes/tray').is_dir() else source


def docked_base():
    x, y, _ = OFFSETS['tb3_dock_deck']
    return x+DECK_BACK, y, 0.


def deck_top():
    """Height of the tray support on the AMR above the floor."""
    return OFFSETS['tb3_dock_deck'][2]+OFFSETS['table_height_abs']


def compose(a, b):
    x, y, t = a
    return x+cos(t)*b[0]-sin(t)*b[1], y+sin(t)*b[0]+cos(t)*b[1], t+b[2]


def inverse(a):
    x, y, t = a
    return -cos(t)*x-sin(t)*y, sin(t)*x-cos(t)*y, -t


class Odometry:
    """Place odometry in the cell frame each time the docking marker is seen."""
    def __init__(self):
        self.anchor = None

    def base(self, odom, marker):
        if odom is None:
            return None
        if marker is not None:
            dx, dy, yaw = marker[0]/1000, marker[1]/1000, marker[2]*pi/180
            at = compose(docked_base(), inverse((dx, dy, yaw)))
            self.anchor = compose(at, inverse(tuple(odom)))
        return None if self.anchor is None else compose(self.anchor, tuple(odom))


def cup(q):
    """Suction cup in the cell frame. Joint 2 from vertical, joint 3 relative to the rear arm."""
    r = REAR*sin(q[1])+FORE*sin(q[1]+q[2])+REACH
    z = SHOULDER+REAR*cos(q[1])+FORE*cos(q[1]+q[2])-DROP
    x, y, _ = OFFSETS['dobot_base']
    return x+r*cos(q[0]), y+r*sin(q[0]), z


def jaw_point(q, yaw):
    p, _ = kinematics.forward(q[:5])
    x, y, z = OFFSETS['so101_base']
    return (x+cos(yaw)*p[0]-sin(yaw)*p[1], y+sin(yaw)*p[0]+cos(yaw)*p[1],
            z+OFFSETS['table_height_abs']+p[2])


class Objects:
    """Where trays and bearings belong, given one snapshot at a time."""
    def __init__(self, base_yaw):
        self.yaw, self.table = base_yaw, OFFSETS['table_height_abs']
        self.tray = {s: self.home(s) for s in SLOTS}
        self.held_tray = self.riding = None     # slot of the tray under the cup, and of the one on the AMR
        self.suction = False
        self.feed = self.ran = self.part = None     # seconds the belt has carried the part, last moving tick
        self.jaw = None             # [holding, extreme jaw angle] or 'released'
        self.seen = {}
        self.ready = None           # jaw angle while open around the part, without a master's phase
        self.placed = set()         # (slot, pocket) filled as seen from the jaws alone

    def home(self, slot):
        x, y, z = OFFSETS[SLOTS[slot]]
        return x, y, z+self.table, 0.

    def trays(self, state):
        cell, q, base = state.get('cell'), state.get('dobot'), state.get('tb3')
        fsm = dict(zip(SLOTS, (c[0] for c in cell[3:]))) if cell else {}
        deck = None
        if base:
            x, y, yaw = compose(tuple(base), (-DECK_BACK, 0., 0.))
            deck = (x, y, deck_top(), yaw)
        sucking = state.get('suction')
        if q and sucking is not None and sucking != self.suction:
            x, y, _ = cup(q)
            if sucking:
                near = min(SLOTS, key=lambda s: hypot(x-self.tray[s][0], y-self.tray[s][1]))
                if hypot(x-self.tray[near][0], y-self.tray[near][1]) < .04:
                    self.held_tray = near
                    self.riding = None if self.riding == near else self.riding
            else:
                left, self.held_tray = self.held_tray, None     # stays where the cup left it until the master reports
                if left and not cell:
                    x, y, _, _ = self.tray[left]
                    if deck and hypot(x-deck[0], y-deck[1]) < .06:
                        self.riding = left
                    elif hypot(x-self.home(left)[0], y-self.home(left)[1]) < .04:
                        self.tray[left] = self.home(left)
            self.suction = sucking
        if cell:
            self.riding = None
        elif self.riding and deck:
            self.tray[self.riding] = deck
        for slot, name in fsm.items():
            if slot == self.held_tray:
                continue
            if name in ('READY_EMPTY', 'LOADING', 'FULL_WAIT'):
                self.tray[slot] = self.home(slot)
            elif name == 'ON_AMR':
                self.tray[slot] = deck or HIDDEN
        if self.held_tray and q:
            x, y, z = cup(q)
            self.tray[self.held_tray] = (x, y, z-V2.height_m, 0.)

    def live_part(self, state, now):
        """One bearing: on the moving belt (estimated), in the jaws, or just released."""
        cell, q = state.get('cell'), state.get('arm')
        px, py, pz = OFFSETS['conveyor_pick_zone']
        half = BENCH['bearings']['608ZZ'][2]/2
        stop = (px, py, pz+self.table+half, 0.)
        belt, phase = state.get('belt'), cell[0] if cell else None
        if belt == 'MOVING':
            self.feed = 0. if self.feed is None else self.feed+(now-self.ran if self.ran is not None else 0.)
            self.ran = now
            left = max(0., 1-self.feed/FEED_S)*FEED_M
            self.part, self.jaw, self.ready = (px, py-left, *stop[2:]), None, None
            return
        self.ran = None
        if self.feed is not None:
            # A short DONE can fall between two packets: the time run or the next phase tells as well.
            if (belt != 'DONE' and self.feed < .9*FEED_S
                    and phase not in ('INSPECT', 'PICK', 'PLACE_OK', 'PLACE_NG')):
                return                      # the belt stopped on the way, and so did the part
            self.feed, self.part = None, stop
        if cell is None:
            self.grasp(q)
            return
        if phase not in ('INSPECT', 'PICK', 'PLACE_OK', 'PLACE_NG'):
            if phase is not None and state.get('belt') != 'DONE':
                self.part = self.jaw = None
            return
        if self.part is None and phase in ('INSPECT', 'PICK') and self.jaw is None:
            self.part = stop
        if q and phase != 'INSPECT' and self.jaw != 'released':
            grip = q[5]
            if self.jaw is None:
                self.jaw = [False, grip]
            holding, extreme = self.jaw
            extreme = min(extreme, grip) if holding else max(extreme, grip)
            if holding and grip > extreme+JAW_CHANGE:
                self.jaw = 'released'       # leave it there until the next part
                return
            elif not holding and grip < extreme-JAW_CHANGE:
                holding, extreme = True, grip
            self.jaw = [holding, extreme]
            if holding:
                x, y, z = jaw_point(q, self.yaw)
                self.part = (x, y, z, 0.)

    def grasp(self, q):
        """Without the master's phase: jaws that close where the part lies take it, and opening leaves it.

        Samples may be seconds apart, so the closed jaws may first be seen on their way up.
        """
        if not q or self.part is None:
            return
        grip, jaws = q[5], jaw_point(q, self.yaw)
        if self.jaw is None or self.jaw == 'released':
            if self.ready is not None and grip < self.ready-JAW_CHANGE:
                self.jaw, self.ready = [True, grip], None
            elif hypot(jaws[0]-self.part[0], jaws[1]-self.part[1]) < .03 and abs(jaws[2]-self.part[2]) < .06:
                self.ready = max(grip, self.ready or grip)
                return
            else:
                self.ready = None
                return
        self.jaw[1] = min(self.jaw[1], grip)
        if grip <= self.jaw[1]+JAW_CHANGE:
            self.part = (*jaws, 0.)
            return
        self.jaw = 'released'
        near = []
        for slot, tray in self.tray.items():
            for i, (dx, dy) in enumerate(V2.pockets()):
                x, y, _ = compose((tray[0], tray[1], tray[3]), (dx, dy, 0.))
                near.append((min(hypot(x-p[0], y-p[1]) for p in (self.part, jaws)), slot, i))
        distance, slot, i = min(near)
        if distance < .02:
            if (slot, i) in self.placed:        # a pocket filled twice means a new, empty tray
                self.placed = {p for p in self.placed if p[0] != slot}
            self.placed.add((slot, i))
            self.part = None

    def update(self, state, now):
        self.trays(state)
        self.live_part(state, now)
        poses = {'tb3_view': (*state['tb3'][:2], .01, state['tb3'][2]) if state.get('tb3') else HIDDEN}
        poses['dobot_view'] = (0., 0., 0. if state.get('dobot') else -1., 0.)
        cell = state.get('cell')
        counts = dict(zip(SLOTS, (c[1] for c in cell[3:]))) if cell else {}
        if cell:
            self.seen, self.placed = counts, set()
        for slot, tray in self.tray.items():
            letter = slot[-1].lower()
            poses['tray_'+letter] = tray
            for i, (dx, dy) in enumerate(V2.pockets()):
                x, y, yaw = compose((tray[0], tray[1], tray[3]), (dx, dy, 0.))
                shown = i < self.seen.get(slot, 0) or (slot, i) in self.placed
                z = tray[2]+V2.seat_m+BENCH['bearings']['608ZZ'][2]/2
                poses[f'part_{letter}{i+1}'] = (x, y, z, yaw) if shown else HIDDEN
        poses[PART] = self.part or HIDDEN
        return poses


def free_link(space, name):
    model = ET.SubElement(space, 'model', name=name)
    tag(model, 'pose', vec((0, 0, -1, 0, 0, 0)))
    link = ET.SubElement(model, 'link', name='body')
    tag(link, 'kinematic', 'true')
    tag(link, 'gravity', 'false')
    return link


def _strip(model):
    for parent in list(model.iter()):
        for child in list(parent):
            if child.tag in ('sensor', 'plugin', 'collision'):
                parent.remove(child)


def _dobot(directory, share):
    text = subprocess.check_output(['xacro', str(share/'urdf/dobot_magician_gazebo.urdf.xacro'),
                                    'include_tb3_pad:=false', 'include_bench:=false'], text=True)
    urdf = ET.fromstring(text.replace('package://bearing_logistics', share.as_uri()))
    for item in urdf.findall('gazebo')+urdf.findall('ros2_control'):
        urdf.remove(item)
    # Keep the base free of the world joint so the whole display model can be hidden.
    for item in urdf.findall('joint'):
        if item.find('parent').get('link') == 'world':
            urdf.remove(item)
    urdf.remove(urdf.find("link[@name='world']"))
    path = directory/'dobot.urdf'
    path.write_text(ET.tostring(urdf, encoding='unicode'))
    data = subprocess.check_output(['gz', 'sdf', '-p', str(path)], timeout=timeout('pick_place_action'))
    model = ET.fromstring(data).find('model')
    model.set('name', 'dobot_view')
    _strip(model)
    for link in model.findall('link'):
        for old in link.findall('kinematic')+link.findall('gravity'):
            link.remove(old)
        tag(link, 'kinematic', 'true')
        tag(link, 'gravity', 'false')
    return model


def _waffle(link, share):
    try:
        root = Path(get_package_share_directory('turtlebot3_gazebo'))/'models'
        source = ET.parse(root/'turtlebot3_waffle_pi/model.sdf').getroot()
        for i, visual in enumerate(source.iter('visual')):
            for uri in visual.iter('uri'):
                if uri.text.startswith('model://'):
                    uri.text = (root/uri.text[8:]).as_uri()
            visual.set('name', f'part_{i}')
            link.append(visual)
    except (PackageNotFoundError, FileNotFoundError):
        shape(link, 'hull', (-.064, 0, .075), (.266, .266, .13), '.12 .13 .15', False)
        for side in (-1, 1):
            shape(link, f'wheel{side}', (0, side*.144, .033), (.033, .018), '.05 .05 .05', False, (pi/2, 0, 0))
    deck = share/'meshes/tray/waffle_pi_tray_deck_m3_v3_m.stl'
    shape(link, 'deck', (-DECK_BACK, 0, .184-.01), deck.as_uri(), '0.88 0.62 0.16', False)


def add_models(root, directory, namespace):
    """Append display-only models. Every one starts below the floor."""
    space = root.find('world')
    share = logistics_share()
    for slot in SLOTS.values():         # static bench trays of the older pitch
        old = space.find(f"model[@name='route_{slot}']")
        if old is not None:
            space.remove(old)
    # Bench outline with the docking cut-out, as in the full-process demo world.
    bench = space.find("model[@name='test_cell']/link")
    for item in [v for v in bench if v.get('name') == 'table']:
        bench.remove(item)
    table = OFFSETS['table_height_abs']
    shape(bench, 'table_main', (.18, .04, table/2), (.40, .76, table), '.34 .43 .48', False)
    shape(bench, 'table_shelf', (-.13, .08, table/2), (.22, .32, table), '.34 .43 .48', False)
    state = ET.SubElement(space, 'plugin', name='view_state', filename='libgazebo_ros_state.so')
    tag(ET.SubElement(state, 'ros'), 'namespace', namespace)
    tag(state, 'update_rate', 1000/BENCH['poll_ms'])
    model = _dobot(directory, share)
    space.append(model)
    tag(model, 'pose', vec((0, 0, -1, 0, 0, 0)))
    for plugin in ('joint_pose_trajectory', 'joint_state_publisher'):
        element = ET.SubElement(model, 'plugin', name='dobot_'+plugin, filename='libgazebo_ros_'+plugin+'.so')
        tag(ET.SubElement(element, 'ros'), 'namespace', namespace+'/dobot')
        tag(element, 'update_rate', 1000/BENCH['poll_ms']*2)
        if plugin == 'joint_state_publisher':
            for name in DOBOT:
                tag(element, 'joint_name', name)
    _waffle(free_link(space, 'tb3_view'), share)
    mesh = (share/'meshes/tray/suction_tray_v2_m.stl').as_uri()
    for letter, color in (('a', '0.12 0.72 0.44'), ('b', '0.18 0.62 0.90')):
        shape(free_link(space, 'tray_'+letter), 'tray', (0, 0, 0), mesh, color, False)
    for name in [f'part_{s}{i}' for s in 'ab' for i in range(1, 7)]+[PART]:
        add_bearing(root, '608ZZ', directory, name, (0, 0, -1))
        body = space.find(f"model[@name='{name}']/link")
        body.remove(body.find('collision'))
        tag(body, 'kinematic', 'true')
        tag(body, 'gravity', 'false')


def names():
    return ['tb3_view', 'dobot_view', 'tray_a', 'tray_b', PART]+[f'part_{s}{i}' for s in 'ab' for i in range(1, 7)]


def dobot_solve(x, y, z):
    """Inverse of cup(), used by the synthetic demo."""
    bx, by, _ = OFFSETS['dobot_base']
    r, h = hypot(x-bx, y-by)-REACH, z+DROP-SHOULDER
    d = hypot(r, h)
    if not abs(REAR-FORE) < d < REAR+FORE:
        raise ValueError('Demo target out of reach')
    from math import acos
    j2 = atan2(r, h)-acos((REAR**2+d**2-FORE**2)/(2*REAR*d))
    j3 = pi-acos((REAR**2+FORE**2-d**2)/(2*REAR*FORE))
    return [atan2(y-by, x-bx), j2, j3, pi/2-j2-j3]


def demo(t):
    """A synthetic 40 s story in the live snapshot format. Returns None at the end."""
    table, (px, py, pz) = OFFSETS['table_height_abs'], OFFSETS['conveyor_pick_zone']
    ax, ay, _ = OFFSETS['slot_a_origin']
    dx, dy = V2.pockets()[5]
    wide, shut = .35, .05

    def path(points, t):
        for (t0, a), (t1, b) in zip(points, points[1:]):
            if t < t1:
                k = (1-cos(pi*max(0., t-t0)/(t1-t0)))/2
                return [p+(q-p)*k for p, q in zip(a, b)]
        return list(points[-1][1])

    def arm(x, y, z, grip):
        return kinematics.solve(x, y, z, grip)
    hover, pick = arm(px, py, .075, wide), arm(px, py, pz+.0035, wide)
    over, seat = arm(ax+dx, ay+dy, .055, shut), arm(ax+dx, ay+dy, .0145, shut)

    def jaw(q, g):
        return [*q[:5], g]
    q = path([(0, hover), (7, hover), (8, pick), (9, jaw(pick, shut)), (10, jaw(hover, shut)), (12, over),
              (13, seat), (14, jaw(seat, wide)), (15, jaw(over, wide)), (17, hover)], t)
    base = docked_base()
    far = (base[0]-.45, base[1], 0.)
    odom = path([(0, far), (14, far), (18, base), (26, base), (31, far)], t)
    top = table+V2.height_m
    rest, a_up, a_on = DOBOT_HOME, dobot_solve(ax, ay, .28), dobot_solve(ax, ay, top)
    deck = OFFSETS['tb3_dock_deck']
    d_up, d_on = dobot_solve(*deck[:2], .30), dobot_solve(*deck[:2], deck_top()+V2.height_m)
    dobot = path([(0, rest), (18, rest), (19, a_up), (20, a_on), (20.5, a_on), (21.5, a_up), (23.5, d_up),
                  (24.5, d_on), (25, d_on), (26, d_up), (29, rest)], t)
    count = 5 if t < 15 else 6
    phase = 'IDLE' if t < 6.3 else 'INSPECT' if t < 7 else 'PICK' if t < 10 else 'PLACE_OK' if t < 15 else 'IDLE'
    fsm = 'LOADING' if t < 15 else 'FULL_WAIT' if t < 18 else 'HANDOVER_LOCKED' if t < 25 else 'ON_AMR'
    if t > 33:
        return None
    state = dict(arm=q, dobot=dobot, suction=20.2 < t < 24.8, belt='MOVING' if t < 6 else 'DONE' if t < 6.3 else 'IDLE',
                 odom=odom, cell=[phase, 'DEMO', False, [fsm, count], ['READY_EMPTY', 0]])
    if hypot(odom[0]-base[0], odom[1]-base[1]) < .5:
        gap = compose(inverse(tuple(odom)), base)
        state['marker'] = [gap[0]*1000, gap[1]*1000, gap[2]*180/pi]
    return state
