"""Virtual packing and shipping line in RoboDK, started when the real AMR drives off with a tray.

One way only: it reads /cell/state and /odom and moves simulated machines. Nothing here has a physical
counterpart, so its timing and counts are never experiment results.
"""
import argparse
from collections import Counter, deque
from math import atan2, cos, degrees, hypot, isfinite, pi, sin
import os
from pathlib import Path
import sys
from time import monotonic, sleep

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from .settings import BENCH
from .tray_profile import V2
from .twin_cell import logistics_share

STATION = 'Bearing shipping'
SLOTS = ('SLOT_A', 'SLOT_B')
CAPACITY = 6
FRAME_S = 1/25
MOVED_M = .03                   # more than odometry noise while the TB3 stands

# Floor layout, mm. The packing robot is at the origin, the conveyor runs along +X.
PACK, PALLETIZER = (0., 0., 200.), (2000., -60., 200.)
DOCK = (0., -650.)              # tray centre when the TB3 has parked
AWAY = -1700.                   # where the TB3 waits, at the end of the floor
EMPTIES = (620., -330., 200.)
BELT_Y, BELT_Z = 600., 400.
BOX_IN, BOX_PACK, SEALER, BOX_OUT = -500., 0., 950., 2000.
AGV, AGV_TOP = (2000., -760.), 423.  # top of the pallet on the AMR's 383 mm deck
HOLD = (2640., 60., 400.)       # cartons with missing bearings wait here for a person
BOARD = (300., 1010., 1400.)     # top left corner of the status board
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
LINE_GAP = 2600.                # next line behind this one, along +Y
DECK_TOP, DECK_BACK = 200., 64.
TRAY_H = V2.height_m*1000
WALL, BOX = 3., (147., 112.)    # carton outside, mm
SAFE = 300.                     # approach height above every pick and place
TOOL = 120.


class Departures:
    """One event per tray, when the loaded TB3 starts to move. What it does afterwards does not matter."""
    def __init__(self):
        self.tray = self.stood = self.at = None
        self.sent = False

    def state(self, cell):
        """`cell` is Observations' row. Returns (slot, bearing count) if the move itself was not seen."""
        amr = cell[1]
        if amr == 'TRAY_LOADED':
            if self.tray is None and not self.sent:
                for slot, (fsm, count) in zip(SLOTS, cell[3:]):
                    if fsm == 'ON_AMR':
                        self.tray, self.stood = (slot, count), self.at
        elif amr == 'MOVING_NEXT':      # at the drop-off: it must have moved, so odometry was missing
            return self.go()
        elif amr not in ('LOAD_ERROR', 'RECOVERING_LOAD'):
            self.tray, self.sent = None, False
        return None

    def odom(self, x, y):
        """Returns (slot, bearing count) once the TB3 has left the place where it was loaded."""
        self.at = x, y
        if self.tray is None:
            return None
        if self.stood is None:
            self.stood = self.at
        return self.go() if hypot(x-self.stood[0], y-self.stood[1]) > MOVED_M else None

    def go(self):
        tray, self.tray = self.tray, None
        self.sent |= tray is not None
        return tray


class Trips:
    """The same event from part B's `tb3` packets, when no master reports: the TB3 leaves the dock."""
    def __init__(self):
        self.armed = self.stood = None      # not known until it is seen at the dock

    def loaded(self):
        """The Dobot took a tray: a trip that was broken off is over, and `odom` near zero starts the next one."""
        if not self.armed:
            self.armed = self.stood = None

    def packet(self, row):
        if row['state'] == 'DOCKED':
            self.armed, self.stood = True, None
            return False
        x, y = map(float, row['odom'][:2])
        if self.armed is None:
            self.armed = hypot(x, y) < .01
        if self.stood is None:
            self.stood = x, y
        if not self.armed or not hypot(x-self.stood[0], y-self.stood[1]) > MOVED_M:
            return False
        self.armed = False                  # once, also when docking is tried again on the way back
        return True


def box_mesh(x, y, z, size):
    """Triangles of a block centred on x, y with its underside at z."""
    a, b, h = size[0]/2, size[1]/2, size[2]
    p = [(x+i*a, y+j*b, z+k*h) for k in (0, 1) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    quads = ((3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))
    return [list(p[i]) for q in quads for i in (q[0], q[1], q[2], q[0], q[2], q[3])]


def ring_mesh(x, y, z, outer, inner, height, n=20):
    rows = []
    for i in range(n):
        a, b = 2*pi*i/n, 2*pi*(i+1)/n

        def at(r, t, k):
            return [x+r*cos(t), y+r*sin(t), z+k*height]
        quads = [(at(outer, a, 0), at(outer, b, 0), at(outer, b, 1), at(outer, a, 1)),
                 (at(inner, a, 1), at(outer, a, 1), at(outer, b, 1), at(inner, b, 1))]
        if inner:
            quads.append((at(inner, b, 0), at(inner, a, 0), at(inner, a, 1), at(inner, b, 1)))
        for q in quads:
            rows += [q[k] for k in (0, 1, 2, 0, 2, 3)]
    return rows


def text_mesh(text, pixel, size=22):
    """Thin triangles for one line of text, one run of pixels at a time, facing -Y."""
    from PIL import Image, ImageDraw, ImageFont
    font = ImageFont.truetype(FONT, size)
    image = Image.new('1', (int(font.getlength(text))+4, size+10))
    ImageDraw.Draw(image).text((0, -4), text, 1, font=font)
    width, height = image.size
    data, rows = image.load(), []
    for v in range(height):
        u = 0
        while u < width:
            if not data[u, v]:
                u += 1
                continue
            end = u
            while end < width and data[end, v]:
                end += 1
            q = [[a*pixel, 0., -b*pixel] for a, b in ((u, v), (end, v), (end, v+1), (u, v+1))]
            rows += [q[k] for k in (0, 2, 1, 0, 3, 2)]
            u = end
    return rows


AMR_TEXT = {'WAIT_TRAY': '트레이 대기', 'TRAY_FULL': '트레이 완성', 'DOCKED': '적재 도킹', 'TRAY_LOADED': '하역장으로 이동',
            'MOVING_NEXT': '하역장 도착', 'RETURN_DOCKED': '빈 트레이 복귀', 'LOAD_ERROR': '적재 오류',
            'RECOVERING_LOAD': '적재 재시도', 'RETURN_DOCK_ERROR': '복귀 도킹 오류', 'RECOVERING_RETURN_DOCK': '복귀 도킹 재시도',
            'RETURN_HANDOVER_ERROR': '트레이 회수 오류', 'RECOVERING_RETURN_HANDOVER': '트레이 회수 재시도'}


def trip_status(state, age):
    if state is None:
        return status(None)
    if state == 'DOCKED':
        return '실물 TB3 도킹', False
    return ('실물 TB3 이동 중', False) if age < 2 else ('실물 TB3 정지 또는 신호 대기', False)


def status(cell):
    """Board line for the real cell: text and whether it needs attention. None means no fresh state."""
    if cell is None:
        return '실물 신호 없음', True
    amr = AMR_TEXT.get(cell[1], cell[1])
    if cell[2]:
        return f'실물 비상정지   TB3 {amr}', True
    slots = '  '.join(f'{name[-1]} {count}/{CAPACITY}' for name, (_, count) in zip(SLOTS, cell[3:]))
    return f'실물 TB3 {amr}   {slots}', 'ERROR' in cell[1] or cell[0] == 'ERROR'


def plan(counts, per_box, per_pallet):
    """What a finite run must end with: shipped cartons, held cartons."""
    boxes = [counts[i:i+per_box] for i in range(0, len(counts)//per_box*per_box, per_box)]
    held = sum(min(b) < CAPACITY for b in boxes)
    return (len(boxes)-held)//per_pallet*per_pallet, held


def smooth(k):
    return (1-cos(pi*k))/2


def view(eye, target):
    """RoboDK view pose: scene in camera axes, X right, Y up, Z towards the viewer."""
    z = [a-b for a, b in zip(eye, target)]
    n = sum(v*v for v in z)**.5
    z = [v/n for v in z]
    n = (z[0]**2+z[1]**2)**.5
    x = [-z[1]/n, z[0]/n, 0.]
    y = [z[1]*x[2]-z[2]*x[1], z[2]*x[0]-z[0]*x[2], z[0]*x[1]-z[1]*x[0]]
    return [[*axis, -sum(a*b for a, b in zip(axis, eye))] for axis in (x, y, z)]+[[0, 0, 0, 1]]


def wide(lines):
    """Camera position and target that show every line."""
    n = lines-1
    if lines == 3:      # from the door corner: fills a 16:9 picture and no line hides another
        return (5850., -6100., 4650.), (1350., 1750., 520.)
    return (2300.-700*n, -5000.-1100*n, 3000.+1500*n), (1150.+50*n, 1100.*n, 480.-60*n)


class Plant:
    """One RoboDK station with one or more lines. Line 1 may follow the real TB3, the others never do."""
    def __init__(self, sdk, trays_per_box, boxes_per_pallet, speed, *, lines=1, live=False, fast=False, tour=False):
        sys.path.insert(0, str(sdk/'Python'))
        from robodk import robolink, robomath
        robolink.Robolink.NODELAY = True        # otherwise every call waits 40 ms for a TCP ACK
        self.sdk, self.m = sdk, robomath
        self.rdk = robolink.Robolink(args=[])
        self.speed, self.fast, self.t = speed, fast, 0.
        for old in self.rdk.getOpenStations():
            if old.Name() == STATION:
                old.Delete()
        self.station = self.rdk.AddStation(STATION)
        self.lines, self.total = [], None
        self.rdk.Render(False)
        try:
            for i in range(lines):
                self.lines.append(Line(self, i+1, trays_per_box, boxes_per_pallet, real=live and i == 0))
            # Everything enabled except the reference-frame arrows and the item tree, which covers the scene
            # (FLAG_ROBODK_REFERENCES_VISIBLE, FLAG_ROBODK_TREE_VISIBLE); main() brings the tree back.
            self.rdk.setFlagsRoboDK(0xFFFF & ~0x4000 & ~0x2000)
            self.rdk.Command('ShowText', 0)     # item names clutter the scene; main() restores this
            self.rdk.setViewPose(self.m.Mat(view(*wide(lines))))
        except BaseException:
            self.rdk.Render(True)
            raise
        self.tour = self.camera() if tour else None

    def step(self, dt):
        self.t += dt*self.speed
        for line in self.lines:
            line.advance(self.t)
        if self.tour:
            next(self.tour)
        self.refresh()
        if not self.fast:
            self.rdk.Render(False)      # draw once now, and not on every single change

    def refresh(self):
        """Plant total above the last line, only when there is more than one."""
        if self.fast or len(self.lines) < 2:
            return
        done = [sum(line.shipped[k] for line in self.lines) for k in ('boxes', 'bearings')]
        text = f'전체 {len(self.lines)}개 라인   출하 상자 {done[0]}   베어링 {done[1]}개'
        if self.total and self.total[0] == text:
            return
        last = self.lines[-1]
        if self.total:
            self.total[1].Delete()
        else:
            last.block('Total board', 1400, 1100, 1780, (3300, 24, 260), [.07, .10, .15, 1], last.floor)
            for x in (-150, 2950):
                last.block('Total board leg', x, 1130, 0, (60, 40, 2040), [.55, .58, .62, 1], last.floor)
        item = last.shape('Total text', text_mesh(text, 6.5), [1, .82, .25, 1], last.floor)
        item.setPose(last.at(-150, 1080, 2010))
        self.total = (text, item)

    def camera(self):
        """Presentation tour: overview, then unloading, sealing, palletizing and the door of line 1."""
        far = wide(len(self.lines))
        shots = [far, ((-900., -2100., 1300.), (150., -150., 350.)), ((700., -1900., 1500.), (900., 600., 720.)),
                 ((3300., -2300., 1500.), (2150., -150., 400.)), ((1300., -2700., 1500.), (2900., -500., 400.))]
        now = far
        while True:
            for shot in shots:
                began = self.t
                while True:
                    k = min(1., (self.t-began)/(2.5*self.speed))
                    eye, target = (tuple(p+(q-p)*smooth(k) for p, q in zip(u, v)) for u, v in zip(now, shot))
                    self.rdk.setViewPose(self.m.Mat(view(eye, target)))
                    yield
                    if k >= 1.:
                        break
                now, began = shot, self.t
                while self.t-began < 6.*self.speed:
                    yield


class Line:
    def __init__(self, plant, number, trays_per_box, boxes_per_pallet, *, real=False):
        self.rdk, self.m, self.sdk, self.fast = plant.rdk, plant.m, plant.sdk, plant.fast
        self.number, self.follows, self.real = number, real, None
        self.per_box, self.per_pallet = trays_per_box, boxes_per_pallet
        self.box_h = 2*WALL+TRAY_H*trays_per_box+4
        self.t = 0.
        # Fast runs keep every robot path and wait, but draw only the end of each motion.
        self.busy, self.dock_s = Counter(), []
        self.arrived, self.held, self.lines = 0, 0, {}
        self.arrivals, self.finished = deque(), deque()
        self.box, self.box_number, self.packed = None, 0, 0
        self.shipped = dict(trays=0, boxes=0, bearings=0)
        self.share = logistics_share()
        self.build()
        self.tasks = [self.packing(), self.shipping()]
        self.refresh()

    # Scene ------------------------------------------------------------------
    def at(self, x, y, z, yaw=0.):
        return self.m.transl(x, y, z)*self.m.rotz(yaw)

    def frame(self, name, x, y, z, parent=None):
        item = self.rdk.AddFrame(name, parent or 0)
        item.setPose(self.at(x, y, z))
        item.setVisible(False, False)       # hides the arrows only, not the children
        return item

    def shape(self, name, triangles, color, parent):
        item = self.rdk.AddShape(triangles)
        item.setName(name)
        item.setParent(parent)
        item.setPose(self.m.eye(4))
        item.setColor(color)
        return item

    def block(self, name, x, y, z, size, color, parent):
        return self.shape(name, box_mesh(x, y, z, size), color, parent)

    def mesh(self, name, path, pose, color, parent):
        item = self.rdk.AddFile(str(path), parent)
        if not item.Valid():
            raise RuntimeError('RoboDK could not load '+str(path))
        item.setName(name)
        item.setPose(pose)
        item.setColor(color)
        return item

    def build(self):
        steel, dark, blue = [.55, .58, .62, 1], [.12, .13, .15, 1], [.16, .32, .55, 1]
        floor = self.floor = self.frame(f'Line {self.number}', 0, (self.number-1)*LINE_GAP, 0)
        self.block('Floor', 1600, -100, -20, (6600, 2600, 20), [.80, .82, .84, 1], floor)
        self.block('Drop-off mark', DOCK[0]+DECK_BACK, DOCK[1], 0, (420, 380, 5), [.95, .75, .1, 1], floor)
        self.block('Shipping lane', 3050, AGV[1], 0, (1500, 800, 5), [.3, .65, .4, 1], floor)
        for side in (-1, 1):
            self.block('Shipping door', 3480, AGV[1]+side*470, 0, (60, 60, 1100), blue, floor)
        self.block('Shipping door beam', 3480, AGV[1], 1100, (60, 1000, 160), blue, floor)
        self.block('Empty tray stand', *EMPTIES[:2], 0, (220, 190, EMPTIES[2]), steel, floor)
        # Conveyor
        x0, x1 = BOX_IN-120, BOX_OUT+140
        middle, length = (x0+x1)/2, x1-x0
        self.block('Belt', middle, BELT_Y, BELT_Z-30, (length, 220, 30), dark, floor)
        for side in (-1, 1):
            self.block('Belt rail', middle, BELT_Y+side*120, BELT_Z-60, (length, 20, 75), steel, floor)
            for i in range(5):
                self.block('Belt leg', x0+80+i*(length-160)/4, BELT_Y+side*110, 0,
                           (40, 40, BELT_Z-60), steel, floor)
        top = BELT_Z+self.box_h+60
        for side in (-1, 1):
            self.block('Sealer side', SEALER, BELT_Y+side*160, 0, (260, 50, top), blue, floor)
        self.block('Sealer head', SEALER, BELT_Y, top, (260, 370, 90), blue, floor)
        # Short cartons, fence and status board
        self.block('Hold stand', *HOLD[:2], 0, (420, 330, HOLD[2]), [.78, .22, .18, 1], floor)
        for i in range(8):
            self.block('Fence post', -700+i*600, 1080, 0, (40, 40, 900), [.95, .75, .1, 1], floor)
        self.block('Fence mesh', 1400, 1080, 100, (4200, 6, 760), [.95, .75, .1, .15], floor)
        x, y, z = BOARD
        self.block('Board', x+640, y+22, z-640, (1360, 24, 680), [.07, .10, .15, 1], floor)
        for side in (60, 1220):
            self.block('Board leg', x+side, y+40, 0, (50, 30, z-620), steel, floor)
        # Robots
        robot = self.sdk/'Library/17-Conveyor Swap/Parts/ABB-CRB-1300-7-1-4.robot'
        self.pack = self.robot('Packing robot', robot, PACK, 12.)
        self.stacker = self.robot('Palletizing robot', robot, PALLETIZER, 30.)
        self.empties = [self.tray('Empty tray', 'SLOT_A', 0, floor, (*EMPTIES[:2], EMPTIES[2]+i*TRAY_H))
                        for i in range(3)]
        self.tb3 = self.waffle(floor)
        self.agv = self.mobile(floor)
        self.new_pallet()

    def robot(self, name, path, base, pad):
        self.block(name+' pedestal', base[0], base[1], 0, (260, 260, base[2]), [.3, .32, .35, 1], self.floor)
        robot = self.rdk.AddFile(str(path), self.floor)
        if not robot.Valid():
            raise RuntimeError('RoboDK could not load the robot')
        robot.setName(name)
        frame = robot.Parent()              # the library file brings its own base frame
        frame.setName(name+' base')
        frame.setParent(self.floor)
        frame.setPose(self.at(*base))
        robot.setPoseFrame(frame)
        tool = robot.AddTool(self.m.transl(0, 0, TOOL), name+' suction')
        tool.AddShape(ring_mesh(0, 0, 0, 14, 0, TOOL-12)+ring_mesh(0, 0, TOOL-12, pad, 0, 12))
        tool.setColor([.15, .15, .17, 1])
        robot.setPoseTool(tool)
        robot.base, robot.tool = base, tool
        robot.setJoints([0, 0, 30, 0, 60, 0])
        return robot

    def tray(self, name, slot, count, parent, xyz):
        color = [.12, .72, .44, 1] if slot == 'SLOT_A' else [.18, .62, .90, 1]
        path = self.share/'meshes/tray/suction_tray_v2_mm.stl'
        item = self.mesh(name, path, self.at(*xyz), color, parent)
        rows = []
        bore, outer, height = (1000*v for v in BENCH['bearings']['608ZZ'][:3])
        for x, y in V2.pockets()[:count]:
            rows += ring_mesh(x*1000, y*1000, V2.seat_m*1000, outer/2, bore/2, height)
        if rows:
            self.shape('Bearings', rows, [.78, .80, .84, 1], item)
        return item

    def waffle(self, floor):
        frame = self.frame('TB3', AWAY, DOCK[1], 0, floor)
        dark = [.18, .18, .20, 1]
        try:
            root = Path(get_package_share_directory('turtlebot3_description'))/'meshes'
            self.mesh('TB3 body', root/'bases/waffle_pi_base.stl', self.at(-64, 0, 10), dark, frame)
            for side, name in ((1, 'left'), (-1, 'right')):
                self.mesh('TB3 wheel', root/f'wheels/{name}_tire.stl', self.at(0, side*144, 33), dark, frame)
            self.mesh('TB3 lidar', root/'sensors/lds.stl', self.at(-64, 0, 132), dark, frame)
        except PackageNotFoundError:
            self.block('TB3 body', -64, 0, 10, (270, 300, 130), dark, frame)
        self.mesh('TB3 tray deck', self.share/'meshes/tray/waffle_pi_tray_deck_m3_v3_mm.stl',
                  self.at(-DECK_BACK, 0, 184), [.88, .62, .16, 1] if self.follows else [.45, .65, .95, 1], frame)
        return frame

    def mobile(self, floor):
        """Omron LD-250 from the RoboDK library, waiting outside the shipping door."""
        frame = self.frame('Shipping AMR', 4300, AGV[1], 0, floor)
        path = self.sdk/'Library/Add-in - Sensor2D safety sensor with AGV/Parts/Omron-LD-250.robot'
        amr = self.rdk.AddFile(str(path), frame)
        if not amr.Valid():
            raise RuntimeError('RoboDK could not load the AMR')
        base = amr.Parent()
        base.setParent(frame)
        base.setPose(self.m.eye(4))
        base.setVisible(False, False)
        amr.setJoints([0, 0, 0, 0])
        return frame

    def new_pallet(self):
        """An empty pallet on the AMR."""
        self.pallet = self.frame('Pallet', 0, 0, 0, self.agv)
        wood = [.76, .58, .36, 1]
        for y in (-140, 0, 140):
            self.block('Pallet runner', 0, y, AGV_TOP-40, (440, 40, 24), wood, self.pallet)
        self.block('Pallet deck', 0, 0, AGV_TOP-16, (440, 320, 16), wood, self.pallet)
        self.load = []

    def carton(self):
        self.box_number += 1
        brown, w, d, h = [.80, .62, .40, 1], *BOX, self.box_h
        box = self.frame(f'Carton {self.box_number}', BOX_IN, BELT_Y, BELT_Z, self.floor)
        rows = box_mesh(0, 0, 0, (w, d, WALL))
        for s in (-1, 1):
            rows += box_mesh(s*(w-WALL)/2, 0, 0, (WALL, d, h))+box_mesh(0, s*(d-WALL)/2, 0, (w, WALL, h))
        self.shape('Carton', rows, brown, box)
        box.flaps = []
        for s in (-1, 1):
            hinge = self.frame('Flap', 0, s*d/2, h, box)
            self.block('Flap', 0, -s*d/4, 0, (w, d/2, 1.5), brown, hinge)
            box.flaps.append((s, hinge))
        self.flaps(box, 0.)
        box.trays, box.bearings, box.short = 0, 0, False
        return box

    def flaps(self, box, closed):
        for s, hinge in box.flaps:
            hinge.setPose(self.m.transl(0, s*BOX[1]/2, self.box_h)*self.m.rotx(-s*(1-closed)*220*pi/180))

    # Motion: every generator advances once per frame ----------------------------
    def over(self, seconds, act):
        start = self.t
        while self.fast and self.t-start < seconds:
            yield
        while True:
            k = min(1., (self.t-start)/seconds)
            act(smooth(k))
            if k >= 1.:
                return
            yield

    def slide(self, item, start, end, seconds):
        def act(k):
            item.setPose(self.at(*[a+(b-a)*k for a, b in zip(start, end)]))
        yield from self.over(seconds, act)

    def ik(self, robot, xyz, near):
        x, y, z = (a-b for a, b in zip(xyz, robot.base))
        pose = self.m.transl(x, y, z)*self.m.rotx(pi)
        q = robot.SolveIK(pose, near, self.m.transl(0, 0, TOOL)).list()
        if len(q) < 6:
            raise ValueError(f'{robot.Name()} cannot reach {xyz}')
        return q[:6]

    def seed(self, robot, xyz):
        """Elbow-up start facing the target, so the arm never flips between stations."""
        return [degrees(atan2(xyz[1]-robot.base[1], xyz[0]-robot.base[0])), 20, 20, 0, 50, 0]

    def visit(self, robot, xyz, action):
        """Joint move above the point, straight down, act, straight up."""
        began, above = self.t, (*xyz[:2], xyz[2]+SAFE)
        steps, q = [], self.ik(robot, above, self.seed(robot, xyz))
        for i in range(13):
            q = self.ik(robot, (*xyz[:2], xyz[2]+SAFE*(1-i/12)), q)
            if steps and max(abs(a-b) for a, b in zip(q, steps[-1])) > 40:
                raise ValueError(f'{robot.Name()} would flip above {xyz}')
            steps.append(q)
        yield from self.joints(robot, steps[0])

        def descend(k):
            f = min(k*12, 11.999)
            i = int(f)
            robot.setJoints([a+(b-a)*(f-i) for a, b in zip(steps[i], steps[i+1])])
        yield from self.over(.9, descend)
        action()
        yield from self.over(.25, lambda k: None)
        yield from self.over(.7, lambda k: descend(1-k))
        self.busy[robot.Name()] += self.t-began

    def joints(self, robot, target):
        start = robot.Joints().list()[:6]
        longest = max(abs(a-b) for a, b in zip(start, target))
        yield from self.over(max(.5, longest/110), lambda k: robot.setJoints(
            [a+(b-a)*k for a, b in zip(start, target)]))

    def carry(self, robot, item, start, end, parent, place):
        yield from self.visit(robot, start, lambda: item.setParentStatic(robot.tool))

        def release():
            item.setParent(parent)
            item.setPose(self.at(*place))
        yield from self.visit(robot, end, release)

    # Process ----------------------------------------------------------------
    def say(self, text):
        self.refresh()
        if self.fast:
            return
        text = f'Line {self.number}: {text}'
        print(text, flush=True)
        self.rdk.ShowMessage(text, False)

    def refresh(self):
        """Redraw only the board lines that changed."""
        if self.fast:
            return
        done = self.shipped
        white, green, red, gray = [1, 1, 1, 1], [.35, .9, .5, 1], [1, .45, .4, 1], [.62, .70, .80, 1]
        rows = [(f'{self.number}라인 · '+('실물 TB3 연동' if self.follows else '가상 TB3'),
                 green if self.follows else [1, .82, .25, 1], 4.),
                (f'도착 트레이 {self.arrived}   대기 {len(self.arrivals)}', white, 3.4),
                (f'포장 완료 트레이 {self.packed}', white, 3.4),
                (f"출하 상자 {done['boxes']}   베어링 {done['bearings']}개", green, 3.4),
                (f'수량 부족 보류 {self.held}상자', red if self.held else gray, 3.4),
                ('도착: '+('중앙 신호' if self.follows else '모의 데이터')+' · 포장과 출하는 시뮬레이션', gray, 2.4)]
        if self.real:
            rows.append((self.real[0], red if self.real[1] else green, 2.8))
        z = BOARD[2]
        for i, (text, color, pixel) in enumerate(rows):
            if self.lines.get(i, (None,))[0] != (text, color):
                if i in self.lines:
                    self.lines[i][1].Delete()
                item = self.shape('Board text', text_mesh(text, pixel), color, self.floor)
                item.setPose(self.at(BOARD[0]+20, BOARD[1], z))
                self.lines[i] = ((text, color), item)
            z -= pixel*28

    def supply(self, interval, delay):
        """A virtual TB3 brings a full tray at this interval, or later when the last one still waits."""
        due = delay
        while True:
            while self.t < due or self.arrivals:
                yield
            self.arrivals.append((SLOTS[self.arrived % 2], CAPACITY))
            due = max(due+interval, self.t)
            yield

    def feed_box(self):
        self.box = None
        box = self.carton()
        yield from self.slide(box, (BOX_IN, BELT_Y, BELT_Z), (BOX_PACK, BELT_Y, BELT_Z), 1.5)
        self.box = box

    def packing(self):
        yield from self.feed_box()
        while True:
            while not self.arrivals:
                yield
            slot, count = self.arrivals.popleft()
            self.arrived += 1
            self.say(f'TB3 brings {slot}, {count} bearings')
            tray = self.tray('Tray '+slot, slot, count, self.tb3, (-DECK_BACK, 0, DECK_TOP))
            far, near = (AWAY, DOCK[1], 0.), (DOCK[0]+DECK_BACK, DOCK[1], 0.)
            yield from self.slide(self.tb3, far, near, 3.)
            docked = self.t
            while self.box is None:
                yield
            box = self.box
            inside = WALL+box.trays*TRAY_H
            yield from self.carry(self.pack, tray, (*DOCK, DECK_TOP+TRAY_H),
                                  (BOX_PACK, BELT_Y, BELT_Z+inside+TRAY_H), box, (0, 0, inside))
            box.trays += 1
            box.bearings += count
            box.short |= count < CAPACITY
            self.packed += 1
            self.say(f'Carton {self.box_number}: tray {box.trays}/{self.per_box}')
            if box.trays == self.per_box:
                self.tasks.append(self.seal(box))
            # The real cycle returns an empty tray to its slot, so the TB3 leaves with one.
            empty = self.empties[-1]
            top = EMPTIES[2]+len(self.empties)*TRAY_H
            yield from self.carry(self.pack, empty, (*EMPTIES[:2], top), (*DOCK, DECK_TOP+TRAY_H),
                                  self.tb3, (-DECK_BACK, 0, DECK_TOP))
            self.dock_s.append(self.t-docked)
            yield from self.slide(self.tb3, near, far, 2.5)
            empty.setParent(self.floor)
            empty.setPose(self.at(*EMPTIES[:2], top-TRAY_H))

    def seal(self, box):
        self.box = None
        yield from self.over(1., lambda k: self.flaps(box, k))
        while self.finished and self.finished[-1][1] < SEALER+400:
            yield                                   # keep cartons apart on the belt
        row = [box, BOX_PACK]
        self.finished.append(row)

        def travel(a, b):
            def act(k):
                row[1] = a+(b-a)*k
                box.setPose(self.at(row[1], BELT_Y, BELT_Z))
            return act
        yield from self.over(2., travel(BOX_PACK, SEALER))
        self.block('Tape', 0, 0, self.box_h+1.5, (BOX[0], 34, .6), [.93, .88, .70, 1], box)
        self.block('Label', 45, -BOX[1]/2-.6, 12, (36, .6, 26), [.98, .98, .98, 1], box)
        if box.short:
            self.block('Hold label', 0, 0, self.box_h+2.1, (60, 60, .6), [.85, .15, .12, 1], box)
        self.tasks.append(self.feed_box())
        while any(other is not row for other in self.finished if other[1] > SEALER):
            yield                                   # the pick position is still occupied
        yield from self.over(2., travel(SEALER, BOX_OUT))

    def shipping(self):
        height, stand = self.box_h+2.7, []
        while True:
            yield from self.slide(self.agv, (4300., AGV[1], 0.), (*AGV, 0.), 3.)
            while len(self.load) < self.per_pallet:
                while not self.finished or self.finished[0][1] < BOX_OUT:
                    yield
                box, i = self.finished[0][0], len(self.load)
                if box.short:
                    n = self.held % 8           # a person empties the stand
                    parent, spot = self.floor, (HOLD[0]+(n % 2-.5)*180, HOLD[1]+(n//2 % 2-.5)*145, HOLD[2]+n//4*height)
                    place = (*spot[:2], spot[2]+height)
                else:
                    parent, spot = self.pallet, ((i % 2-.5)*170, (i//2 % 2-.5)*135, AGV_TOP+(i//4)*height)
                    place = (AGV[0]+spot[0], AGV[1]+spot[1], spot[2]+height)

                def lift(box=box):
                    box.setParentStatic(self.stacker.tool)
                    self.finished.popleft()

                def release(box=box, parent=parent, spot=spot):
                    box.setParent(parent)
                    box.setPose(self.at(*spot))
                yield from self.visit(self.stacker, (BOX_OUT, BELT_Y, BELT_Z+height), lift)
                yield from self.visit(self.stacker, place, release)
                if box.short:
                    self.held += 1
                    stand[n:n+1], old = [box], stand[n:n+1]
                    for gone in old:
                        gone.Delete()
                    self.say(f'Hold: {box.bearings} bearings in the carton, expected {self.per_box*CAPACITY}')
                else:
                    self.load.append(box)
                    self.say(f'Pallet: carton {i+1}/{self.per_pallet}')
            yield from self.joints(self.stacker, [0, 0, 30, 0, 60, 0])
            yield from self.slide(self.agv, (*AGV, 0.), (4300., AGV[1], 0.), 4.)
            self.shipped['boxes'] += len(self.load)
            self.shipped['trays'] += sum(b.trays for b in self.load)
            self.shipped['bearings'] += sum(b.bearings for b in self.load)
            self.say('Shipped (simulated): {boxes} cartons, {trays} trays, {bearings} bearings'.format(**self.shipped))
            self.pallet.Delete()
            self.new_pallet()

    def advance(self, now):
        self.t = now
        for task in list(self.tasks):
            try:
                next(task)
            except StopIteration:
                self.tasks.remove(task)


def run(plant, poll, done):
    last = monotonic()
    while not done():
        poll()
        now = monotonic()
        plant.step(min(now-last, .1))
        last = now
        sleep(max(0., FRAME_S-(monotonic()-now)))


def study(sdk, per_box, per_pallet, intervals, minutes=30., tick=.05):
    """Vary how often trays arrive. Same scene, robot paths and waits as the animation."""
    print(f'{minutes:.0f} simulated minutes per row, {per_box} trays per carton, {per_pallet} cartons per pallet')
    print('interval_s  arrived  packed  shipped  waiting  mean_dock_s  packing_robot_%  palletizing_robot_%')
    for every in intervals:
        plant = Plant(sdk, per_box, per_pallet, 1., fast=True)
        line = plant.lines[0]
        try:
            due = sent = 0
            while line.t < minutes*60:
                if line.t >= due:
                    line.arrivals.append((SLOTS[sent % 2], CAPACITY))
                    sent, due = sent+1, due+every
                plant.step(tick)
        finally:
            plant.rdk.Render(True)
        load = [100*line.busy[n]/line.t for n in ('Packing robot', 'Palletizing robot')]
        dock = sum(line.dock_s)/max(1, len(line.dock_s))
        print(f"{every:10.0f} {sent:8d} {line.packed:7d} {line.shipped['trays']:8d} {len(line.arrivals):8d}"
              f' {dock:12.1f} {load[0]:16.0f} {load[1]:20.0f}', flush=True)


def live(plant):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from std_msgs.msg import String

    from .field_twin import CELL, ODOM, Observations
    from .telemetry import NODE as TELEMETRY_NODE, QUEUE, TOPIC, packet
    line, state, departures, trips = plant.lines[0], Observations(), Departures(), Trips()
    heard = [None, 0.]              # last state in a `tb3` packet and when
    rclpy.init(args=[])
    node = rclpy.create_node('shipping_sim', enable_rosout=False, start_parameter_services=False)

    def receive(msg):
        sources = node.get_publishers_info_by_topic(CELL)
        if len(sources) != 1 or sources[0].node_name != 'bearing_orchestrator':
            return
        state.cell(msg)
        cell = state.snapshot().get('cell')
        start(departures.state(cell) if cell else None)

    def moved(msg):
        # Only whether it moves, so the TB3's clock and map do not matter.
        at = msg.pose.pose.position
        if (len(node.get_publishers_info_by_topic(ODOM)) == 1 and msg.header.frame_id.endswith('odom')
                and isfinite(at.x) and isfinite(at.y)):
            start(departures.odom(at.x, at.y))

    def told(msg):
        sources, row = node.get_publishers_info_by_topic(TOPIC), packet(msg.data)
        if len(sources) != 1 or sources[0].node_name != TELEMETRY_NODE or not row:
            return
        if row['type'] == 'dobot' and row.get('suction') is True:
            trips.loaded()
        if row['type'] != 'tb3':
            return
        try:
            left = trips.packet(row)
        except (KeyError, TypeError, ValueError):
            return
        heard[:] = row['state'], monotonic()
        if left and not state.snapshot().get('cell'):
            start((SLOTS[0], CAPACITY))     # the packets carry no slot or count: assume a full tray A

    def start(tray):
        if tray:
            print('Line 1: the real TB3 left the dock', flush=True)
            line.arrivals.append(tray)
    node.create_subscription(String, TOPIC, told, QUEUE)
    node.create_subscription(Odometry, ODOM, moved, qos_profile_sensor_data)
    # Depth 10: a short TRAY_LOADED must not be overwritten by the state after it.
    node.create_subscription(String, CELL, receive,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def poll():
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.)
        cell = state.snapshot().get('cell')
        real = status(cell) if cell else trip_status(heard[0], monotonic()-heard[1])
        if real != line.real:
            line.real = real
            line.refresh()
            print(real[0], flush=True)
    print('Waiting for the TB3 to drive off with a tray', flush=True)
    try:
        run(plant, poll, lambda: not rclpy.ok())
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo', type=int, metavar='TRAYS', help='Synthetic full trays, no ROS subscription')
    parser.add_argument('--counts', type=lambda v: [int(n) for n in v.split(',')], metavar='6,5,6,6',
                        help='Synthetic trays with these bearing counts')
    parser.add_argument('--study', type=lambda v: [float(n) for n in v.split(',')], metavar='60,30,20',
                        help='Throughput for these tray intervals in seconds, no animation')
    parser.add_argument('--tour', action='store_true', help='Move the camera')
    parser.add_argument('--lines', type=int, default=1, choices=range(1, 5), help='Lines, each with its own TB3')
    parser.add_argument('--interval', type=float, default=30.,
                        help='Seconds between trays on the virtual lines while line 1 follows the real TB3')
    parser.add_argument('--trays-per-box', type=int, default=2, choices=(1, 2, 3))
    parser.add_argument('--boxes-per-pallet', type=int, default=2, choices=range(1, 9))
    parser.add_argument('--speed', type=float, default=1.)
    parser.add_argument('--robodk', type=Path, default=Path(os.environ.get('ROBODK_ROOT', Path.home()/'RoboDK')))
    args = parser.parse_args(argv)
    counts = args.counts or [CAPACITY]*(args.demo or 0)
    if (not 0 < args.speed <= 4 or (args.demo is not None and args.demo < 1)
            or any(not 0 <= n <= CAPACITY for n in counts) or any(n <= 0 for n in [args.interval, *(args.study or ())])):
        parser.error('Expected speed in (0, 4], positive trays and intervals, counts from 0 to 6')
    if args.study:
        study(args.robodk, args.trays_per_box, args.boxes_per_pallet, args.study)
        return
    plant = Plant(args.robodk, args.trays_per_box, args.boxes_per_pallet, args.speed,
                  lines=args.lines, live=not counts, tour=args.tour)
    if args.tour:
        plant.rdk.Command('Tree', 'Hidden')
    try:
        if not counts:
            for i, line in enumerate(plant.lines[1:], 1):
                line.tasks.append(line.supply(args.interval, i*args.interval/args.lines))
            live(plant)
            return
        goals = []
        for i, line in enumerate(plant.lines):          # deal the trays out to the lines in turn
            mine = counts[i::args.lines]
            line.arrivals.extend((SLOTS[j % 2], n) for j, n in enumerate(mine))
            goals.append((line, len(mine), *plan(mine, args.trays_per_box, args.boxes_per_pallet)))
        run(plant, lambda: None, lambda: all(
            line.packed >= trays and line.shipped['boxes'] >= boxes and line.held >= held
            for line, trays, boxes, held in goals))
    except KeyboardInterrupt:
        pass
    finally:
        plant.rdk.Command('ShowText', 1)
        plant.rdk.setFlagsRoboDK(0xFFFF & ~0x4000)
        plant.rdk.Render(True)
        if args.tour:
            plant.rdk.Command('Tree', 'Visible')


if __name__ == '__main__':
    main()
