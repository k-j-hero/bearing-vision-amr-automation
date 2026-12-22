"""Overhead view -> table XY -> IK for the master's /cell/inspect and /cell/pick_place.

A bench alternative to field_host's taught routes, covering all twelve pockets. `fit` turns
hand-guided poses into joint zeros and a base position. `serve` runs a simulated serial bus
unless --real is given. There is no defect inspection here: use exp_tag dev_test only.
NG_ZONE goals (wrong size, or NG from another inspector) go to four marked spots.
"""
import argparse
from dataclasses import dataclass
import json
from math import acos, degrees, hypot, tau
from pathlib import Path
from threading import Lock
from time import monotonic, sleep

import cv2
import numpy as np

from . import kinematics as K
from .field_arm import Axis, FieldArm, State, _bounds
from .settings import ARM, OFFSETS, timeout
from .tray_profile import V2

STEP = tau / 4096
BELT_Z, PART_H, GRIP_H = .060, .007, .003  # GRIP_H: TCP above the bearing's lower face
SEAT_Z = V2.seat_m
BELT_CLEAR, TRAY_CLEAR = .085, .055        # TCP height while travelling
PARK = (.030, .165, .085)                  # between the two trays
BELT_ROI = (895, 440, 1075, 715)           # px. The belt moved toward the arm on 2026-12-22
GRIPPER_FRAME = (-.011, -.00002, .00587)   # URDF gripper_frame seen from our TCP, team IK reference
# From ng_zone, away from the brick that stands on purpose at its +X side (x about 0.265 m).
NG_SPOTS = [(-.06, -.02), (-.02, -.02), (-.06, .02), (-.02, .02)]
NG_DROP = .006                             # released this far above the table
HELD = 25                       # jaw ticks past the goal. Bench, 608ZZ: empty 0-4, holding 45-59
START_REACH = 60                           # ticks (5 deg) from the folded park at torque on
SPEED, ACC = 500, 25                       # simulated drive. 300 exceeds 15 s at A6 and B3


class CellError(RuntimeError):
    def __init__(self, code, detail):
        super().__init__(f'{code}: {detail}')
        self.code = code


def design_trays():
    return {k: (*OFFSETS[o][:2], 0.) for k, o in (('SLOT_A', 'slot_a_origin'), ('SLOT_B', 'slot_b_origin'))}


def pocket_xy(trays, slot, idx):
    if slot not in trays or not 0 <= idx < 6:
        raise CellError('JIG_GRASP_FAIL', f'No pocket {slot}/{idx}')
    x, y, yaw = trays[slot]
    dx, dy = V2.pockets()[idx]
    return np.array([x+np.cos(yaw)*dx-np.sin(yaw)*dy, y+np.sin(yaw)*dx+np.cos(yaw)*dy])


class View:
    """Pinhole model of the fixed 1280x720 overhead camera, re-anchored on marker ID 0."""
    def __init__(self, path):
        cam = json.loads(Path(path).read_text())
        pose, f = np.array(cam['optical_pose_rvec_tvec_mm'], float), cam['focal_px']
        self.rvec, self.tvec = pose[:3], pose[3:]
        self.R = cv2.Rodrigues(self.rvec)[0]
        self.eye = -self.R.T @ self.tvec
        self.K = np.array([[f, 0, 640.], [0, f, 360.], [0, 0, 1.]])
        self.dist = np.array([cam['radial_k1'], 0, 0, 0, 0.])

    def pixel(self, xyz_m):
        p = np.array(xyz_m, float).reshape(1, 1, 3)*1000
        return cv2.projectPoints(p, self.rvec, self.tvec, self.K, self.dist)[0].ravel()

    def table(self, uv, z_m):
        ray = np.r_[cv2.undistortPoints(np.array(uv, float).reshape(1, 1, 2), self.K, self.dist).ravel(), 1] @ self.R
        return (self.eye + ray*(z_m*1000-self.eye[2])/ray[2])[:2]/1000

    def shift(self, gray):
        table = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            corners, ids, _ = cv2.aruco.ArucoDetector(table).detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, table)
        found = [] if ids is None else [c for c, i in zip(corners, ids.ravel()) if i == 0]
        if len(found) != 1:
            raise CellError('CAL_MARKER_MISS', 'Marker 0 not visible')
        delta = found[0].reshape(4, 2).mean(0) - self.pixel((0, 0, 0))
        if hypot(*delta) > 12:
            raise CellError('CAL_MARKER_MISS', f'Camera or marker moved {delta.round(1)} px')
        return delta


def measure_trays(img, view):
    """Tray centre and yaw from the outer wall edges. Pocket rims are C-shaped and bias the fit."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    delta = view.shift(gray)
    soft = cv2.GaussianBlur(gray, (0, 0), 1.2).astype(np.float32)
    edge = np.minimum(np.hypot(cv2.Sobel(soft, cv2.CV_32F, 1, 0), cv2.Sobel(soft, cv2.CV_32F, 0, 1)), 120)
    edge = cv2.GaussianBlur(edge, (0, 0), 1.)
    t, outline = np.linspace(-.93, .93, 40), []
    for hx, hy in (V2.wall_half_m, (.0625, .045)):      # inner and outer wall top edges
        outline += [np.c_[t*hx, 0*t+hy], np.c_[t*hx, 0*t-hy], np.c_[0*t+hx, t*hy], np.c_[0*t-hx, t*hy]]
    outline = np.vstack(outline)

    def score(x, y, yaw):
        c, n = np.cos(yaw), np.sin(yaw)
        xy = outline @ np.array([[c, n], [-n, c]]) + (x, y)
        pts = np.c_[xy, np.full(len(xy), V2.height_m)]*1000
        uv = (cv2.projectPoints(pts, view.rvec, view.tvec, view.K, view.dist)[0][:, 0]+delta).astype(np.float32)
        return float(cv2.remap(edge, uv[None, :, 0], uv[None, :, 1], cv2.INTER_LINEAR).mean())
    trays = {}
    for slot, start in design_trays().items():
        grid = np.arange(-8, 9)*1e-3
        best = max((score(start[0]+a, start[1]+b, 0.), start[0]+a, start[1]+b, 0.) for a in grid for b in grid)
        step = np.array([5e-4, 5e-4, 5e-3])
        while step[0] > 2e-5:
            tries = [best]
            for d in np.vstack([np.diag(step), -np.diag(step)]):
                q = np.array(best[1:])+d
                tries.append((score(*q), *q))
            if max(tries)[0] <= best[0]:
                step = step/2
            best = max(tries)
        move = hypot(best[1]-start[0], best[2]-start[1])
        if best[0] < 50 or move > .007 or abs(best[3]) > .05:
            raise CellError('CAL_MARKER_MISS', f'{slot} outline not matched, score {best[0]:.0f}, {move*1e3:.1f} mm')
        trays[slot] = tuple(float(v) for v in best[1:])
    return trays


def find_belt_part(img, view):
    """Return (xy_m, diameter_m, glare) for one ring, or None for an empty pick end."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    if gray.shape != (720, 1280):
        raise CellError('CAL_MARKER_MISS', 'Expected the 1280x720 overhead image')
    delta = view.shift(gray)
    x0, y0, x1, y1 = BELT_ROI
    roi = cv2.medianBlur(gray[y0:y1, x0:x1], 3)
    mask = cv2.morphologyEx(cv2.threshold(roi, 90, 255, cv2.THRESH_BINARY)[1],
                            cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    rings = []
    for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        (u, v), r = cv2.minEnclosingCircle(c)
        if 13 <= r <= 27 and cv2.contourArea(c) > .75*np.pi*r*r:
            rings.append((u, v, r))
    if not rings:
        return None
    if len(rings) > 1:
        raise CellError('JIG_GRASP_FAIL', f'{len(rings)} parts at the pick end')
    u, v, r = rings[0]
    disk = np.zeros_like(roi)
    cv2.circle(disk, (round(u), round(v)), round(r), 255, -1)
    uv, top = np.array([u+x0, v+y0])-delta, BELT_Z+PART_H
    width = hypot(*(view.table(uv+[r, 0], top)-view.table(uv-[r, 0], top)))
    return view.table(uv, top), width, float(np.mean(roi[disk > 0] > 250))


def placed_error(before, after, view, xy):
    """Distance from the pocket centre to a new bright ring, or None when nothing changed."""
    top = SEAT_Z+PART_H
    patches = []
    for img in (before, after):
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        u, v = view.pixel((*xy, top))+view.shift(gray)
        patches.append(cv2.getRectSubPix(gray, (56, 56), (float(u), float(v))))
    if np.mean(cv2.absdiff(*patches)) < 8:
        return None
    circles = cv2.HoughCircles(cv2.medianBlur(patches[1], 3), cv2.HOUGH_GRADIENT, 1.2, 60,
                               param1=110, param2=20, minRadius=14, maxRadius=25)
    if circles is None:
        return None
    centre = view.pixel((*xy, top))
    return hypot(*(view.table(centre+circles[0, 0, :2]-27.5, top)-xy))


@dataclass
class Fit:
    """Joint zeros (ticks) and the shoulder position (m) measured on this bench."""
    zero: np.ndarray
    base: np.ndarray
    axes: tuple
    jaw_open: int
    jaw_closed: int

    @classmethod
    def load(cls, path, servo):
        d = json.loads(Path(path).read_text())
        cal, zeros = json.loads(Path(servo).read_text()), [*d['zero_ticks'], 2138]
        axes = []
        for name, z in zip(ARM, zeros):
            c, h = cal[name], cal[name]['homing_offset']
            raw = 2048 | -h if h < 0 else h
            axes.append(Axis(c['id'], round(z), 1, c['range_min'], c['range_max'], raw,
                             3000, 254, 25 if name == 'gripper' else 14, 1400))
        return cls(np.array(d['zero_ticks'], float), np.array(d['base_m'], float), tuple(axes),
                   d['jaw_open'], d['jaw_closed'])

    def tcp(self, ticks):
        p, r = K.forward((np.array(ticks[:5])-self.zero)*STEP)
        return np.array([self.base[0]-p[0], self.base[1]-p[1], p[2]]), degrees(acos(np.clip(r[2, 2], -1, 1)))

    def solve(self, x, y, z, jaw, tilt_deg=1.):
        """Vertical if reachable, otherwise the least tilt found, up to tilt_deg."""
        goal = np.array([self.base[0]-x, self.base[1]-y, z])
        low, high = K._frames()[1]
        servo = np.array([[a.min_tick+20, a.max_tick-20] for a in self.axes[:5]]).T
        low = np.maximum(low+5*STEP, (servo[0]-self.zero)*STEP)
        high = np.minimum(high-5*STEP, (servo[1]-self.zero)*STEP)
        for weight in (.1, .03, .01, .003, .001):
            q = np.deg2rad([0., -20., 30., 80., 3.])

            def residual(a):
                p, r = K.forward(a)
                return np.r_[p-goal, weight*(r[:, 2]-[0, 0, 1]), weight*(r[:, 0]-[1, 0, 0])]
            for _ in range(80):
                v = residual(q)
                jac = np.column_stack([(residual(q+d)-v)/1e-6 for d in np.eye(5)*1e-6])
                grad = jac.T @ v
                free = ~((q <= low+1e-9) & (grad > 0) | (q >= high-1e-9) & (grad < 0))
                move = np.zeros(5)         # joints resting on a limit stay there
                move[free] = np.linalg.lstsq(jac[:, free], v, rcond=1e-8)[0]
                q = np.clip(q-np.clip(move, -.24, .24), low, high)
                if np.max(np.abs(move)) < 1e-7:
                    break
            p, r = K.forward(q)
            tilt = degrees(acos(np.clip(r[2, 2], -1, 1)))
            ticks = [*np.rint(self.zero+q/STEP).astype(int).tolist(), jaw]
            if np.linalg.norm(p-goal) < .0007 and tilt <= tilt_deg:
                return ticks
        raise CellError('JIG_GRASP_FAIL', f'No pose for {np.round([x*1e3, y*1e3, z*1e3], 1)} mm')


def sweep(start, end, n=24):
    """All servos run at the same tick rate, so short axes finish first. Follow that path."""
    start, end = np.array(start, float), np.array(end, float)
    for reach in np.linspace(0, np.max(np.abs(end-start)), n):
        yield start+np.clip(end-start, -reach, reach)


def travel(a, b):
    """Turn at constant height first (halved when long), then move the lifting joints."""
    turned = [b[0], a[1], a[2], a[3], b[4], a[5]]
    if turned == b:
        return [b]
    if max(abs(b[0]-a[0]), abs(b[4]-a[4])) > 1200:
        half = [(p+q)//2 for p, q in zip(a, turned)]
        return [half, turned, b]
    return [turned, b]


def floor_z(x, y):
    if y < .025 and x > .120:
        return .074                     # belt, rails and a waiting bearing
    if -.030 < x < .120 and .040 < y < .290:
        return .036                     # tray outer wall plus held part and jaw tips
    return .020


def plan(fit, trays, pick_xy, slot, idx):
    """Return [(stage, ticks)], starting and ending at the park pose."""
    o, c = fit.jaw_open, fit.jaw_closed
    px, py = pick_xy
    x, y = pocket_xy(trays, slot, idx)
    park = fit.solve(*PARK, o, 40)
    over = fit.solve(px, py, BELT_CLEAR, o, 40)
    mid = fit.solve(px, py, BELT_Z+GRIP_H+.008, o, 6)
    pick = fit.solve(px, py, BELT_Z+GRIP_H, o)
    above = fit.solve(x, y, TRAY_CLEAR, c)
    # The part enters the rim about 7 mm above the seat. Short steps from there.
    down = [fit.solve(x, y, SEAT_Z+GRIP_H+h, c) for h in (.026, .016, .008, .0055, .0035, .0015)]

    def jaw(q, j):
        return [*q[:5], j]
    steps = [('ABOVE', q) for q in travel(park, over)]
    steps += [('DESCEND', mid), ('DESCEND', pick), ('GRASP', jaw(pick, c)),
              ('LIFT', jaw(mid, c)), ('LIFT', jaw(over, c))]
    steps += [('TRANSFER', q) for q in travel(jaw(over, c), above)]
    steps += [('LOWER', q) for q in down] + [('RELEASE', jaw(down[-1], o))]
    steps += [('RAISE', jaw(q, o)) for q in (*down[-2::-1], above)]
    steps += [('CLEAR', q) for q in travel(jaw(above, o), park)]
    previous = park
    for stage, q in steps:
        for t in sweep(previous, q):
            p, _ = fit.tcp(t)
            if stage in ('ABOVE', 'TRANSFER', 'CLEAR') and p[2] < floor_z(*p[:2]):
                raise CellError('JIG_GRASP_FAIL', f'{stage} too low at {np.round(p*1e3)} mm')
            limit = .0015 if p[2] < SEAT_Z+GRIP_H+.0075 else .004
            if stage in ('LOWER', 'RAISE') and hypot(*(p[:2]-(x, y))) > limit:
                raise CellError('JIG_GRASP_FAIL', f'{stage} leaves the pocket axis')
        previous = q
    return park, steps


def find_ring(img):
    """Port of the team's D435i detector: (u, v, outer radius, glare). (u, v) is the bore centre."""
    if img is None or img.shape[:2] != (720, 1280):
        raise CellError('COM_TIMEOUT', 'Expected the 1280x720 belt image')
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    belt = np.zeros_like(gray)
    cv2.fillPoly(belt, [np.array([[180, 225], [1065, 215], [1200, 535], [80, 540]], np.int32)], 255)
    mask = cv2.threshold(cv2.GaussianBlur(gray, (5, 5), 0), 75, 255, cv2.THRESH_BINARY)[1] & belt
    disk = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    for kind in (cv2.MORPH_OPEN, cv2.MORPH_CLOSE):
        mask = cv2.morphologyEx(mask, kind, disk)
    outlines, tree = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    rings = []
    for i, c in enumerate(outlines):
        area = cv2.contourArea(c)
        if (not 1500 <= area <= 25000 or tree[0][i][3] != -1
                or 4*np.pi*area/(cv2.arcLength(c, True)**2+1e-6) < .65):
            continue
        (u, v), radius = cv2.minEnclosingCircle(c)
        hole = tree[0][i][2]
        if hole != -1 and cv2.contourArea(outlines[hole]) > 150:
            (u, v), _ = cv2.minEnclosingCircle(outlines[hole])
        solid = np.zeros_like(gray)
        cv2.drawContours(solid, [c], -1, 255, -1)
        rings.append((u, v, radius, float(np.mean(gray[solid > 0] >= 250))))
    return max(rings, default=None)      # rightmost: nearest the arm


class Taught:
    """The twelve positions proven on the bench, already in controller pocket order.

    Steps are (stage, ticks) or (stage, ticks, trim), with the trim limits of the team program.

    The team program counts each row from the arm side, so its P0 is pocket index 2 here.
    """
    def __init__(self, path, axes):
        d = json.loads(Path(path).read_text())
        self.axes, self.speed, self.jaw, self.pick = axes, d['speed'], d['jaw'], d['pick']
        self.transit, self.belt, self.pockets = d['transit'], d['belt'], d['pockets']
        self.park = [*d['park'], self.jaw['release']]    # folded toward the belt, clear of both trays
        self.acceleration, self.reject = d['acceleration'], []

    def widen(self, arm):
        """Shoulder lift and wrist flex up to the measured servo stops.

        The folded park and the proven travel poses are past the URDF limits there.
        """
        bounds = list(arm.bounds)
        for name in ('shoulder_lift', 'wrist_flex'):
            n = ARM.index(name)
            a = self.axes[n]
            bounds[n] = (min(bounds[n][0], a.angle(a.min_tick)), max(bounds[n][1], a.angle(a.max_tick)))
        arm.bounds = tuple(bounds)

    def find(self, img):
        """(offset_mm in the arm base frame, diameter_mm, glare) of the bearing nearest the arm, or None."""
        ring = find_ring(img)
        if ring is None:
            return None
        u, v, radius, glare = ring
        p = self.pick
        off = (-(v-p['v'])*p['mm_per_px'], -(u-p['u'])*p['mm_per_px'])
        if max(map(abs, off)) > p['reach_mm']:
            raise CellError('JIG_GRASP_FAIL', f'Bearing {off[0]:+.1f}, {off[1]:+.1f} mm from the pick point')
        return off, 22*radius/p['radius_px'], glare

    def offset_to(self, x, y, z):
        """offset_mm for a pick point (m, arm base frame) from the team's inspection program."""
        p = self.pick
        dx, dy, dz = (1000*(a-b) for a, b in zip((x, y, z), p['at_m']))
        if not abs(dz) < 5:             # another frame, or an unset point
            raise CellError('JIG_GRASP_FAIL', f'Pick point ({x:.3f}, {y:.3f}, {z:.3f}) m is not on the belt')
        # The team program cuts larger offsets to exactly the limit, so the limit itself is refused.
        if not max(abs(dx), abs(dy)) < p['reach_mm']-.05:
            raise CellError('JIG_GRASP_FAIL', f'Bearing {dx:+.1f}, {dy:+.1f} mm from the pick point')
        return dx, dy

    def shifted(self, dx, dy, dz):
        """Taught pick pose moved by millimetres. Same target and weights as the team's solve_ik."""
        def frame(q):
            p, r = K.forward(q)
            return p+r @ GRIPPER_FRAME, r
        start = (np.array(self.belt)-2048)*STEP
        p0, r0 = frame(start)
        goal = p0+np.array([dx, dy, dz])/1000
        yaw = np.arctan2(r0[1, 0], r0[0, 0])
        jaw = np.array([np.cos(yaw), np.sin(yaw), 0])

        def residual(q):
            p, r = frame(q)
            return np.r_[goal-p, .08*(r[:, 2]-[0, 0, 1]), .04*(r[:, 0]-jaw)]
        low, high = ((np.array([getattr(a, k) for a in self.axes[:5]])-2048)*STEP for k in ('min_tick', 'max_tick'))
        q = start
        for _ in range(300):
            v = residual(q)
            jac = -np.column_stack([(residual(q+d)-v)/1e-5 for d in np.eye(5)*1e-5])
            move = np.linalg.solve(jac.T @ jac+5e-4*np.eye(5), jac.T @ v)
            q = np.clip(q+np.clip(move, -.2, .2), low, high)
            if np.max(np.abs(move)) < 1e-6:
                break
        if np.linalg.norm(residual(q)[:3]) > .003:
            raise CellError('JIG_GRASP_FAIL', f'No pick pose at {dx:+.1f}, {dy:+.1f} mm')
        return np.rint(q/STEP+2048).astype(int).tolist()

    def reach_ng(self, fit, shift_mm=(0., 0., 0.)):
        """Poses for the reject spots, never tried on the bench.

        The taught arm frame is turned and moved against the drawing. Fit that on the twelve
        pockets, then place the drawing's ng_zone with it. Height follows the reach, like the seats.
        """
        names = [(s, i) for s in self.pockets for i in range(6)]
        seats = np.array([fit.tcp(self.pockets[s][i]['seat'])[0] for s, i in names])
        drawn = np.array([pocket_xy(design_trays(), s, i) for s, i in names])
        a, b = drawn-drawn.mean(0), seats[:, :2]-seats[:, :2].mean(0)
        u, _, v = np.linalg.svd(a.T @ b)
        turn = v.T @ np.diag([1, np.linalg.det(v.T @ u.T)]) @ u.T
        far = np.hypot(*(seats[:, :2]-fit.base).T)
        lift = np.polyfit(far, seats[:, 2]-SEAT_Z-GRIP_H, 1)
        zone, shift = np.array(OFFSETS['ng_zone'][:2]), np.array(shift_mm)/1000
        for spot in NG_SPOTS:
            x, y = turn @ (zone+spot+shift[:2]-drawn.mean(0))+seats[:, :2].mean(0)
            z = np.polyval(lift, hypot(x-fit.base[0], y-fit.base[1]))+GRIP_H+NG_DROP+shift[2]
            seat, above, high = (fit.solve(x, y, h, 0, 10)[:5] for h in (z, z+.025, max(z+.025, .075)))
            self.reject.append(dict(seat=seat, above=above, high=high, team='NG'))

    def place(self, slot, idx):
        table = {**self.pockets, 'NG_ZONE': self.reject}.get(slot, [])
        if not 0 <= idx < len(table):
            raise CellError('JIG_GRASP_FAIL', f'No free place {slot}/{idx}')
        return table[idx]

    def hold(self, part):
        """Jaw goal. A 607ZZ is 3 mm narrower than the 608ZZ of the bench runs: 25 ticks more, same squeeze."""
        return self.jaw.get('hold_'+part, self.jaw['hold'])

    def plan(self, slot, idx, offset=(0., 0.), part='608ZZ'):
        p = self.place(slot, idx)
        wide, hold, free = self.jaw['pick'], self.hold(part), self.jaw['release']
        pick, mid, over = (self.shifted(*offset, z) for z in (0., self.pick['mid_mm'], self.pick['above_mm']))
        return [('ABOVE', [*over, wide], (6, 28)), ('DESCEND', [*mid, wide], (6, 28)),
                ('DESCEND', [*pick, wide], (5, 18)), ('GRASP', [*pick, hold]),
                ('LIFT', [*mid, hold]), ('LIFT', [*over, hold]),
                ('TRANSFER', [*self.transit, hold]), ('TRANSFER', [*p['high'], hold]),
                ('LOWER', [*p['above'], hold], (6, 24)), ('LOWER', [*p['seat'], hold], (4, 10)),
                ('RELEASE', [*p['seat'], free]), ('RAISE', [*p['above'], free]),
                ('RAISE', [*p['high'], free]), ('CLEAR', [*self.transit, free]), ('CLEAR', self.park)]


class SimBus:
    """Simulated servos at the bench drive speed. Exercises FieldArm without a serial port."""
    def __init__(self, axes, ticks, speed=SPEED, friction=0, part=None):
        self.axes, self.speed = axes, [speed]*len(axes)
        self.friction, self.part = friction, part   # ticks short of the goal, jaw tick on a held part
        self.start = self.goal = list(ticks)
        self.at = monotonic()

    def _now(self):
        past = monotonic()-self.at
        out = []
        for n, (s, g, v) in enumerate(zip(self.start, self.goal, self.speed)):
            if n == 5 and self.part is not None:
                way = max(g, self.part)-s
            else:
                way = np.sign(g-s)*max(0, abs(g-s)-self.friction)
            out.append(round(s+max(-past*v, min(past*v, way))))
        return out

    def sample(self, ids, end):
        return tuple(State(a.motor_id, t, g, t != g, True, v, ACC, 0, a.homing_raw, a.min_tick, a.max_tick)
                     for a, t, g, v in zip(self.axes, self._now(), self.goal, self.speed))

    def _positions(self, ids, ticks, end, speeds=None):
        self.start, self.goal, self.at = self._now(), list(ticks), monotonic()
        self.speed = list(speeds or self.speed)

    def close(self):
        pass


def sim_arm(fit, ticks, permit, **bus):
    arm = FieldArm.__new__(FieldArm)
    from threading import Event, RLock
    arm.axes, arm.ids = fit.axes, tuple(a.motor_id for a in fit.axes)
    arm.bounds, arm._permit = _bounds(), permit
    arm._stopped, arm._dispatch, arm._owner = Event(), RLock(), Lock()
    arm._closed, arm._estop, arm.latest_sample, arm.hold_verified = False, None, None, None
    arm._bus = SimBus(fit.axes, ticks, **bus)
    return arm


def run(arm, steps, feedback, deadline, speed=None, empty_jaw=None):
    """With empty_jaw (ticks), stop above the belt if the jaws closed on nothing."""
    seen = set()
    phases = {'ABOVE': 'APPROACH_PICK', 'GRASP': 'GRASP', 'TRANSFER': 'MOVE_PLACE', 'RELEASE': 'RELEASE'}
    slack = (35,)*5+(90,) if speed else None
    for n, (stage, ticks, *trim) in enumerate(steps):
        if stage in phases and stage not in seen:
            feedback(phases[stage], n/len(steps))
        seen.add(stage)
        arm.move([a.angle(t) for a, t in zip(arm.axes, ticks)],
                 deadline=min(deadline, monotonic()+timeout('pick_place_action')), speed=speed,
                 slack=slack, trim=trim[0] if trim else None)
        if speed and stage in ('GRASP', 'RELEASE'):
            sleep(.55)                  # jaw settling time of the team program
        if empty_jaw is not None and stage == 'LIFT' and steps[n+1][0] != 'LIFT':
            jaw = arm.axes[5]
            if arm.read()[5] < jaw.angle(empty_jaw+HELD):
                raise CellError('JIG_GRASP_FAIL', 'The jaws are empty after the lift')


def fit_poses(poses, trays, belt_xy, start_base):
    """Least squares on hand-guided grasps of seated bearings. Leave-one-out error included."""
    points = {n: (*pocket_xy(trays, 'SLOT_'+n[4], int(n[5])-1), SEAT_Z+GRIP_H)
              for n in poses if n.startswith('CAL_') and len(n) == 6}
    if belt_xy is not None and 'CONV_PICK' in poses:
        points['CONV_PICK'] = (*belt_xy, BELT_Z+GRIP_H)
    if len(points) < 5:
        raise ValueError('Need at least five grasps: CAL_A1, CAL_A3 ... and CONV_PICK')
    prior = np.r_[np.full(5, 2048.), np.array(start_base[:2])*1000]
    width = np.r_[np.full(4, 200.), 60., 25., 25.]

    def solve(names):
        def residual(v):
            out = []
            for n in names:
                p, _ = K.forward((np.array(poses[n][:5])-v[:5])*STEP)
                out += [v[5]-1000*p[0]-1000*points[n][0], v[6]-1000*p[1]-1000*points[n][1],
                        1000*p[2]-1000*points[n][2]]
            return np.r_[out, (v-prior)/width]
        v = prior.copy()
        for _ in range(60):
            r = residual(v)
            jac = np.column_stack([(residual(v+d)-r)/.01 for d in np.eye(7)*.01])
            move = np.linalg.lstsq(jac, r, rcond=None)[0]
            v -= np.clip(move, -60, 60)
            if np.max(np.abs(move)) < 1e-4:
                break
        return v, lambda n: float(np.linalg.norm(residual_at(v, n)))

    def residual_at(v, n):
        p, _ = K.forward((np.array(poses[n][:5])-v[:5])*STEP)
        return np.array([v[5]-1000*p[0], v[6]-1000*p[1], 1000*p[2]])-1000*np.array(points[n])
    names = list(points)
    v, error = solve(names)
    held = {n: round(solve([m for m in names if m != n])[1](n), 2) for n in names}
    return dict(zero_ticks=v[:5].round(1).tolist(), base_m=(v[5:]/1000).round(5).tolist(),
                fit_mm={n: round(error(n), 2) for n in names}, held_out_mm=held)


class Camera:
    """Latest frame only. The device is opened once and owned by this node."""
    def __init__(self, source):
        self.cap = None
        if str(source).endswith('.json'):       # locked exposure and white balance of the team
            c, self.still = json.loads(Path(source).read_text())['d435i_rgb'], None
            self.cap = cv2.VideoCapture(str(Path(c['device_path']).resolve()), cv2.CAP_V4L2)
            for key, value in (('FRAME_WIDTH', 'width'), ('FRAME_HEIGHT', 'height'), ('FPS', 'fps'),
                               ('AUTO_EXPOSURE', 'auto_exposure'), ('EXPOSURE', 'exposure'), ('GAIN', 'gain'),
                               ('AUTO_WB', 'auto_wb'), ('WB_TEMPERATURE', 'wb_temperature')):
                self.cap.set(getattr(cv2, 'CAP_PROP_'+key), c[value])
            return
        self.still = cv2.imread(source) if Path(source).is_file() else None
        if self.still is None:
            self.cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    def read(self):
        if self.cap is None:
            return self.still.copy()
        for _ in range(5):              # discard queued frames
            ok, img = self.cap.read()
        if not ok:
            raise CellError('COM_TIMEOUT', 'Overhead camera')
        return img


def serve(args):
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool, String
    from types import SimpleNamespace
    from bearing_interfaces.srv import InspectPart
    from .field_twin import joint_stream
    from .hil_action import routed_goal
    from .pick_action import PickFailure, PickServer

    fit, view, camera = Fit.load(args.fit, args.servo), View(args.camera_model), Camera(args.camera)
    # Trays must stay where they are after this. Restart to measure again.
    trays = measure_trays(camera.read(), view)
    taught = Taught(args.taught, fit.axes) if args.taught else None
    if taught and args.speed:
        taught.speed = args.speed
    if taught:
        taught.reach_ng(fit, args.ng_shift_mm)
    park = taught.park if taught else fit.solve(*PARK, fit.jaw_open, 40)
    belt = Camera(args.belt_camera) if args.belt_camera else None     # the team's YOLO owns it otherwise
    rclpy.init()
    node = rclpy.create_node('bearing_ik_cell')
    log = node.get_logger()
    state = dict(data={}, at=-1e9)
    memory = dict(answer=None, image=None)
    port = Lock()                   # an idle read must never collide with a motion

    def permit():
        d = state['data']
        return (monotonic()-state['at'] < 2.5 and not d.get('estop_latched', True)
                and d.get('cell_state') in ('PICK', 'PLACE_OK', 'PLACE_NG') and d.get('corridor_locked_by') == 'SO101')

    if args.real and taught:
        arm = FieldArm(fit.axes, mode='real', permit=permit)
        taught.widen(arm)
        arm.take_hold(park, START_REACH, taught.acceleration)
    elif args.real:
        if not all(v <= args.max_error_mm for v in json.loads(Path(args.fit).read_text())['held_out_mm'].values()):
            raise SystemExit('Held-out calibration error is above the limit')
        arm = FieldArm(fit.axes, mode='real', permit=permit)
        # Read only. Torque, speed and the park pose are set up by the operator.
        arm.read_ready([a.angle(t) for a, t in zip(fit.axes, park)])
    else:
        arm = sim_arm(fit, park, permit, **(dict(friction=12, part=2208) if taught else {}))
        arm._estop = False              # simulated bus only
        if taught:
            taught.widen(arm)
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def on_state(msg):
        state.update(data=json.loads(msg.data), at=monotonic())
        # The master publishes /cell/emergency_stop only on a change. Before the first one,
        # its state heartbeat says the same. An actual stop message always wins.
        if arm._estop is None and state['data'].get('estop_latched') is False:
            arm._estop = False
    node.create_subscription(String, '/cell/state', on_state, qos)
    node.create_subscription(Bool, '/cell/emergency_stop', arm.emergency, qos)

    def inspect(req, res):
        start = monotonic()
        res.part_type, res.verdict, res.fail_code = 'UNKNOWN', 'NONE', 'NONE'
        memory['answer'] = None
        try:
            img = camera.read()
            offset = None
            if taught:
                part = taught.find(belt.read())
                if part is not None:
                    offset, wide, glare = part
                    spot = fit.tcp(taught.shifted(*offset, 0.))[0]
                    part = spot[:2], wide/1000, glare
            else:
                part = find_belt_part(img, view)
            if part is not None:
                (x, y), width, res.glare_pixel_ratio = part
                kind = min((('606ZZ', .017), ('607ZZ', .019), ('608ZZ', .022)), key=lambda k: abs(k[1]-width))
                if abs(kind[1]-width) > .003:
                    raise CellError('VIS_GLARE_FAIL', f'Unexpected diameter {width*1e3:.1f} mm')
                res.part_type, res.verdict = kind[0], 'OK'
                res.pick_x_m, res.pick_y_m, res.pick_z_m = float(x), float(y), BELT_Z+PART_H
                memory.update(answer=(res.pick_x_m, res.pick_y_m), image=img, offset=offset)
                log.info(f'{kind[0]} {width*1e3:.1f} mm at ({x*1e3:.1f}, {y*1e3:.1f}) mm, no defect check')
        except CellError as exc:
            res.fail_code = exc.code
            log.error(str(exc))
        res.step_ms = round(1000*(monotonic()-start))
        return res
    if not args.external_inspect:
        node.create_service(InspectPart, '/cell/inspect', inspect)

    class Pick(PickServer):
        accepts = staticmethod(lambda g: routed_goal(g) and (g.target_slot != 'NG_ZONE' or taught is not None))
        total_limit = taught is None    # the proven speed needs over 20 s for one pocket

        def execute_goal(self, goal, feedback):
            answer, memory['answer'] = memory['answer'], None
            if args.external_inspect:
                try:
                    memory['offset'] = taught.offset_to(goal.pick_x_m, goal.pick_y_m, goal.pick_z_m)
                    memory['image'] = camera.read()
                except CellError as exc:
                    raise PickFailure(exc.code, str(exc)) from exc
            elif answer is None or hypot(goal.pick_x_m-answer[0], goal.pick_y_m-answer[1]) > 1e-5:
                raise PickFailure('JIG_GRASP_FAIL', 'Goal does not match the last inspection')
            until = monotonic()+1.       # /cell/state PICK may arrive just after the goal
            while not permit() and monotonic() < until:
                sleep(.02)
            reject = goal.target_slot == 'NG_ZONE'
            try:
                if taught:
                    # The master owns the count. Clear the NG area before a new run.
                    idx = state['data'].get('counters', {}).get('ng_total', 0) if reject else goal.pocket_idx
                    steps = taught.plan(goal.target_slot, idx, memory['offset'], goal.part_type)
                    log.info(f'{goal.target_slot}/{idx} = team '+taught.place(goal.target_slot, idx)['team'])
                else:
                    _, steps = plan(fit, trays, answer, goal.target_slot, goal.pocket_idx)
                with port:
                    run(arm, steps, feedback, arm.deadline, taught.speed if taught else None,
                        taught.hold(goal.part_type) if taught else None)
                if not args.real:
                    log.info('SIMULATED ARM: placement not measured')
                    return 0.
                if reject:              # nothing to measure there, but the belt must be empty
                    if belt and find_ring(belt.read()) is not None:
                        raise PickFailure('JIG_GRASP_FAIL', 'A bearing is still on the belt')
                    return 0.
                error = placed_error(memory['image'], camera.read(), view,
                                     pocket_xy(trays, goal.target_slot, goal.pocket_idx))
            except CellError as exc:
                raise PickFailure(exc.code, str(exc)) from exc
            if error is None or error > .003:
                raise PickFailure('JIG_GRASP_FAIL', f'Placement not confirmed ({error})')
            return error*1000
    Pick(SimpleNamespace(node=node, arm=arm, guarded=True))
    log.info('Trays (m, rad) '+json.dumps(trays))
    log.info(('REAL ARM' if args.real else 'SIMULATED ARM')+' ready')
    pool = MultiThreadedExecutor(6)
    pool.add_node(node)

    def idle_read():
        if not arm.interrupted and port.acquire(blocking=False):
            try:
                arm.read()
            except Exception as exc:
                log.error('Idle joint read: '+str(exc))
            finally:
                port.release()
    try:
        with joint_stream(node, arm, idle_read=idle_read):
            pool.spin()
    except KeyboardInterrupt:
        pass
    finally:
        arm.close()
        rclpy.try_shutdown()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='cmd', required=True)
    f = sub.add_parser('fit', help='Offline. Hand-guided poses to joint zeros and base position')
    f.add_argument('poses', type=Path)
    f.add_argument('--trays', type=Path, required=True, help='Output of the trays command')
    f.add_argument('--belt-xy-mm', type=float, nargs=2)
    f.add_argument('--out', type=Path)
    t = sub.add_parser('trays', help='Offline. Tray and pocket coordinates from one overhead image')
    t.add_argument('image')
    t.add_argument('--camera-model', type=Path, required=True)
    s = sub.add_parser('serve')
    s.add_argument('fit', type=Path)
    s.add_argument('--servo', type=Path, required=True)
    s.add_argument('--camera-model', type=Path, required=True)
    s.add_argument('--camera', required=True, help='V4L2 device or a still image')
    s.add_argument('--real', action='store_true')
    s.add_argument('--max-error-mm', type=float, default=5.)
    s.add_argument('--taught', type=Path, help='Bench-proven pocket table')
    s.add_argument('--belt-camera', help='With --taught: team D435i settings JSON or a still image')
    s.add_argument('--external-inspect', action='store_true',
                   help='With --taught: another program answers /cell/inspect and owns the belt camera')
    s.add_argument('--speed', type=int, help='Ticks/s with --taught. Default: the proven speed')
    s.add_argument('--ng-shift-mm', type=float, nargs=3, default=(0., 0., 0.), metavar=('X', 'Y', 'Z'),
                   help='With --taught: bench correction of the calculated reject spots')
    args = ap.parse_args(argv)
    if args.cmd == 'serve' and args.real and any(
            c and Path(c).suffix.lower() in ('.jpg', '.png') for c in (args.camera, args.belt_camera)):
        ap.error('--real needs live cameras, not still images')
    if args.cmd == 'serve' and args.external_inspect and (not args.taught or args.belt_camera):
        ap.error('--external-inspect needs --taught and no --belt-camera')
    if args.cmd == 'serve' and args.taught and not (args.belt_camera or args.external_inspect):
        ap.error('--taught needs --belt-camera or --external-inspect')
    if args.cmd == 'serve':
        return serve(args)
    if args.cmd == 'trays':
        trays = measure_trays(cv2.imread(args.image), View(args.camera_model))
        pockets = {k[-1]+str(i+1): (pocket_xy(trays, k, i)*1000).round(2).tolist() for k in trays for i in range(6)}
        print(json.dumps(dict(trays=trays, pockets_mm=pockets), indent=2))
        return
    trays = json.loads(args.trays.read_text())['trays']
    poses = json.loads(args.poses.read_text())['poses']
    belt = None if args.belt_xy_mm is None else np.array(args.belt_xy_mm)/1000
    result = fit_poses(poses, trays, belt, OFFSETS['so101_base'])
    result['jaw_open'], result['jaw_closed'] = poses['GRIP_OPEN'][5], poses['GRIP_CLOSE'][5]
    text = json.dumps(result, indent=2)
    print(text)
    if args.out:
        with args.out.open('x') as fp:
            fp.write(text+'\n')


if __name__ == '__main__':
    main()
