"""Overhead view -> table XY -> IK for the master's /cell/inspect and /cell/pick_place.

A bench alternative to field_host's taught routes, covering all twelve pockets. `fit` turns
hand-guided poses into joint zeros and a base position. `serve` runs a simulated serial bus
unless --real is given. There is no defect inspection here: use exp_tag dev_test only.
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
from .settings import ARM, OFFSETS
from .tray_profile import V2

STEP = tau / 4096
BELT_Z, PART_H, GRIP_H = .060, .007, .003  # GRIP_H: TCP above the bearing's lower face
SEAT_Z = V2.seat_m
BELT_CLEAR, TRAY_CLEAR = .085, .055        # TCP height while travelling
PARK = (.030, .165, .085)                  # between the two trays
BELT_ROI = (895, 490, 1070, 715)           # px, in the calibration photo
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


class SimBus:
    """Simulated servos at the bench drive speed. Exercises FieldArm without a serial port."""
    def __init__(self, axes, ticks, speed=SPEED):
        self.axes, self.speed = axes, speed
        self.start = self.goal = list(ticks)
        self.at = monotonic()

    def _now(self):
        reach = (monotonic()-self.at)*self.speed
        return [round(s+max(-reach, min(reach, g-s))) for s, g in zip(self.start, self.goal)]

    def sample(self, ids, end):
        return tuple(State(a.motor_id, t, g, t != g, True, SPEED, ACC, 0, a.homing_raw, a.min_tick, a.max_tick)
                     for a, t, g in zip(self.axes, self._now(), self.goal))

    def _positions(self, ids, ticks, end):
        self.start, self.goal, self.at = self._now(), list(ticks), monotonic()

    def close(self):
        pass


def sim_arm(fit, ticks, permit):
    arm = FieldArm.__new__(FieldArm)
    from threading import Event, RLock
    arm.axes, arm.ids = fit.axes, tuple(a.motor_id for a in fit.axes)
    arm.bounds, arm._permit = _bounds(), permit
    arm._stopped, arm._dispatch, arm._owner = Event(), RLock(), Lock()
    arm._closed, arm._estop, arm.latest_sample, arm.hold_verified = False, None, None, None
    arm._bus = SimBus(fit.axes, ticks)
    return arm


def run(arm, steps, feedback, deadline):
    seen = set()
    phases = {'ABOVE': 'APPROACH_PICK', 'GRASP': 'GRASP', 'TRANSFER': 'MOVE_PLACE', 'RELEASE': 'RELEASE'}
    for n, (stage, ticks) in enumerate(steps):
        if stage in phases and stage not in seen:
            feedback(phases[stage], n/len(steps))
        seen.add(stage)
        arm.move([a.angle(t) for a, t in zip(arm.axes, ticks)], deadline=deadline)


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
        self.still = cv2.imread(source) if Path(source).is_file() else None
        self.cap = None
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
    park = fit.solve(*PARK, fit.jaw_open, 40)
    rclpy.init()
    node = rclpy.create_node('bearing_ik_cell')
    log = node.get_logger()
    state = dict(data={}, at=-1e9)
    memory = dict(answer=None, image=None)
    port = Lock()                   # an idle read must never collide with a motion

    def permit():
        d = state['data']
        return (monotonic()-state['at'] < 2.5 and not d.get('estop_latched', True)
                and d.get('cell_state') in ('PICK', 'PLACE_OK') and d.get('corridor_locked_by') == 'SO101')

    if args.real:
        if not all(v <= args.max_error_mm for v in json.loads(Path(args.fit).read_text())['held_out_mm'].values()):
            raise SystemExit('Held-out calibration error is above the limit')
        arm = FieldArm(fit.axes, mode='real', permit=permit)
        # Read only. Torque, speed and the park pose are set up by the operator.
        arm.read_ready([a.angle(t) for a, t in zip(fit.axes, park)])
    else:
        arm = sim_arm(fit, park, permit)
        arm._estop = False              # simulated bus only
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def on_state(msg):
        state.update(data=json.loads(msg.data), at=monotonic())
    node.create_subscription(String, '/cell/state', on_state, qos)
    node.create_subscription(Bool, '/cell/emergency_stop', arm.emergency, qos)

    def inspect(req, res):
        start = monotonic()
        res.part_type, res.verdict, res.fail_code = 'UNKNOWN', 'NONE', 'NONE'
        memory['answer'] = None
        try:
            img = camera.read()
            part = find_belt_part(img, view)
            if part is not None:
                (x, y), width, res.glare_pixel_ratio = part
                kind = min((('606ZZ', .017), ('607ZZ', .019), ('608ZZ', .022)), key=lambda k: abs(k[1]-width))
                if abs(kind[1]-width) > .003:
                    raise CellError('VIS_GLARE_FAIL', f'Unexpected diameter {width*1e3:.1f} mm')
                res.part_type, res.verdict = kind[0], 'OK'
                res.pick_x_m, res.pick_y_m, res.pick_z_m = float(x), float(y), BELT_Z+PART_H
                memory.update(answer=(res.pick_x_m, res.pick_y_m), image=img)
                log.info(f'{kind[0]} {width*1e3:.1f} mm at ({x*1e3:.1f}, {y*1e3:.1f}) mm, no defect check')
        except CellError as exc:
            res.fail_code = exc.code
            log.error(str(exc))
        res.step_ms = round(1000*(monotonic()-start))
        return res
    node.create_service(InspectPart, '/cell/inspect', inspect)

    class Pick(PickServer):
        accepts = staticmethod(lambda g: routed_goal(g) and g.target_slot != 'NG_ZONE')

        def execute_goal(self, goal, feedback):
            answer, memory['answer'] = memory['answer'], None
            if answer is None or hypot(goal.pick_x_m-answer[0], goal.pick_y_m-answer[1]) > 1e-5:
                raise PickFailure('JIG_GRASP_FAIL', 'Goal does not match the last inspection')
            until = monotonic()+1.       # /cell/state PICK may arrive just after the goal
            while not permit() and monotonic() < until:
                sleep(.02)
            try:
                _, steps = plan(fit, trays, answer, goal.target_slot, goal.pocket_idx)
                with port:
                    run(arm, steps, feedback, arm.deadline)
                if not args.real:
                    log.info('SIMULATED ARM: placement not measured')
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
    args = ap.parse_args(argv)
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
