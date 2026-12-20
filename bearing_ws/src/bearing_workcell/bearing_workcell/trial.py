"""One-shot integration fixture. Never interfaces with a production master or real robot."""
import argparse
from contextlib import ExitStack, nullcontext
import json
from pathlib import Path
import subprocess
import sys
from threading import Event
from std_srvs.srv import Empty
from time import monotonic, sleep

import cv2
import numpy as np
from gazebo_msgs.srv import GetEntityState, SetEntityState
from gazebo_model_attachment_plugin_msgs.srv import Attach, Detach
from pymodbus.client import ModbusTcpClient
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup

from .arm import SO101
from .evidence import DiagnosticSeries, new_run, metadata
from .camera import Camera
from .check import feed
from .handoff_fixture import H, verify_team_datums
from .hardware import handoff_check, cup_seconds
from .hil import spinning
from .hil_plan import JetsonPlanner
from .kinematics import solve
from .calibration import Calibration, CalibrationError
from .pick_action import PickFailure, failure_code
from .settings import BENCH, CFG, LOCAL, OFFSETS, PORT, STATES, TRAJECTORY, local_only, timeout
from .tray import T, TrayProfile
from .tray_policy import HOLD_MS, MAX_XY_ERROR_MM, wait_for_release


TABLE = OFFSETS['table_height_abs']
SLOT = np.array(OFFSETS['slot_a_origin'])
HEIGHT = BENCH['bearings']['608ZZ'][2]


def name(i):
    return f'piece_{i}' if i else 'bearing'


def check_target_xy(pocket, commanded):
    """Radial error of the fixture relative to the commanded target, both in metres."""
    radial = np.linalg.norm(np.asarray(pocket[:2])-commanded[:2])
    # Exact boundary measurements can differ by a rounding unit after translation.
    if not radial <= MAX_XY_ERROR_MM / 1000 + np.finfo(float).eps:
        raise PickFailure('JIG_GRASP_FAIL', f'Tray target residual {radial*1000:.6f} mm')


def check_fit(record, part_type, idx, delta, *, releasing):
    """Compare actual centre with the seated centre in the pocket frame, in metres."""
    spec = '608ZZ' if part_type == 'DUMMY_608' else part_type
    gap = (T['pocket_diameter_m'] - BENCH['bearings'][spec][1])/2
    target_z = H['drop_clearance_m'] if releasing else 0.
    radial = float(np.linalg.norm(delta[:2]))
    dz = float(delta[2] - target_z)
    stage = 'before_detach' if releasing else 'after_retract'
    if not np.isfinite([radial, dz, gap]).all() or gap <= 0:
        raise PickFailure('JIG_GRASP_FAIL', 'Invalid pocket geometry')
    # Loaded parts may touch the wall. At entry they must still have free clearance.
    fits = radial < gap - 1e-12 if releasing else radial <= gap + 1e-12
    accepted = fits and abs(dz) <= H['seat_z_tolerance_m']
    record('PocketFit', idx=idx, part_type=part_type, stage=stage, accepted=accepted,
           radial_mm=radial*1000, gap_mm=gap*1000, dz_mm=dz*1000, reference_z_mm=target_z*1000)
    if not accepted:
        raise PickFailure('JIG_GRASP_FAIL', f'Pocket {idx} clearance at {stage}: '
                          f'xy={radial*1000:.3f}/{gap*1000:.3f} mm, dz={dz*1000:.3f} mm')


class Trial:
    arm_adapter = SO101
    park_rad = BENCH['park_rad']
    guided_descent = False

    def __init__(self, node, *, native=False, belt=False):
        self.node = node
        self.guarded = False
        self.planner = None
        self.seat_verifier = None
        self.trace = new_run(Path.cwd(), 'trial')
        self.telemetry = DiagnosticSeries(self.trace, 'telemetry')
        self.started = monotonic()
        self.stage = 'startup'
        print('Trial evidence', self.trace, flush=True)
        self.arm = self.arm_adapter(node)
        self.camera = Camera(node, compressed=True, native_png=native, belt=belt)
        group = ReentrantCallbackGroup()
        self.calls = {srv: node.create_client(srv, '/gazebo/'+key, callback_group=group)
                      for srv, key in [(GetEntityState, 'get_entity_state'), (SetEntityState, 'set_entity_state'),
                                       (Attach, 'attach'), (Detach, 'detach')]}

        for phase in ('pause_physics', 'unpause_physics'):
            self.calls[phase] = node.create_client(Empty, '/'+phase, callback_group=group)

    def record(self, phase, **data):
        self.stage = phase
        record = dict(phase=phase, t_ms=round((monotonic()-self.started)*1000),
                      joints_rad=self.arm.position, **data)
        self.telemetry.append(record)

    def capture(self, label):
        bgr, info = self.camera.read(fresh=True)
        if not cv2.imwrite(str(self.trace/(label+'.png')), bgr):
            raise OSError('Failed to save diagnostic frame')
        self.record(label, camera=metadata(info))

    def call(self, srv, request):
        client = self.calls[srv]
        joint = srv in (Attach, Detach)
        deadline = monotonic() + timeout('modbus_io')
        if joint:
            deadline = min(deadline, self.arm.deadline)
        remaining = deadline - monotonic()
        if remaining <= 0 or not client.wait_for_service(timeout_sec=remaining):
            raise TimeoutError('COM_TIMEOUT')
        done = Event()
        # Serialize the last check and dispatch with SO101.interrupt/emergency.
        # Neither service discovery nor waiting for a response holds this lock.
        with self.arm.condition if joint else nullcontext():
            if joint:
                self.check_joint_allowed()
            if monotonic() >= deadline:
                raise TimeoutError('COM_TIMEOUT')
            future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(max(0., deadline-monotonic())):
            future.cancel()
            raise TimeoutError('COM_TIMEOUT')
        response = future.result()
        if not getattr(response, 'success', True):
            raise RuntimeError(f'JIG_GRASP_FAIL: {request} {getattr(response, "message", "")}')
        return response

    def pos(self, body, *, reference='world'):
        query = GetEntityState.Request(name=body, reference_frame=reference)
        p = self.call(GetEntityState, query).state.pose.position
        point = np.array((p.x, p.y, p.z))
        if not np.isfinite(point).all():
            raise PickFailure('JIG_GRASP_FAIL', f'Invalid simulated position for {body}')
        return point

    def check_joint_allowed(self):
        if self.arm.estop or self.arm.interrupted:
            raise RuntimeError('E-stop')
        if monotonic() >= self.arm.deadline:
            raise TimeoutError('COM_TIMEOUT')

    def join(self, parent, link, child, member, joint):
        msg = Attach.Request(joint_name=joint, model_name_1=parent, link_name_1=link,
                             model_name_2=child, link_name_2=member)
        self.fixture_joint(Attach, msg)

    def release(self, parent, child, joint):
        self.fixture_joint(Detach, Detach.Request(joint_name=joint, model_name_1=parent, model_name_2=child))

    def fixture_joint(self, srv, request):
        # Avoid modifying Classic's joint graph during an ODE update. Serial bench only.
        self.check_joint_allowed()
        start = monotonic()
        self.record('joint_request', service=srv.__name__, joint=request.joint_name)
        try:
            self.call('pause_physics', Empty.Request())
            self.check_joint_allowed()
            self.call(srv, request)
        finally:
            # A timed-out pause may have taken effect even if its reply was lost.
            self.call('unpause_physics', Empty.Request())
        self.record('joint_complete', joint=request.joint_name, step_ms=round((monotonic()-start)*1000))

    def guard(self, datum='handoff_test_cup'):
        self.arm.ready()
        names = self.node.get_node_names()
        targets = self.node.get_subscriptions_info_by_topic(TRAJECTORY)
        states = self.node.get_publishers_info_by_topic(STATES)
        if (names.count('part_a_bench') != 1 or 'gazebo' not in names or
                [p.node_name for p in targets] != ['joint_trajectory_controller'] or
                [p.node_name for p in states] != ['joint_state_broadcaster'] or self.arm.estop):
            raise RuntimeError('Expected the independent Gazebo bench')
        self.pos(datum)
        self.camera.read(fresh=True)
        self.guarded = True

    def place(self, idx, xyz, feedback=lambda phase, progress: None):
        dx, dy = TrayProfile.TEAM.pockets()[idx]
        dst = SLOT + [dx, dy, T['floor_m'] + HEIGHT/2]
        def check_pocket(stage):
            # This moving Gazebo tray carries an independent datum at each pocket centre.
            datum = self.pos(f'trial_slot_a::pocket_{idx}')
            delta = datum - (dst + [0, 0, TABLE])
            self.record('TrayDatum', idx=idx, stage=stage, datum_world_m=datum.tolist(),
                        error_mm=float(np.linalg.norm(delta)*1000))
            if stage in ('before_lower', 'at_entry', 'before_detach'):
                check_target_xy(datum, dst)
            if np.linalg.norm(delta) > H['pad_tolerance_m']:
                raise PickFailure('JIG_GRASP_FAIL', f'Pocket {idx} shifted at {stage}')

        self.move_part(idx, xyz, name(idx), HEIGHT, dst, feedback,
                       [name(i) for i in range(idx+1)], check_pocket=check_pocket)
        frame = self.camera.read(fresh=True)
        image, optical = self.verify_frame([idx], frame)
        if not cv2.imwrite(str(self.trace/f'seated-{idx}.png'), image):
            raise OSError('Failed to save local seating evidence')
        if self.seat_verifier is None:
            return float(optical[idx])
        after_stamp = metadata(frame[1])['stamp_ns']
        self.stage = 'JetsonSeat'
        try:
            seat = self.seat_verifier.measure(idx+1, self.trace.name, after_stamp, self.arm.deadline)
        except Exception as exc:
            self.record('JetsonSeatFailed', idx=idx, after_stamp_ns=after_stamp,
                        fail_code=failure_code(exc), reason=str(exc))
            raise
        self.record('JetsonSeat', idx=idx, timing='before_result', after_stamp_ns=after_stamp, **seat)
        return float(seat['place_err_mm'])

    def move_part(self, idx, xyz, part, height, dst, feedback, measured_parts, *,
                  check_pocket=None, before_release=None):
        t = monotonic()
        # Monotonic boundaries, in ms since entering move_part. Keep the ROS
        # feedback contract separate from the actual closing/opening strokes.
        marks = {}

        def mark(name):
            marks[name] = round((monotonic()-t)*1000, 3)

        src = np.array(xyz)
        src[2] -= height/2
        src_world = src + [0., 0., TABLE]
        if np.linalg.norm(self.pos(part)-src_world) > BENCH['pick_tolerance_m']:
            raise RuntimeError('Vision does not match the simulated part')
        x, y = src[:2]
        u, v, h = dst
        opened, grip = H['open_rad'], H['hold_rad']
        high = H['lift_pose_m']
        safe = H['pre_place_m']
        low = h + H['drop_clearance_m']
        targets = [(x, y, high, opened), (*src, opened), (*src, grip), (x, y, high, grip),
                   (u, v, safe, grip), (u, v, low, grip), (u, v, low, opened), (u, v, safe, opened)]
        guided = self.guided_descent and idx >= 0 and check_pocket is None
        if guided:
            targets.insert(5, (u, v, (safe+low)/2, grip))
        elif check_pocket:
            # Joint interpolation bows away from the vertical line. Split the
            # descent where the bottom surface of the bearing enters the collar.
            targets.insert(5, (u, v, h + T['collar_height_m'], grip))
        if self.planner is None:
            poses = [solve(*target) for target in targets]
        else:
            poses, evidence = self.planner.plan(idx, targets, self.arm.limits)
            self.record('JetsonPlan', idx=idx, **evidence)
        mark('approach')
        feedback('APPROACH_PICK', 0.)
        self.record('APPROACH_PICK', idx=idx, detected_m=list(xyz), target_m=dst.tolist())
        print('APPROACH_PICK', idx, src.round(5), flush=True)
        self.arm.move(poses[0])
        mark('above_pick')
        self.arm.move(poses[1])
        mark('close')
        self.arm.move(poses[2])
        mark('closed')
        if np.linalg.norm(self.pos(part)-src_world) > BENCH['pick_tolerance_m']:
            raise RuntimeError('Part displaced before grasp')
        mark('grasp')
        feedback('GRASP', 0.3)
        self.join('so101', 'trial_tcp', part, 'body', 'pick_joint')
        mark('lift')
        self.arm.move(poses[3])
        lifted = self.pos(part)
        self.record('GRASP', idx=idx, lifted_world_m=lifted.tolist())
        print('GRASP', lifted.round(5), flush=True)
        if lifted[2] < src_world[2]+0.008:
            raise RuntimeError('JIG_GRASP_FAIL: no lift')
        mark('transfer')
        feedback('MOVE_PLACE', 0.5)
        self.arm.move(poses[4], planner=self.arm.planned_transfer)
        mark('above_place')
        if guided:
            self.arm.move(poses[6], planner=lambda q: self.arm.planned_descent(poses[5], q))
        elif check_pocket:
            check_pocket('before_lower')
            self.arm.move(poses[5], settle=True)
            check_pocket('at_entry')
            self.arm.move(poses[6], settle=True)
        else:
            self.arm.move(poses[5])
        # The moving jig already requires a full poll interval of consecutive
        # in-band joint feedback at the release pose via settle=True.
        if idx >= 0 and (not check_pocket or BENCH['poll_ms'] < HOLD_MS):
            def check_hold():
                with self.arm.condition:
                    self.check_joint_allowed()
                    if not 0 <= monotonic()-self.arm.received < timeout('modbus_io'):
                        raise TimeoutError('COM_TIMEOUT')
                    if not np.allclose(self.arm.position, poses[-3],
                                       atol=BENCH['joint_tolerance_rad'], rtol=0):
                        raise PickFailure('JIG_GRASP_FAIL', 'Arm left the tray release pose')

            wait_for_release(check_hold, min(self.arm.deadline, t+timeout('pick_place_action')),
                             clock=monotonic, pause=sleep)
        actual = self.pos(part)
        self.record('MOVE_PLACE', idx=idx, actual_world_m=actual.tolist())
        print('MOVE_PLACE', actual.round(5), flush=True)
        if np.linalg.norm(actual[:2]-dst[:2]) > H['part_tolerance_m']:
            raise RuntimeError('JIG_GRASP_FAIL: off target')
        if check_pocket:
            check_pocket('before_detach')
            # Sample both bodies in one physics step, including the tray's tilt.
            delta = self.pos(part, reference=f'trial_slot_a::pocket_{idx}')
            check_fit(self.record, '608ZZ', idx, delta, releasing=True)
        if before_release:
            before_release(actual)
        mark('release')
        feedback('RELEASE', 0.8)
        self.release('so101', part, 'pick_joint')
        if check_pocket:
            check_pocket('after_detach')
        mark('open')
        self.arm.move(poses[-2])
        mark('withdraw')
        self.arm.move(poses[-1])
        mark('return')
        self.arm.move(self.park_rad)
        mark('parked')
        sleep(BENCH['poll_ms']/500)
        settled = self.pos(part)
        err = np.linalg.norm(settled - (dst + [0, 0, TABLE]))
        mark('settled')
        self.record('RELEASE', idx=idx, centre_err_mm=err*1000, step_ms=round(marks['settled']),
                    motion_marks_ms=marks,
                    parts_world_m=[self.pos(body).tolist() for body in measured_parts])
        print('RELEASE', settled.round(5), 'physical centre error (mm)', round(err*1000, 3),
              'elapsed (s)', round(monotonic()-t, 2), flush=True)
        if check_pocket:
            check_pocket('after_retract')
            delta = self.pos(part, reference=f'trial_slot_a::pocket_{idx}')
            check_fit(self.record, '608ZZ', idx, delta, releasing=False)
        if err > H['part_tolerance_m']:
            raise RuntimeError('JIG_GRASP_FAIL: part not seated')
        if monotonic()-t > timeout('pick_place_action'):
            raise TimeoutError('COM_TIMEOUT')
        self.require_retracted()
        self.record('RETRACT_CLEAR', idx=idx)
        return float(err*1000)

    def require_retracted(self):
        if not np.allclose(self.arm.position, self.park_rad, atol=BENCH['joint_tolerance_rad'], rtol=0):
            raise RuntimeError('Arm is not clear')

    def verify_frame(self, indices, frame=None):
        self.require_retracted()
        bgr, info = self.camera.read(fresh=True) if frame is None else frame
        try:
            pose = Calibration.from_frame(bgr, info)
        except CalibrationError as exc:
            raise PickFailure('CAL_MARKER_MISS', str(exc)) from exc
        # The blue fixture is saturated. The steel race is grey and has a blue bore.
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        offsets = {}
        for idx in indices:
            dx, dy = TrayProfile.TEAM.pockets()[idx]
            centre = SLOT+[dx, dy, T['floor_m']+HEIGHT]
            expected = pose.project(centre)
            scale = pose.scale_at(centre)
            radius = int(round(0.013*scale))
            x, y = np.rint(expected).astype(int)
            crop = hsv[y-radius:y+radius+1, x-radius:x+radius+1]
            mask = cv2.inRange(crop, (0, 0, 28), (179, 135, 255))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                raise RuntimeError(f'Pocket {idx}: no ring')
            contour = max(contours, key=cv2.contourArea)
            (a,b), r = cv2.minEnclosingCircle(contour)
            error = np.linalg.norm(pose.intersect([a+x-radius, b+y-radius], centre[2]) - centre)
            offsets[idx] = error*1000
            self.record('verify', idx=idx, optical_mm=error*1000, radius_mm=r/scale*1000,
                        camera=metadata(info))
            print(f'pocket {idx} optical offset {error*1000:.2f} mm, radius {r/scale*1000:.2f} mm', flush=True)
            if error > H['part_tolerance_m'] or not 0.008 <= r/scale <= 0.014:
                raise RuntimeError('JIG_GRASP_FAIL: camera verification')
        return bgr, offsets

    def cup_move(self, target):
        start = self.pos('handoff_test_cup')
        mass = H['dry_mass_kg'] + CFG['system']['tray_capacity']*BENCH['bearings']['608ZZ'][3]
        handoff_check(target, mass)
        duration = cup_seconds(np.linalg.norm(target-start))
        began = monotonic()
        while True:
            if self.arm.estop or self.arm.interrupted:
                raise RuntimeError('E-stop')
            u = min(1., (monotonic()-began)/max(duration, 0.01))
            msg = SetEntityState.Request()
            msg.state.name = 'handoff_test_cup'
            msg.state.reference_frame = 'world'
            msg.state.pose.orientation.w = 1.
            p = msg.state.pose.position
            p.x, p.y, p.z = start + (target-start)*(3*u*u-2*u*u*u)
            self.call(SetEntityState, msg)
            if u == 1:
                break
            sleep(0.012)

    def handoff(self):
        ids = range(CFG['system']['tray_capacity'])
        started = monotonic()
        self.record('handoff', virtual_grip=True, before_m=[self.pos(name(j)).tolist() for j in ids])
        frame, _ = self.verify_frame(ids)
        if not cv2.imwrite(str(self.trace/'filled.png'), frame):
            raise OSError('Cannot record the filled tray')
        tray = self.pos('trial_slot_a')
        if np.linalg.norm(tray-(SLOT+[0,0,TABLE])) > H['pad_tolerance_m']:
            raise RuntimeError('Tray off datum')
        verify_team_datums(self.pos, tray)
        for i in ids:
            dx, dy = TrayProfile.TEAM.pockets()[i]
            if np.linalg.norm(self.pos(name(i))-tray-[dx,dy,T['floor_m']+HEIGHT/2]) > H['part_tolerance_m']:
                raise RuntimeError(f'Pocket {i} not seated')
        top = tray + [0, 0, TrayProfile.TEAM.contact_m]
        self.cup_move(top+[0, 0, H['cup_clearance_m']])
        self.cup_move(top)
        if np.linalg.norm(self.pos('handoff_test_cup')-top) > H['pad_tolerance_m']:
            raise RuntimeError('Cup alignment')
        print('HANDOFF_TEST: six seated, arm clear, virtual grip aligned', flush=True)
        # This open tray has no physical grip. Fixed joints only test motion.
        for i in ids:
            self.join('trial_slot_a', f'pocket_{i}', name(i), 'body', f'seat_{i}')
        self.join('handoff_test_cup', 'tip', 'trial_slot_a', 'pad', 'suction')
        self.cup_move(top+[0,0,H['lift_m']])
        self.cup_move(top+[-H['transport_m'],0,H['lift_m']])
        sleep(0.2)
        after = self.pos('trial_slot_a')
        print('TRAY DELTA mm', ((after-tray)*1000).round(2), flush=True)
        if np.linalg.norm(after-tray-[-H['transport_m'],0,H['lift_m']]) > H['pad_tolerance_m']:
            raise RuntimeError('Mock handoff failed')
        for i in ids:
            dx, dy = TrayProfile.TEAM.pockets()[i]
            if np.linalg.norm(self.pos(name(i))-after-[dx,dy,T['floor_m']+HEIGHT/2]) > H['part_tolerance_m']:
                raise RuntimeError('Part slipped during simulated handoff')
        if monotonic()-started > timeout('handover_action'):
            raise TimeoutError('COM_TIMEOUT')
        self.record('transfer', virtual_grip=True, delta_mm=((after-tray)*1000).tolist())
        print('PASS: virtual grip only, 6/6 retained by simulated joints', flush=True)


def main():
    local_only()
    parser = argparse.ArgumentParser()
    parser.add_argument('--picks', type=int, choices=[1, 6], required=True)
    parser.add_argument('--native', action='store_true', help='Require 720p lossless PNG from Gazebo')
    parser.add_argument('--local-geometry-only', action='store_true')
    parser.add_argument('--action', action='store_true', help='Exercise the isolated ROS PickPlace interface')
    parser.add_argument('--jetson-plan-socket', type=Path,
                        help='Use the real Jetson to solve joint targets for the Gazebo arm')
    parser.add_argument('--jetson-seat-tool', type=Path,
                        help='Path to verify_seating.py relative to the board project for online pocket checks')
    parser.add_argument('--jetson-action', action='store_true',
                        help='Host PickPlace on the real Jetson and send test goals over USB ROS')
    parser.add_argument('--dobot-hil', action='store_true',
                        help='Move the loaded tray with a same-world articulated Magician to a fixed deck')
    args = parser.parse_args()
    if args.dobot_hil and not args.action:
        parser.error('--dobot-hil uses the isolated action fixture and requires --action')
    if args.jetson_action and not args.jetson_plan_socket:
        parser.error('--jetson-action requires --jetson-plan-socket')
    if args.jetson_seat_tool and (not args.jetson_plan_socket or args.picks != 6):
        parser.error('Online seating checks require --jetson-plan-socket and an empty six-pick trial')
    if args.jetson_seat_tool and (args.jetson_seat_tool.is_absolute() or '..' in args.jetson_seat_tool.parts
                                  or args.jetson_seat_tool.name != 'verify_seating.py'):
        parser.error('Use a relative path to the board project seating tool')
    if args.jetson_plan_socket and (not args.action or args.local_geometry_only):
        parser.error('Jetson planning requires --action and Jetson inspection')
    if not Path('bearing_ws/src/bearing_workcell').is_dir() or CFG['system']['mode'] != 'sim':
        parser.error('Run in simulation at the project root')
    rclpy.init()
    node = rclpy.create_node('part_a_trial')
    trial = Trial(node, native=args.native)
    client = ModbusTcpClient(LOCAL, port=PORT, timeout=timeout('modbus_io'), retries=0)
    try:
        planner = JetsonPlanner(args.jetson_plan_socket) if args.jetson_plan_socket else nullcontext()
        with spinning(node, multi=args.action), planner as trial.planner, ExitStack() as adapters:
            trial.guard()
            dobot = None
            if args.dobot_hil:
                from .dobot_hil import DobotHIL
                dobot = DobotHIL(trial)
            if args.jetson_seat_tool:
                trial.seat_verifier = adapters.enter_context(trial.planner.seating_worker(args.jetson_seat_tool))
                trial.record('SeatVerificationReady', host=trial.planner.board['host'])
            remote_actions = None
            if args.jetson_action:
                from .hil_action import JetsonActions
                remote_actions = adapters.enter_context(JetsonActions(trial))
            elif args.action:
                from .pick_action import PickServer, request_pick
                server = PickServer(trial)
            if not client.connect():
                raise TimeoutError('COM_TIMEOUT')
            for idx in range(args.picks):
                trial.record('feed', idx=idx)
                elapsed = feed(client)
                if elapsed is None:
                    trial.record('DONE', idx=idx, recovered=True)
                    print(f'Feed {idx}: recovered completed supply', flush=True)
                else:
                    trial.record('DONE', idx=idx, step_ms=round(1000*elapsed))
                    print(f'Feed {idx} {elapsed:.2f}s', flush=True)
                trial.capture(f'inspect-{idx}')
                if args.local_geometry_only:
                    from .inspection import estimate
                    result, _ = estimate(*trial.camera.read(fresh=True))
                    if result.part_type != '608ZZ' or result.fail_code != 'NONE':
                        raise RuntimeError('No simulated 608ZZ')
                    xyz = [result.pick_x_m, result.pick_y_m, result.pick_z_m]
                    print('Local geometry only, no quality decision', flush=True)
                else:
                    data = subprocess.check_output([sys.executable, '-m', 'bearing_workcell.probe',
                                                    '--json', '--return-failures'],
                                                   timeout=timeout('inspect_service')*2)
                    result = json.loads(data)
                    trial.record('Jetson', idx=idx, response=result)
                    print('Jetson', result, flush=True)
                    if (result['part_type'], result['verdict'], result['fail_code']) != ('608ZZ', 'OK', 'NONE'):
                        raise RuntimeError('Trial stopped before pick: '+str(result))
                    xyz = [result[f'pick_{axis}_m'] for axis in 'xyz']
                if args.action:
                    if remote_actions is not None:
                        remote_actions.pick(idx, xyz)
                    else:
                        request_pick(trial, idx, xyz)
                else:
                    trial.place(idx, xyz)
            if args.action and remote_actions is None:
                server.server.destroy()
            (dobot or trial).handoff()
            trial.capture('transferred')
            trial.record('PASS')
    except Exception as exc:
        with spinning(node):
            if trial.guarded:
                trial.arm.stop()
            trial.record('failed', during=trial.stage, reason=str(exc))
            try:
                trial.capture('failure')
            except Exception as capture_error:
                trial.record('capture unavailable', reason=str(capture_error))
        raise
    finally:
        client.close()
        try:
            from .report import render
            render([trial.trace], trial.trace/'report.html')
        except Exception as error:
            print(f'Report unavailable: {error}', file=sys.stderr)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
