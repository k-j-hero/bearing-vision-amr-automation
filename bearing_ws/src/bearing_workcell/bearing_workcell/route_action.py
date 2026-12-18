"""Part A stateless PickPlace endpoint for the isolated, team-pitch Gazebo fixture."""
import argparse
from itertools import pairwise
from math import ceil, sqrt
from pathlib import Path
import re
from threading import Event
from time import monotonic

from gazebo_msgs.srv import GetEntityState, GetModelList
import numpy as np
import rclpy
import yaml
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .arm import SO101, joint_limits, motion_limits, trajectory
from .evidence import dump
from .geometry import NG_PLATE_HEIGHT_M
from .hil import spinning
from .hil_plan import JetsonPlanner
from .hil_action import JetsonActions, PARTS, part_height, routed_goal, stopped_belt_goal
from .kinematics import solve
from .pick_action import ENDPOINT, PickFailure, PickServer
from .settings import ARM, BENCH, CFG, OFFSETS, SHARE, local_only, timeout
from .tray import T, TrayProfile
from .trial import TABLE, Trial, check_fit

PIECE = re.compile(r'ut_(' + '|'.join(PARTS) + r')_([0-9]+)$')


def destination(goal):
    if not routed_goal(goal):
        raise ValueError('Unsupported part, verdict, destination or pocket')
    if goal.target_slot == 'NG_ZONE':
        x, y, z = OFFSETS['ng_zone']
        return np.array([x, y, z + NG_PLATE_HEIGHT_M + part_height(goal.part_type)/2])
    origin = np.array(OFFSETS[goal.target_slot.lower()+'_origin'])
    dx, dy = TrayProfile.TEAM.pockets()[goal.pocket_idx]
    return origin + [dx, dy, T['floor_m'] + part_height(goal.part_type)/2]


def part_radius(spec):
    return BENCH['bearings']['608ZZ' if spec == 'DUMMY_608' else spec][1]/2


def check_reject(centre, spec, *, releasing=False):
    """Check the whole footprint and vertical support in table coordinates."""
    zone = OFFSETS['ng_zone']
    radius = part_radius(spec)
    height = zone[2] + NG_PLATE_HEIGHT_M + part_height(spec)/2
    if releasing:
        height += BENCH['handoff']['drop_clearance_m']
    if (not np.isfinite(centre).all()
            or np.any(np.abs(centre[:2]-zone[:2]) + radius > np.asarray(BENCH['ng_plate_m'])/2)
            or abs(centre[2]-height) > BENCH['handoff']['seat_z_tolerance_m']):
        raise PickFailure('JIG_GRASP_FAIL', 'NG part over edge or at unexpected height')


def reject_target(nominal, obstacles):
    """Choose within the simulated NG plate from current positions, never a slot counter."""
    half = np.asarray(BENCH['ng_plate_m']) / 2
    diameter = max(spec[1] for spec in BENCH['bearings'].values())
    margin = BENCH['handoff']['part_tolerance_m']
    # Keep the opening jaws clear along X. Leave room for the worst-case error
    # of this release, using measured centres of already deposited parts.
    step = half[1] - diameter/2 - margin
    if (not np.isfinite(half).all() or min(half) <= diameter/2 + margin
            or step <= diameter + margin):
        raise PickFailure('JIG_GRASP_FAIL', 'Invalid NG plate clearance')
    for offset in (0., step, -step):
        target = nominal + [0., offset, 0.]
        if all(np.linalg.norm(target[:2]-p[:2]) > diameter+margin for p in obstacles):
            return target
    raise PickFailure('JIG_GRASP_FAIL', 'NG plate full or obstructed, confirm physical removal')


def park_pose(profile):
    """Bench-only return pose. Leave the shared bench and moving tray unchanged."""
    if (CFG['system']['mode'], CFG['system']['exp_tag']) != ('sim', 'dev_test'):
        raise ValueError('Compact park requires the development simulator')
    if profile not in ('compact', 'clear'):
        raise ValueError('Unknown fixed-tray park profile')
    pose = yaml.safe_load((SHARE/'config/route_park.yaml').read_text())[profile+'_rad']
    motion_limits(BENCH['park_rad'], pose, joint_limits())
    if pose[-1] != BENCH['park_rad'][-1]:
        raise ValueError('The parked jaw must remain open')
    return pose


def compact_park():
    return park_pose('compact')


def _profile(delta, speeds, acceleration):
    """Time to peak speed and time at peak for a synchronized joint group."""
    distance = np.abs(delta)
    active = distance > 0
    minimum = BENCH['poll_ms']/1000
    if not active.any():
        return minimum/2, 0.
    rate = min(np.asarray(speeds)[active] / distance[active])
    accel = acceleration / max(distance)
    peak = min(rate, sqrt(accel))
    ramp = peak / accel
    cruise = max(0., 1/peak - ramp)
    stretch = max(1., minimum/(2*ramp + cruise))
    return ramp*stretch, cruise*stretch


def _sample(t, ramp, cruise):
    """Normalized displacement and velocity of a bounded rest-to-rest motion."""
    peak = 1/(ramp+cruise)
    if t <= 0:
        return 0., 0.
    if t < ramp:
        return .5*peak*t*t/ramp, peak*t/ramp
    if t < ramp+cruise:
        return peak*(t-ramp/2), peak
    left = max(0., 2*ramp+cruise-t)
    return 1-.5*peak*left*left/ramp, peak*left/ramp


def _knots_ns(groups):
    return sorted({round((delay+t)*1e9) for _, delay, ramp, cruise in groups
                   for t in (0., ramp, ramp+cruise, 2*ramp+cruise)})


def _command(start, groups):
    # Sample at every change of acceleration, including a delayed start. Cubic
    # Hermite interpolation reproduces the quadratic motion between knots.
    stamps = _knots_ns(groups)
    if any(b-a < 1_000_000 for a, b in pairwise(stamps)):
        # Near-coincident knots amplify position roundoff by 1/dt². Replan
        # only these profiles on the fixture's 1 ms grid. Rounding both
        # ramp and cruise up cannot increase peak speed or acceleration.
        # The turn can grow by <3 ticks, so reserve one extra for its first third.
        groups = [(delta, (ceil(delay*1000)+1)/1000 if delay else 0.,
                   ceil(ramp*1000)/1000, ceil(cruise*1000)/1000)
                  for delta, delay, ramp, cruise in groups]
        stamps = _knots_ns(groups)
    command = JointTrajectory(joint_names=list(ARM))
    for ns in stamps:
        q = np.array(start, dtype=float)
        dq = np.zeros_like(q)
        for delta, delay, ramp, cruise in groups:
            fraction, rate = _sample(ns/1e9-delay, ramp, cruise)
            q += delta*fraction
            dq += delta*rate
        command.points.append(JointTrajectoryPoint(
            positions=q.tolist(), velocities=dq.tolist(),
            time_from_start=Duration(nanoseconds=ns).to_msg()))
    return command, stamps[-1]/1e9


class RouteArm(SO101):
    """Synchronized rest-to-rest segments for the stopped-belt fixture only."""

    def planned_move(self, target):
        speeds, acceleration = motion_limits(self.position, target, self.limits)
        delta = np.asarray(target) - self.position
        if not delta.any():
            minimum = BENCH['poll_ms']/1000
            return trajectory(target, minimum), minimum
        return _command(self.position, [(delta, 0., *_profile(delta, speeds, acceleration))])

    def planned_transfer(self, target):
        """Sweep the lifted part past the conveyor guides before lowering it."""
        speeds, acceleration = motion_limits(self.position, target, self.limits)
        delta = np.asarray(target) - self.position
        if abs(delta[-1]) > BENCH['joint_tolerance_rad']:
            raise ValueError('Keep the gripper closed during transfer')
        turn = np.zeros_like(delta)
        # Rotate the base and counter-rotate the wrist together to preserve yaw.
        turn[[0, 4]] = delta[[0, 4]]
        reach = delta - turn
        a, b = _profile(turn, speeds, acceleration)
        c, d = _profile(reach, speeds, acceleration)
        sweep = 2*a+b
        # Keep full lift for at least the first third of the sweep. When the
        # reach is long, allow it to finish after the turn instead of speeding up.
        delay = max(sweep/3, sweep-(2*c+d))
        return _command(self.position, [(turn, 0., a, b), (reach, delay, c, d)])

    def planned_descent(self, middle, target):
        """Two cubic segments through the vertical IK midpoint, without a stop."""
        speeds, accel = motion_limits(self.position, target, self.limits)
        motion_limits(self.position, middle, self.limits)
        start = np.asarray(self.position)
        delta = np.asarray(target)-start
        offset = np.asarray(middle)-start-delta/2
        if max(abs(start[-1]-q[-1]) for q in (middle, target)) > BENCH['joint_tolerance_rad']:
            raise ValueError('Keep the gripper closed during descent')
        # Per half, u in [0,1]. First half q=q0+d*u²/2+e*(3u²-2u³);
        # reverse the second half. Bound speed and acceleration analytically.
        half = max(BENCH['poll_ms']/2000, max((abs(delta)+1.5*abs(offset))/speeds),
                   sqrt(max(abs(delta)+6*abs(offset))/accel))
        half_ns = int(np.ceil(half*1e9))
        velocity = delta/(half_ns*1e-9)
        command = JointTrajectory(joint_names=list(ARM))
        for i, q in enumerate((start, middle, target)):
            command.points.append(JointTrajectoryPoint(
                positions=list(map(float, q)), velocities=velocity.tolist() if i == 1 else [0.]*len(ARM),
                time_from_start=Duration(nanoseconds=i*half_ns).to_msg()))
        return command, 2*half_ns*1e-9


class RouteServer(PickServer):
    accepts = staticmethod(routed_goal)

    def execute_goal(self, goal, feedback):
        return self.trial.place_goal(goal, feedback)


class RouteTrial(Trial):
    arm_adapter = RouteArm
    guided_descent = True

    def __init__(self, node, *, native=False):
        super().__init__(node, native=native)
        self.calls[GetModelList] = node.create_client(GetModelList, '/get_model_list',
                                                       callback_group=ReentrantCallbackGroup())

    view_check = None

    def _park_snapshot(self):
        self.check_joint_allowed()
        with self.arm.condition:
            super().require_retracted()
            position, received = self.arm.position, self.arm.received
        if monotonic()-received >= timeout('modbus_io'):
            raise TimeoutError('COM_TIMEOUT')
        return position

    def require_retracted(self):
        if self.view_check is None:
            return super().require_retracted()
        # Projection is expensive. Keep joint callbacks live and recheck the
        # latest position, freshness, stop latch and deadline before returning.
        self.view_check(self._park_snapshot())
        self._park_snapshot()

    def prepare_compact_park(self, *, view_check=None):
        """Move once before the first feed, never between action and verification."""
        local_only()
        if not self.guarded or self.planner is not None:
            raise RuntimeError('Prepare the empty route fixture before starting the controller')
        self.check_joint_allowed()
        self.require_retracted()
        names = self.call(GetModelList, GetModelList.Request()).model_names
        if any(PIECE.fullmatch(name) for name in names):
            raise RuntimeError('Expected an empty fixture for park setup')
        profile = 'compact' if view_check is None else 'clear'
        pose = park_pose(profile)
        if view_check is not None:
            view_check(pose)
        self.arm.move(pose, settle=True)
        self.park_rad = pose
        self.view_check = view_check
        self.require_retracted()
        dump(self.trace/'route_park.json', dict(profile=profile, park_rad=pose,
             initial_rad=list(self.arm.position)), exclusive=True)

    def verify_grid(self, slot):
        key = slot.lower() + '_origin'
        request = GetEntityState.Request(name='route_'+key, reference_frame='world')
        pose = self.call(GetEntityState, request).state.pose
        p, q = pose.position, pose.orientation
        origin = np.array(OFFSETS[key]) + [0., 0., TABLE]
        shift = np.linalg.norm(np.array([p.x, p.y, p.z]) - origin)
        # Bound displacement of the farthest pocket under a rigid rotation.
        radius = max(np.hypot(x, y) for x, y in TrayProfile.TEAM.pockets())
        displacement = shift + 2 * radius * np.linalg.norm([q.x, q.y, q.z])
        gap = (T['pocket_diameter_m'] - BENCH['bearings']['608ZZ'][1]) / 2
        if not np.isclose(np.linalg.norm([q.x, q.y, q.z, q.w]), 1.) or not displacement < gap:
            raise PickFailure('JIG_GRASP_FAIL', 'Unexpected fixed tray pose for '+slot)
        # Map the world-space centre back into this fixed tray's actual frame.
        k = np.array([[0., -q.z, q.y], [q.z, 0., -q.x], [-q.y, q.x, 0.]])
        return np.array([p.x, p.y, p.z]), np.eye(3) + 2*(q.w*k + k@k)

    def guard(self):
        for slot in ('SLOT_A', 'SLOT_B'):
            self.verify_grid(slot)
        super().guard('route_slot_b_origin')
        if ENDPOINT+'/_action/send_goal' in dict(self.node.get_service_names_and_types()):
            raise RuntimeError('Another PickPlace server is already present')

    def place_goal(self, goal, feedback):
        height = part_height(goal.part_type)
        xyz = np.array([goal.pick_x_m, goal.pick_y_m, goal.pick_z_m])
        src = xyz - [0., 0., height/2]
        solve(*src)  # Reject unreachable coordinates before issuing any trajectory.
        if not stopped_belt_goal(goal):
            raise PickFailure('JIG_GRASP_FAIL', 'Pick pose is outside the guarded stopped-belt window')
        dst = destination(goal)
        pieces = self.call(GetModelList, GetModelList.Request()).model_names
        candidates = []
        other_specs = []
        in_tray = goal.target_slot != 'NG_ZONE'
        rejects = {}
        for body in pieces:
            match = PIECE.fullmatch(body)
            if not match:
                if body.startswith('ut_'):
                    raise PickFailure('JIG_GRASP_FAIL', 'Unexpected test part in workspace')
                continue
            world = self.pos(body)
            centre = world - [0, 0, TABLE]
            if not np.isfinite(centre).all():
                raise PickFailure('JIG_GRASP_FAIL', 'Invalid part position')
            if np.linalg.norm(centre-src) <= BENCH['pick_tolerance_m']:
                candidates.append((body, match[1]))
            if not in_tray:
                # Include parts overhanging an edge. Unknown ut_* bodies must
                # never be treated as a valid free location.
                if np.all(np.abs(centre[:2]-dst[:2]) <=
                          (np.asarray(BENCH['ng_plate_m'])+T['pocket_diameter_m'])/2):
                    check_reject(centre, match[1])
                    rejects[body] = centre
            elif (np.linalg.norm(centre[:2]-dst[:2]) <=
                  BENCH['bearings']['608ZZ'][1] + BENCH['handoff']['part_tolerance_m']):
                raise PickFailure('JIG_GRASP_FAIL', 'Destination occupied')
            elif match[1] != goal.part_type:
                other_specs.append((body, match[1], world))
        if len(candidates) != 1 or candidates[0][1] != goal.part_type:
            raise PickFailure('JIG_GRASP_FAIL', 'Expected one matching part at the stop')
        if in_tray:
            # The master selects the slot. Check only its current footprint so
            # a cleared tray can accept a different type on the very next goal.
            origin, rotation = self.verify_grid(goal.target_slot)
            for body, spec, world in other_specs:
                x, y, _ = rotation.T @ (world - origin)
                # Check the disk against the tray rectangle, including an
                # overhanging part whose centre has crossed an edge or corner.
                dx = max(0., abs(x) - T['width_m']/2)
                dy = max(0., abs(y) - T['depth_m']/2)
                if np.hypot(dx, dy) <= part_radius(spec) + np.finfo(float).eps:
                    raise PickFailure('JIG_GRASP_FAIL',
                                      f'{goal.target_slot} contains {spec} ({body}), '
                                      f'cannot mix with requested {goal.part_type}')
            pocket = dst - OFFSETS[goal.target_slot.lower()+'_origin']
        else:
            dst = reject_target(dst, rejects.values())
            self.record('RejectTarget', part=candidates[0][0], target_m=dst.tolist(),
                        retained=list(rejects))

        def fit(world, releasing=True):
            origin, rotation = self.verify_grid(goal.target_slot)
            delta = rotation.T @ (world - origin) - pocket
            check_fit(self.record, goal.part_type, goal.pocket_idx, delta, releasing=releasing)
            return delta

        def check_plate(world, releasing=True):
            limit = BENCH['handoff']['part_tolerance_m']
            diameter = max(s[1] for s in BENCH['bearings'].values())
            check_reject(world - [0, 0, TABLE], goal.part_type, releasing=releasing)
            for body, prior in rejects.items():
                now = self.pos(body) - [0, 0, TABLE]
                check_reject(now, PIECE.fullmatch(body)[1])
                if np.linalg.norm(now-prior) > limit or np.linalg.norm(now[:2]-world[:2]) <= diameter:
                    raise PickFailure('JIG_GRASP_FAIL', 'NG separation or retention lost')

        part = candidates[0][0]
        self.record('route', part=part, part_type=goal.part_type,
                    slot=goal.target_slot, idx=goal.pocket_idx, verdict=goal.verdict,
                    guided_descent=self.guided_descent and goal.pocket_idx >= 0)
        self.move_part(goal.pocket_idx, xyz, part, height, dst, feedback, [part],
                       before_release=fit if in_tray else check_plate)
        # Gazebo ground truth, sampled again after the arm has completed retraction.
        world = self.pos(part)
        actual = world - [0, 0, TABLE]
        if not in_tray:
            check_plate(world, releasing=False)
        delta = fit(world, releasing=False) if in_tray else actual-dst
        err = float(np.linalg.norm(delta)*1000)
        self.record('route_verified', source='gazebo_ground_truth', part=part,
                    target_m=dst.tolist(), measured_m=actual.tolist(), place_err_mm=err)
        if err > BENCH['handoff']['part_tolerance_m']*1000:
            raise PickFailure('JIG_GRASP_FAIL', 'Part displaced after retraction')
        return err


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--jetson-plan-socket', type=Path,
                        help='Serve USB ROS goals on Jetson with the native Gazebo route fixture')
    args = parser.parse_args()
    local_only()
    if CFG['system']['mode'] != 'sim' or not Path('bearing_ws/src/bearing_workcell').is_dir():
        raise RuntimeError('Start in the simulation project root')
    rclpy.init()
    node = rclpy.create_node('part_a_route_server')
    trial = RouteTrial(node, native=args.jetson_plan_socket is not None)
    try:
        with spinning(node, multi=True):
            trial.guard()
            if args.jetson_plan_socket is not None:
                with JetsonPlanner(args.jetson_plan_socket) as trial.planner:
                    with JetsonActions(trial, routes=True, ros_master=True) as actions:
                        print('Jetson USB PickPlace ready', flush=True)
                        actions.serve()
                return
            server = RouteServer(trial)
            try:
                print('Route PickPlace ready', flush=True)
                Event().wait()
            finally:
                server.server.destroy()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
