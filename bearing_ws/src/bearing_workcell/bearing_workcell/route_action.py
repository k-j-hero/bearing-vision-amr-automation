"""Part A stateless PickPlace endpoint for the isolated, team-pitch Gazebo fixture."""
import argparse
from math import sqrt
from pathlib import Path
import re
from threading import Event

from gazebo_msgs.srv import GetEntityState, GetModelList
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .arm import SO101, motion_limits, trajectory
from .geometry import NG_PLATE_HEIGHT_M
from .hil import spinning
from .hil_plan import JetsonPlanner
from .hil_action import JetsonActions, PARTS, part_height, routed_goal, stopped_belt_goal
from .kinematics import solve
from .pick_action import ENDPOINT, PickFailure, PickServer
from .settings import ARM, BENCH, CFG, OFFSETS, local_only
from .tray import T, TrayProfile
from .trial import TABLE, Trial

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


class RouteArm(SO101):
    """Synchronized rest-to-rest segments for the stopped-belt fixture only."""

    def planned_move(self, target):
        speeds, acceleration = motion_limits(self.position, target, self.limits)
        start = np.asarray(self.position)
        delta = np.asarray(target) - start
        active = np.abs(delta) > 0.
        minimum = BENCH['poll_ms']/1000
        if not active.any():
            return trajectory(target, minimum), minimum

        # Every joint follows the same normalized distance from 0 to 1. The
        # slowest joint bounds its peak rate, and the longest bounds acceleration.
        rate_limit = min(np.asarray(speeds)[active] / np.abs(delta[active]))
        accel_limit = acceleration / max(np.abs(delta))
        peak = min(rate_limit, sqrt(accel_limit))
        ramp = peak / accel_limit
        cruise = max(0., 1/peak-ramp)
        duration = 2*ramp + cruise
        stretch = max(1., minimum/duration)
        ramp_distance = peak*ramp/2
        knots = [(0., 0., 0.), (ramp, ramp_distance, peak)]
        if cruise > 1e-8:
            knots.append((ramp+cruise, 1-ramp_distance, peak))
        knots.append((duration, 1., 0.))

        # Gazebo's JointTrajectoryController uses cubic Hermite interpolation
        # with position+velocity samples. These knots reproduce a quadratic ramp,
        # optionally a constant-speed section, then a quadratic braking ramp.
        command = JointTrajectory(joint_names=list(ARM))
        for stamp, fraction, rate in knots:
            command.points.append(JointTrajectoryPoint(
                positions=(start+delta*fraction).tolist(), velocities=(delta*rate/stretch).tolist(),
                time_from_start=Duration(seconds=stamp*stretch).to_msg()))
        return command, duration*stretch


class RouteServer(PickServer):
    accepts = staticmethod(routed_goal)

    def execute_goal(self, goal, feedback):
        return self.trial.place_goal(goal, feedback)


class RouteTrial(Trial):
    arm_adapter = RouteArm

    def __init__(self, node, *, native=False):
        super().__init__(node, native=native)
        self.calls[GetModelList] = node.create_client(GetModelList, '/get_model_list',
                                                       callback_group=ReentrantCallbackGroup())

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
        for body in pieces:
            match = PIECE.fullmatch(body)
            if not match:
                continue
            centre = self.pos(body) - [0, 0, TABLE]
            if np.linalg.norm(centre-src) <= BENCH['pick_tolerance_m']:
                candidates.append((body, match[1]))
            if np.linalg.norm(centre[:2]-dst[:2]) < T['pocket_diameter_m']/2:
                raise PickFailure('JIG_GRASP_FAIL', 'Destination occupied')
        if len(candidates) != 1 or candidates[0][1] != goal.part_type:
            raise PickFailure('JIG_GRASP_FAIL', 'Expected one matching part at the stop')
        if goal.target_slot != 'NG_ZONE':
            self.verify_grid(goal.target_slot)
        part = candidates[0][0]
        self.record('route', part=part, part_type=goal.part_type,
                    slot=goal.target_slot, idx=goal.pocket_idx, verdict=goal.verdict)
        self.move_part(goal.pocket_idx, xyz, part, height, dst, feedback, [part])
        # Gazebo ground truth, sampled again after the arm has completed retraction.
        actual = self.pos(part) - [0, 0, TABLE]
        err = float(np.linalg.norm(actual-dst)*1000)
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
