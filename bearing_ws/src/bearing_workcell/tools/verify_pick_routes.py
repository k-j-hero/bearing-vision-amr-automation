"""Drive a stopped-belt Gazebo PickPlace fixture as a test client. Does not call real robots."""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET
from threading import Condition
from time import monotonic

from action_msgs.msg import GoalStatus
from bearing_interfaces.action import PickPlace
from gazebo_msgs.srv import SpawnEntity
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory

from bearing_workcell.evidence import dump
from bearing_workcell.geometry import add_bearing, shape
from bearing_workcell.hil import spinning
from bearing_workcell.pick_action import ENDPOINT, record_pick, send_pick, wait
from bearing_workcell.route_action import PARTS, RouteServer, RouteTrial, destination, part_height
from bearing_workcell.settings import ARM, BENCH, CFG, OFFSETS, STATES, TRAJECTORY, local_only, timeout
from bearing_workcell.trial import TABLE


def make_goal(part, slot, idx, verdict):
    x, y, z = OFFSETS['conveyor_pick_zone']
    return PickPlace.Goal(part_type=part, verdict=verdict, target_slot=slot, pocket_idx=idx,
                          pick_x_m=x, pick_y_m=y, pick_z_m=z+part_height(part),
                          pick_mode='DETERMINISTIC')


def spawn_part(trial, part, serial, meshes, *, staged=False, marked=False):
    name = f'ut_{part}_{serial}'
    xml = ET.fromstring('<sdf version="1.6"><world name="default"/></sdf>')
    x, y, z = OFFSETS['conveyor_pick_zone']
    if staged:
        # Supply a single loose part on the worktable before the next Modbus request.
        x, y, z = -0.10, -0.26, 0.
    centre = (x, y, TABLE+z+part_height(part)/2)
    add_bearing(xml, part, meshes, name, centre)
    model = xml.find('world/model')
    if marked:
        # A visible stripe on the shield moves with the simulated bearing.
        # The inspection service only receives sensor pixels, never this label.
        diameter = BENCH['bearings'][part][1]
        shape(model.find('link'), 'surface_mark', (diameter*.33, 0., part_height(part)/2),
              (0.0016, diameter*.46, 0.0001), '0.91 0.91 0.91', solid=False)
    sdf = ET.Element('sdf', version='1.6')
    sdf.append(model)
    model.find('pose').text = '0 0 0 0 0 0'
    req = SpawnEntity.Request(name=name, xml=ET.tostring(sdf, encoding='unicode'))
    position = req.initial_pose.position
    position.x, position.y, position.z = centre
    req.initial_pose.orientation.w = 1.
    trial.call(SpawnEntity,req)
    if np.linalg.norm(trial.pos(name)-centre) > .001:
        raise RuntimeError('Part did not spawn at requested height')
    return name


def check_stop(trial, meshes, mode):
    node = trial.node
    samples, commands = [], []
    lock = Condition()

    def on_state(msg):
        try:
            angles = np.array([msg.position[msg.name.index(j)] for j in ARM])
        except (ValueError, IndexError):
            return
        with lock:
            samples.append((monotonic(), angles))
            lock.notify_all()

    def on_command(msg):
        if not msg.points or list(msg.joint_names) != list(ARM):
            return
        point = msg.points[-1]
        with lock:
            commands.append((monotonic(), tuple(point.velocities),
                             point.time_from_start.sec+point.time_from_start.nanosec/1e9))
            lock.notify_all()

    node.create_subscription(JointState, STATES, on_state, 10)
    node.create_subscription(JointTrajectory, TRAJECTORY, on_command, 10)
    stop = node.create_publisher(Bool, '/cell/emergency_stop',
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = ActionClient(node, PickPlace, ENDPOINT, callback_group=ReentrantCallbackGroup())
    if not client.wait_for_server(timeout_sec=timeout('inspect_service')):
        raise TimeoutError('No local action server')
    phases = []
    go = make_goal('608ZZ', 'SLOT_B', 4, 'OK')
    if mode == 'unreachable':
        go.pick_x_m += 1.
    else:
        spawn_part(trial, go.part_type, 100 if mode == 'cancel' else 101, meshes)
    with lock:
        if not lock.wait_for(lambda: len(samples) >= 3, timeout('inspect_service')):
            raise RuntimeError('Cannot independently observe arm state')
        before = samples[-1][1].copy()
    if mode == 'estop' and not stop.get_subscription_count():
        raise RuntimeError('E-stop subscriber absent')
    start = monotonic()
    handle = wait(client.send_goal_async(go, feedback_callback=lambda msg: phases.append(msg.feedback.phase)),
                  start+timeout('inspect_service'))
    if not handle.accepted:
        raise RuntimeError('Expected a terminal action result for valid envelope')
    outcome = handle.get_result_async()
    if mode == 'unreachable':
        wrapped = wait(outcome, start+timeout('inspect_service'))
        # Accept a fail-safe hold on failure, but reject any movement command.
        with lock:
            deltas = [np.max(np.abs(before-angles)) for stamp, angles in samples if stamp >= start]
            travelled = max(deltas, default=0.)
            motion_commands = sum(duration > BENCH['poll_ms']/1000+1e-6
                                  for stamp, _, duration in commands if stamp >= start)
        valid = (wrapped.status == GoalStatus.STATUS_ABORTED and not wrapped.result.success
                 and wrapped.result.fail_code == 'JIG_GRASP_FAIL' and not phases
                 and motion_commands == 0 and travelled <= BENCH['joint_tolerance_rad'])
        dump(trial.trace/'unreachable.json',
             dict(passed=bool(valid), status=wrapped.status, fail_code=wrapped.result.fail_code,
                  feedback=phases, trajectory_commands=motion_commands, max_joint_delta_rad=float(travelled)))
        client.destroy()
        if not valid:
            raise RuntimeError('Unreachable goal moved or reported the wrong failure')
        return

    with lock:
        moving = lock.wait_for(lambda: np.max(np.abs(samples[-1][1]-before)) > .01, timeout('inspect_service'))
    if not moving:
        raise RuntimeError('Could not establish motion before interruption')
    issued = monotonic()
    if mode == 'cancel':
        expected_status = GoalStatus.STATUS_CANCELED
        canceled = wait(handle.cancel_goal_async(), issued+timeout('modbus_io'))
        if not canceled.goals_canceling:
            raise RuntimeError('Cancel rejected')
    else:
        expected_status = GoalStatus.STATUS_ABORTED
        stop.publish(Bool(data=True))
    wrapped = wait(outcome, issued+timeout('inspect_service'))
    with lock:
        observation_complete = lock.wait_for(lambda: samples[-1][0] >= issued+.35, timeout('modbus_io'))
        measured = [(stamp-issued, position) for stamp, position in samples if stamp >= issued]
        holds_ms = [(stamp-issued)*1000 for stamp, velocity, duration in commands if stamp >= issued
                    and 0 < duration <= BENCH['poll_ms']/1000+1e-6
                    and len(velocity) == len(ARM) and all(speed == 0 for speed in velocity)]
    # Require at least 100 ms of continuing stability and no gap over 50 ms.
    stable_ms = None
    max_gap = max(np.diff([0.] + [stamp for stamp, _ in measured]), default=None)
    for index, (stamp, _) in enumerate(measured):
        tail = np.stack([angles for _, angles in measured[index:]])
        if measured[-1][0]-stamp >= .1 and np.max(np.ptp(tail, axis=0)) <= BENCH['joint_tolerance_rad']:
            stable_ms = stamp*1000
            break
    valid = (observation_complete and wrapped.status == expected_status and not wrapped.result.success
             and bool(holds_ms) and holds_ms[0] < 200 and stable_ms is not None and stable_ms < 200
             and max_gap is not None and max_gap <= .05
             and wrapped.result.fail_code == 'JIG_GRASP_FAIL' and bool(phases))
    report = dict(passed=bool(valid), mode=mode, status=wrapped.status, fail_code=wrapped.result.fail_code,
                  feedback=phases, zero_velocity_hold_ms=holds_ms, first_stable_ms=stable_ms,
                  position_tolerance_rad=BENCH['joint_tolerance_rad'], observation_complete=observation_complete,
                  max_sample_gap_ms=None if max_gap is None else max_gap*1000,
                  samples=[[t*1000, v.tolist()] for t, v in measured])
    dump(trial.trace/(mode+'.json'), report)
    client.destroy()
    if not valid:
        raise RuntimeError(f'{mode}: status {wrapped.status}, hold {holds_ms}, stable {stable_ms} ms, gap {max_gap}s')
    print(mode, 'zero velocity hold / stable joints (ms)', holds_ms[0], stable_ms, flush=True)


def check_routes(trial, meshes):
    rows = []
    expected = {}
    # Ten mixed consecutive requests, followed by the remaining reference pockets.
    slots = [('SLOT_A', 0), ('SLOT_B', 0), ('SLOT_A', 1), ('NG_ZONE', -1), ('SLOT_B', 1)]
    slots += [(slot, index) for index in range(2, 6) for slot in ('SLOT_A', 'SLOT_B')]
    for serial, (slot, index) in enumerate(slots):
        part = PARTS[serial % len(PARTS)]
        verdict = 'NG' if slot == 'NG_ZONE' else 'OK'
        body = spawn_part(trial, part, serial, meshes)
        goal = make_goal(part, slot, index, verdict)
        result = send_pick(trial.node, goal, trial.arm.interrupt)
        record_pick(trial, result)
        expected[body] = destination(goal) + [0, 0, TABLE]
        errors = {name: float(np.linalg.norm(trial.pos(name)-target)*1000)
                  for name, target in expected.items()}
        if max(errors.values()) > BENCH['handoff']['part_tolerance_m']*1000:
            raise RuntimeError(f'Previously placed piece displaced {errors}')
        rows.append(dict(trial=serial+1, part=part, slot=slot, pocket=index, result=result, retention_mm=errors))
        dump(trial.trace/'routes.json', rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--motion', choices=['routes', 'cancel', 'estop', 'unreachable'], default='routes')
    args = parser.parse_args()
    local_only()
    if CFG['system']['mode'] != 'sim' or not Path('bearing_ws/src/bearing_workcell').is_dir():
        raise RuntimeError('Use the independent Gazebo simulation root')
    rclpy.init()
    node = rclpy.create_node('part_a_route_verification')
    trial = RouteTrial(node)
    trial.calls[SpawnEntity] = node.create_client(SpawnEntity, '/spawn_entity', callback_group=ReentrantCallbackGroup())
    try:
        with spinning(node, multi=True), TemporaryDirectory(prefix='ut-route-mesh-') as temporary:
            meshes = Path(temporary)
            trial.guard()
            if not np.allclose(trial.arm.position, BENCH['park_rad'], atol=BENCH['joint_tolerance_rad']):
                trial.arm.move(BENCH['park_rad'])
            server = RouteServer(trial)
            try:
                if args.motion == 'routes':
                    check_routes(trial, meshes)
                else:
                    check_stop(trial, meshes, args.motion)
            finally:
                server.server.destroy()
    except Exception as exc:
        trial.record('failed', reason=str(exc))
        raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
