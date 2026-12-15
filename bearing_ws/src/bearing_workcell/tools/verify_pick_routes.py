"""Drive a stopped-belt Gazebo PickPlace fixture as a test client. Does not call real robots."""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET
from threading import Condition
from time import monotonic

from action_msgs.msg import GoalStatus
from bearing_interfaces.action import PickPlace
import cv2
from gazebo_msgs.srv import SpawnEntity
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory

from bearing_workcell.evidence import dev_path, dump, metadata, read_records
from bearing_workcell.geometry import add_bearing, shape
from bearing_workcell.hil import spinning
from bearing_workcell.pick_action import ENDPOINT, record_pick, send_pick, wait
from bearing_workcell.route_action import PARTS, RouteServer, RouteTrial, destination, part_height
from bearing_workcell.settings import ARM, BENCH, CFG, OFFSETS, STATES, TRAJECTORY, local_only, timeout
from bearing_workcell.route_action import check_reject
from bearing_workcell.trial import TABLE, check_fit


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


def watch_arm(trial):
    node = trial.node
    samples, commands = [], []
    lock = Condition()
    tolerance = BENCH['joint_tolerance_rad']
    poll = BENCH['poll_ms']/1000

    def on_state(msg):
        try:
            angles = np.array([msg.position[msg.name.index(j)] for j in ARM])
        except (ValueError, IndexError):
            return
        if not np.isfinite(angles).all():
            return
        with lock:
            samples.append((monotonic(), angles))
            lock.notify_all()

    def on_command(msg):
        with lock:
            commands.append((monotonic(), msg))
            lock.notify_all()

    def is_hold(stamp, msg):
        # A short move with a zero final velocity is still a move. A stop
        # must request a position already observed before dispatch. A later
        # arrival at the commanded target cannot prove that it was a hold.
        if len(msg.points) != 1 or tuple(msg.joint_names) != ARM:
            return False
        point = msg.points[0]
        duration = point.time_from_start.sec+point.time_from_start.nanosec/1e9
        return (0 < duration <= poll+1e-6 and len(point.positions) == len(ARM)
                and tuple(point.velocities) == (0.,)*len(ARM)
                and any(0 <= stamp-t <= poll and np.max(np.abs(q-point.positions)) <= tolerance
                        for t, q in samples))

    node.create_subscription(JointState, STATES, on_state, 10)
    node.create_subscription(JointTrajectory, TRAJECTORY, on_command, 10)
    return samples, commands, lock, is_hold


def check_stop(trial, meshes, mode, stage='approach'):
    node = trial.node
    samples, commands, lock, is_hold = watch_arm(trial)
    phases = []
    tolerance = BENCH['joint_tolerance_rad']

    def on_feedback(msg):
        with lock:
            phases.append(msg.feedback.phase)
            lock.notify_all()

    stop = node.create_publisher(Bool, '/cell/emergency_stop',
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = ActionClient(node, PickPlace, ENDPOINT, callback_group=ReentrantCallbackGroup())
    if not client.wait_for_server(timeout_sec=timeout('inspect_service')):
        raise TimeoutError('No local action server')
    go = make_goal('608ZZ', 'SLOT_B', 4, 'OK')
    if mode == 'unreachable':
        go.pick_x_m += 1.
    else:
        spawn_part(trial, go.part_type, 100 if mode == 'cancel' else 101, meshes)
    with lock:
        # The guarded fixture has one trajectory controller plus this observer.
        if not lock.wait_for(lambda: len(samples) >= 3 and trial.arm.publisher.get_subscription_count() >= 2,
                             timeout('inspect_service')):
            raise RuntimeError('Cannot independently observe arm state')
        before = samples[-1][1].copy()
        commands.clear()
    if mode == 'estop' and not stop.get_subscription_count():
        raise RuntimeError('E-stop subscriber absent')
    start = monotonic()
    handle = wait(client.send_goal_async(go, feedback_callback=on_feedback),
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
            motion_commands = sum(not is_hold(t, msg) for t, msg in commands if t >= start)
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

    # Fixed-tray SLOT_B[4] issues approach, descent, close, lift, turn, lower.
    # MOVE_PLACE covers both carrying strokes. Use measured travel along the
    # selected joint, not a delay or just receipt of the trajectory.
    ordinal = {'approach': 1, 'turn': 5, 'lower': 6}[stage]
    expected = ['APPROACH_PICK'] if stage == 'approach' else ['APPROACH_PICK', 'GRASP', 'MOVE_PLACE']
    trigger = {}

    def reached():
        if outcome.done() or len(commands) > ordinal or len(phases) > len(expected):
            return True  # Missed the stage. Fail without waiting for another motion.
        if len(commands) != ordinal or phases != expected:
            return False
        stamp, msg = commands[-1]
        ts, q = samples[-1]
        if ts <= stamp or tuple(msg.joint_names) != ARM or len(msg.points) < 2:
            return False
        origin = np.array(msg.points[0].positions)
        delta = np.array(msg.points[-1].positions) - origin
        axis = (int(np.argmax(abs(delta))) if stage == 'approach'
                else ARM.index('shoulder_pan' if stage == 'turn' else 'wrist_flex'))
        if abs(delta[axis]) <= .01 or (stage != 'approach' and
                abs(q[-1]-BENCH['handoff']['hold_rad']) > tolerance):
            return False
        travelled = q[axis]-origin[axis]
        fraction = travelled/delta[axis]
        if not (.05 <= fraction <= .25 and abs(travelled) > .01):
            return False
        trigger.update(command=ordinal, joint=ARM[axis], fraction=float(fraction),
                       delta_rad=float(travelled), joints_rad=q.tolist(),
                       command_start_rad=origin.tolist(), command_target_rad=list(msg.points[-1].positions))
        return True

    with lock:
        lock.wait_for(reached, max(0., start+timeout('pick_place_action')-monotonic()))
        issued = monotonic()
    if not trigger:
        trial.arm.interrupt()
        raise RuntimeError(f'Could not establish {stage} motion before interruption')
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
        after = [(t, msg) for t, msg in commands if t >= issued]
        holds_ms = [(t-issued)*1000 for t, msg in after if is_hold(t, msg)]
        extra_moves = len(after)-len(holds_ms)
    telemetry = read_records(trial.trace, 'telemetry')
    requests = [e['service'] for e in telemetry if e['phase'] == 'joint_request']
    expected_requests = [] if stage == 'approach' else ['Attach']
    completed = sum(e['phase'] == 'joint_complete' for e in telemetry)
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
             and wrapped.result.fail_code == 'JIG_GRASP_FAIL' and phases == expected
             and extra_moves == 0 and requests == expected_requests and completed == len(expected_requests))
    report = dict(passed=bool(valid), mode=mode, status=wrapped.status, fail_code=wrapped.result.fail_code,
                  interrupt_stage=stage, trigger=trigger, joint_requests=requests,
                  motion_commands_after_interrupt=extra_moves, joint_completions=completed,
                  feedback=phases, zero_velocity_hold_ms=holds_ms, first_stable_ms=stable_ms,
                  position_tolerance_rad=BENCH['joint_tolerance_rad'], observation_complete=observation_complete,
                  max_sample_gap_ms=None if max_gap is None else max_gap*1000,
                  samples=[[t*1000, v.tolist()] for t, v in measured])
    dump(trial.trace/(mode+'.json'), report)
    client.destroy()
    if not valid:
        raise RuntimeError(f'{mode} {stage}: status {wrapped.status}, hold {holds_ms}, stable {stable_ms} ms, '
                           f'gap {max_gap}s, extra motion {extra_moves}, joints {requests}')
    print(mode, 'zero velocity hold / stable joints (ms)', holds_ms[0], stable_ms, flush=True)


def require_clear_view(angles):
    from check_route_park import frustum
    if not frustum(angles)['passed']:
        raise RuntimeError('Wrist, gripper or work area failed simulated visibility checks')


def park_options(parser):
    park = parser.add_mutually_exclusive_group()
    park.add_argument('--compact-park', action='store_true', help='Use the original compact return pose')
    park.add_argument('--clear-park', action='store_true', help='Check wrist and jaw clearance on every return')


def park_frame(trial, name, previous_stamp=0):
    """Observe a fresh image after the motion is over, outside the action clock."""
    from check_route_park import check_park_frame, frustum
    trial.require_retracted()
    bgr, info = trial.camera.read(fresh=True)
    trial.require_retracted()
    joints = list(trial.arm.position)
    camera = metadata(info)
    check_park_frame(bgr, camera, previous_stamp)
    projection = frustum(joints)
    if trial.view_check is not None and not projection['passed']:
        raise RuntimeError('Park image recorded outside the verified clear pose')
    frame = dev_path(trial.trace/(name+'.png'))
    if frame.exists() or not cv2.imwrite(str(frame), bgr):
        raise OSError('Cannot save park frame')
    dump(frame.with_suffix('.json'), dict(camera=camera, joints_rad=joints,
         projection=projection), exclusive=True)
    return camera['stamp_ns']


def check_retained(trial, expected):
    """Keep the original world error metric, also verify current physical support."""
    errors, rejects, grids = {}, [], {}
    diameter = max(spec[1] for spec in BENCH['bearings'].values())
    for body, (goal, target) in expected.items():
        world = trial.pos(body)
        errors[body] = float(np.linalg.norm(world-target)*1000)
        if goal is None:  # The refused fourth reject must remain on the belt.
            continue
        slot = goal.target_slot
        if slot == 'NG_ZONE':
            check_reject(world - [0., 0., TABLE], goal.part_type)
            if any(np.linalg.norm(world[:2]-other[:2]) <= diameter for other in rejects):
                raise RuntimeError('Retained rejects no longer separated')
            rejects.append(world)
        else:
            if slot not in grids:
                grids[slot] = trial.verify_grid(slot)
            origin, rotation = grids[slot]
            pocket = destination(goal) - OFFSETS[slot.lower()+'_origin']
            delta = rotation.T @ (world-origin) - pocket
            # Keep action-specific PocketFit event counts independent of this audit.
            check_fit(lambda _, body=body, **fields: trial.record('RetainedFit', body=body, **fields),
                      goal.part_type, goal.pocket_idx, delta, releasing=False)
    limit = BENCH['handoff']['part_tolerance_m']*1000
    if any(not np.isfinite(v) or v > limit for v in errors.values()):
        raise RuntimeError(f'Previously placed piece displaced {errors}')
    return errors


def probe_full_plate(trial, goal):
    """Observe both the independent command channel and actual joint travel."""
    samples, commands, lock, is_hold = watch_arm(trial)
    with lock:
        if not lock.wait_for(lambda: len(samples) >= 3 and trial.arm.publisher.get_subscription_count() >= 2,
                             timeout('inspect_service')):
            raise RuntimeError('Cannot independently observe full-plate refusal')
        del samples[:-1]
        commands.clear()
    result = send_pick(trial.node, goal, trial.arm.interrupt)
    until = monotonic() + .1
    with lock:
        complete = lock.wait_for(lambda: samples[-1][0] >= until, timeout('modbus_io'))
        gap = max(np.diff([t for t, _ in samples]), default=None)
        travel = max(float(np.max(np.abs(q-samples[0][1]))) for _, q in samples)
        moves = sum(not is_hold(t, msg) for t, msg in commands)
        trial.record('FullPlateObservation', observation_complete=complete, motion_commands=moves,
                     holds=len(commands)-moves, max_joint_delta_rad=travel,
                     max_sample_gap_ms=None if gap is None else float(gap*1000))
    if not complete or gap is None or gap > .05 or moves or travel > BENCH['joint_tolerance_rad']:
        raise RuntimeError('Motion or incomplete observation during full-plate refusal')
    return result


def check_routes(trial, meshes, *, park_stamp=None):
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
        if park_stamp is not None:
            park_stamp = park_frame(trial, f'park-{serial:02d}', park_stamp)
        expected[body] = goal, destination(goal) + [0, 0, TABLE]
        errors = check_retained(trial, expected)
        rows.append(dict(trial=serial+1, part=part, slot=slot, pocket=index, result=result, retention_mm=errors))
        dump(trial.trace/'routes.json', rows)


def check_rejects(trial, meshes):
    """Leave three rejects on the plate. A fourth goal must fail before motion."""
    expected, rows = {}, []
    for serial, part in enumerate(('608ZZ', '608ZZ', '607ZZ', '608ZZ')):
        body = spawn_part(trial, part, serial, meshes)
        goal = make_goal(part, 'NG_ZONE', -1, 'OK' if serial == 2 else 'NG')
        if serial < 3:
            result = send_pick(trial.node, goal, trial.arm.interrupt)
            record_pick(trial, result)
            # Check the prescribed order independently of the selected waypoint.
            edge = BENCH['ng_plate_m'][1]/2 - BENCH['bearings']['608ZZ'][1]/2
            offset = (0, 1, -1)[serial] * (edge-BENCH['handoff']['part_tolerance_m'])
            expected[body] = goal, destination(goal) + [0., offset, TABLE]
        else:
            result = probe_full_plate(trial, goal)
            trial.record('FullPlateCheck', **result)
            if (result['success'] or result['fail_code'] != 'JIG_GRASP_FAIL' or result['feedback']
                    or result['status'] != GoalStatus.STATUS_ABORTED):
                raise RuntimeError('Expected a pre-motion rejection on a full plate')
            x, y, z = OFFSETS['conveyor_pick_zone']
            expected[body] = None, np.array([x, y, TABLE+z+part_height(part)/2])
        errors = check_retained(trial, expected)
        rows.append(dict(part=part, result=result, retention_mm=errors))
        dump(trial.trace/'rejects.json', rows)
    print('PASS: three retained rejects, fourth blocked before motion', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--motion', choices=['routes', 'rejects', 'cancel', 'estop', 'unreachable'], default='routes')
    parser.add_argument('--interrupt-stage', choices=['approach', 'turn', 'lower'],
                        help='Interrupt the observed approach (default), carrying turn or pocket descent')
    park_options(parser)
    parser.add_argument('--park-frames', action='store_true',
                        help='Save native PNGs at rest. Launch with native_inspection:=true.')
    args = parser.parse_args()
    if args.park_frames and args.motion != 'routes':
        parser.error('--park-frames requires a route run')
    if args.interrupt_stage and args.motion not in ('cancel', 'estop'):
        parser.error('--interrupt-stage requires --motion cancel or estop')
    local_only()
    if CFG['system']['mode'] != 'sim' or not Path('bearing_ws/src/bearing_workcell').is_dir():
        raise RuntimeError('Use the independent Gazebo simulation root')
    rclpy.init()
    node = rclpy.create_node('part_a_route_verification')
    trial = RouteTrial(node, native=args.park_frames)
    server = None
    trial.calls[SpawnEntity] = node.create_client(SpawnEntity, '/spawn_entity', callback_group=ReentrantCallbackGroup())
    try:
        with spinning(node, multi=True), TemporaryDirectory(prefix='ut-route-mesh-') as temporary:
            meshes = Path(temporary)
            trial.guard()
            initial_stamp = park_frame(trial, 'park-initial') if args.park_frames else None
            if args.clear_park:
                trial.prepare_compact_park(view_check=require_clear_view)
            elif args.compact_park:
                trial.prepare_compact_park()
            elif not np.allclose(trial.arm.position, BENCH['park_rad'], atol=BENCH['joint_tolerance_rad']):
                trial.arm.move(BENCH['park_rad'])
            server = RouteServer(trial)
            if args.motion == 'routes':
                check_routes(trial, meshes, park_stamp=initial_stamp)
            elif args.motion == 'rejects':
                check_rejects(trial, meshes)
            else:
                check_stop(trial, meshes, args.motion, args.interrupt_stage or 'approach')
    except Exception as exc:
        trial.record('failed', reason=str(exc))
        raise
    finally:
        # Stop the executor before destroying the action server's waitable.
        if server is not None:
            server.server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
