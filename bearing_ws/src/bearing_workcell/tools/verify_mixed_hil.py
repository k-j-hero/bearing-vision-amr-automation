"""Part A only. USB Jetson inspection and actions, Gazebo belt and fixed 32 mm trays."""
import argparse
import json
from math import isfinite
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from bearing_interfaces.action import PickPlace
from gazebo_msgs.srv import DeleteEntity, GetModelList, SpawnEntity
import numpy as np
from pymodbus.client import ModbusTcpClient
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup

from bearing_workcell.check import feed
from bearing_workcell.evidence import dump
from bearing_workcell.hil import spinning
from bearing_workcell.hil_action import JetsonActions, stopped_belt_goal
from bearing_workcell.hil_plan import JetsonPlanner
from bearing_workcell.route_action import PIECE, RouteTrial, destination
from bearing_workcell.settings import BENCH, CFG, LOCAL, PORT, local_only, timeout
from bearing_workcell.trial import TABLE
from bearing_workcell.vision_score import disposition
from verify_pick_routes import spawn_part


ORDERS = ('608ZZ', '606ZZ', '607ZZ', 'DUMMY_608')


def order_inputs(batch, *, interleaved_ng=False):
    """Known test inputs for an external mock master, independent of the image classifier."""
    target = ORDERS[batch % len(ORDERS)]
    slot = 'SLOT_A' if batch % 2 == 0 else 'SLOT_B'
    if interleaved_ng:
        # Two marked rejects in succession, then a wrong-size OK between good parts.
        for _ in range(2):
            yield target, slot, -1, '608ZZ', True
    else:
        # Preserve the original seven-feed sequence for comparison with archived trials.
        marked = batch % 2 == 0
        yield target, slot, -1, '608ZZ' if marked else '607ZZ', marked
    for pocket in range(CFG['system']['tray_capacity']):
        if interleaved_ng and pocket == 1:
            yield target, slot, -1, '607ZZ' if target == '608ZZ' else '608ZZ', False
        yield target, slot, pocket, target, False


def goal_for(response, target, slot, pocket):
    """Route only measured responses. Never substitute a nominal pick coordinate."""
    if (target not in ORDERS or slot not in ('SLOT_A', 'SLOT_B')
            or not 0 <= pocket < CFG['system']['tray_capacity']):
        raise ValueError('Invalid simulated order')
    observed = (response['part_type'], response['verdict'], response['fail_code'])
    route = disposition(observed, target)
    if route == 'HOLD':
        raise RuntimeError(f'Inspection held before motion: {observed}')
    if route in ('WRONG_SIZE', 'DEFECT'):
        slot, pocket = 'NG_ZONE', -1
    goal = PickPlace.Goal(part_type=response['part_type'], verdict=response['verdict'],
                          target_slot=slot, pocket_idx=pocket, pick_mode='DETERMINISTIC',
                          pick_x_m=response['pick_x_m'], pick_y_m=response['pick_y_m'],
                          pick_z_m=response['pick_z_m'])
    if not stopped_belt_goal(goal):
        raise ValueError('Measured goal is outside the stopped-belt fixture')
    return goal


def inspect_stop(trial, serial):
    trial.capture('empty' if serial < 0 else f'inspect-{serial}')
    output = subprocess.check_output(
        [sys.executable, '-m', 'bearing_workcell.probe', '--json', '--return-failures'],
        timeout=2 * timeout('inspect_service'))
    response = json.loads(output)
    trial.record('Jetson', idx=serial, response=response)
    print('Inspect', serial, response, flush=True)
    return response


def retention_mm(trial, expected):
    offsets = {name: float(np.linalg.norm(trial.pos(name)-xyz)*1000)
               for name, xyz in expected.items()}
    limit_mm = BENCH['handoff']['part_tolerance_m']*1000
    if any(not isfinite(e) or e > limit_mm for e in offsets.values()):
        raise RuntimeError(f'Previously placed part moved: {offsets}')
    return offsets


def clear_fixture(trial, names, *, retain=None):
    """Simulate an external unload only after confirming every seated part."""
    trial.require_retracted()
    retain = retain or {}
    if set(names).intersection(retain):
        raise ValueError('Refusing to unload a retained part')
    if not all(PIECE.fullmatch(name) for name in names):
        raise ValueError('Refusing to unload a non-test model')
    for name in names:
        trial.check_joint_allowed()
        trial.call(DeleteEntity, DeleteEntity.Request(name=name))
    present = trial.call(GetModelList, GetModelList.Request()).model_names
    if set(names).intersection(present):
        raise RuntimeError('Simulated unload has not completed')
    if not set(retain).issubset(present):
        raise RuntimeError('Missing seated part after simulated unload')
    trial.record('fixture_unload', removed=list(names), retained_mm=retention_mm(trial, retain))


def batch_trial(trial, belt, actions, meshes, report, batch):
    loaded = {}
    inputs = order_inputs(batch, interleaved_ng=report.get('interleaved_ng', False))
    for target, slot, pocket, part, marked in inputs:
        serial = len(report['cycles'])
        trial.record('feed', idx=serial, batch=batch, part=part, target=target, marked=marked)
        trial.check_joint_allowed()
        body = spawn_part(trial, part, serial, meshes, staged=True, marked=marked)
        elapsed = feed(belt, guard=trial.check_joint_allowed)
        if elapsed is None:
            raise RuntimeError('Unexpected existing feed in a fresh mixed trial')
        feed_ms = round(1000 * elapsed)
        trial.record('DONE', idx=serial, step_ms=feed_ms)
        trial.check_joint_allowed()
        response = inspect_stop(trial, serial)
        goal = goal_for(response, target, slot, len(loaded))
        # Ground truth is a test oracle only. Abort instead of picking a misclassified part.
        expected = (part, 'NG' if marked else 'OK', 'NG_ZONE' if pocket == -1 else slot, pocket)
        if (goal.part_type, goal.verdict, goal.target_slot, goal.pocket_idx) != expected:
            raise RuntimeError(f'Unexpected classification or route for {body}: {goal}')
        trial.check_joint_allowed()
        action = actions.pick_goal(goal)
        trial.require_retracted()
        trial.capture(f'seated-{serial}')
        xyz = destination(goal) + [0., 0., TABLE]
        offsets = retention_mm(trial, {**loaded, body: xyz})
        report['cycles'].append(dict(serial=serial, batch=batch, part=part, target=target,
                                     marked=marked, response=response, slot=goal.target_slot,
                                     pocket=goal.pocket_idx, feed_ms=feed_ms, action=action,
                                     retention_mm=offsets))
        dump(trial.trace/'mixed.json', report)
        if goal.target_slot == 'NG_ZONE':
            clear_fixture(trial, [body], retain=loaded)
        else:
            loaded[body] = xyz
    if len(loaded) != CFG['system']['tray_capacity']:
        raise RuntimeError('Incomplete simulated tray')
    trial.record('fixture_full', batch=batch, slot=slot, parts=list(loaded))
    print('Full tray', batch+1, slot, target, flush=True)
    if batch+1 < report['batches']:
        clear_fixture(trial, loaded)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--jetson-plan-socket', type=Path, required=True)
    parser.add_argument('--batches', type=int, default=5)
    parser.add_argument('--interleaved-ng', action='store_true',
                        help='Test consecutive marked rejects and one wrong-size part after pocket 0')
    parser.add_argument('--ros-master', action='store_true',
                        help='Exercise standard ROS goal admission without SSH pre-registration')
    args = parser.parse_args()
    local_only()
    if args.batches < 1 or CFG['system']['mode'] != 'sim' or not Path('bearing_ws/src/bearing_workcell').is_dir():
        parser.error('Use the project root and simulated workcell, with a positive batch count')
    rclpy.init()
    node = rclpy.create_node('part_a_mixed_test_client')
    trial = RouteTrial(node, native=True)
    for msg, topic in ((SpawnEntity, '/spawn_entity'), (DeleteEntity, '/delete_entity')):
        trial.calls[msg] = node.create_client(msg, topic, callback_group=ReentrantCallbackGroup())
    report = dict(batches=args.batches, interleaved_ng=args.interleaved_ng,
                  ros_master=args.ros_master, passed=False, cycles=[])
    belt = ModbusTcpClient(LOCAL, port=PORT, timeout=timeout('modbus_io'), retries=0)
    try:
        with spinning(node, multi=True), TemporaryDirectory(prefix='mixed-belt-') as meshes:
            trial.guard()
            names = trial.call(GetModelList, GetModelList.Request()).model_names
            if any(PIECE.fullmatch(name) for name in names):
                raise RuntimeError('Start with an empty mixed-route world')
            if not belt.connect():
                raise TimeoutError('COM_TIMEOUT')
            empty = inspect_stop(trial, -1)
            if (empty['part_type'], empty['verdict'], empty['fail_code']) != ('UNKNOWN', 'NONE', 'NONE'):
                raise RuntimeError('Empty belt check failed')
            with JetsonPlanner(args.jetson_plan_socket) as trial.planner, \
                    JetsonActions(trial, routes=True, ros_master=args.ros_master) as actions:
                for batch in range(args.batches):
                    batch_trial(trial, belt, actions, Path(meshes), report, batch)
            trial.record('PASS')
            report['passed'] = True
            print('PASS', len(report['cycles']), 'picks,', args.batches, 'simulated tray loads')
    except BaseException as error:
        if trial.guarded:
            trial.arm.interrupt()
        trial.record('failed', during=trial.stage, reason=str(error))
        report['reason'] = str(error)
        raise
    finally:
        belt.close()
        node.destroy_node()
        rclpy.try_shutdown()
        dump(trial.trace/'mixed.json', report)


if __name__ == '__main__':
    main()
