"""F-A16 development trial. Four consecutive blocks of ten fixed-stop Gazebo picks.

Use a fresh bench.launch.py with gui:=false hil:=true route_fixture:=true tray:=reference.
No belt, master, board, classifier or real arm participates. On failure save the trace,
stop the launch, inspect the last telemetry and frames, then start a new world and run
all 40 again. Never resume a failed sequence or remove a possibly attached bearing.
"""
import argparse
from contextlib import suppress
import json
from math import dist, isclose
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic
from uuid import uuid4

from gazebo_msgs.srv import DeleteEntity, GetModelList, SpawnEntity
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.signals import SignalHandlerOptions
from unique_identifier_msgs.msg import UUID as RosUUID

from bearing_workcell.evidence import dev_path, dump, read_records
from bearing_workcell.hil import spinning
from bearing_workcell.pick_action import PICK_PHASES, record_pick, send_pick
from bearing_workcell.route_action import PARTS, PIECE, RouteServer, RouteTrial, destination
from bearing_workcell.settings import BENCH, CFG, local_only, timeout
from bearing_workcell.trial import TABLE
from verify_mixed_hil import clear_fixture
from verify_pick_routes import make_goal, spawn_part


PLAN = tuple(part for part in PARTS for _ in range(10))
NODE = 'part_a_repeat_pick'
LIMIT_MM = BENCH['handoff']['part_tolerance_m'] * 1000


def require(valid, message):
    if not valid:
        raise RuntimeError(message)


def empty_stop(trial):
    trial.check_joint_allowed()
    pieces = [name for name in trial.call(GetModelList, GetModelList.Request()).model_names
              if PIECE.fullmatch(name) or name == 'bearing']
    require(not pieces, f'Use a fresh empty route fixture. Found {pieces}')


def check_motion(row, events):
    """Cross-check the action against Gazebo positions and measured joint feedback."""
    phases = [event['phase'] for event in events]
    require(phases == ['route', 'APPROACH_PICK', 'joint_request', 'joint_complete',
                       'GRASP', 'MOVE_PLACE', 'joint_request', 'joint_complete', 'RELEASE',
                       'RETRACT_CLEAR', 'route_verified', 'PickPlace'], 'Incomplete motion trace')
    route, grasp, clear, verified, action = events[0], events[4], events[9], events[10], events[11]
    require(route['part'] == verified['part'] == row['body'] and route['part_type'] == row['part']
            and (route['slot'], route['idx'], route['verdict']) == ('SLOT_A', 0, 'OK'),
            'Incorrect reference target or model')
    require([events[i]['service'] for i in (2, 6)] == ['Attach', 'Detach']
            and all(events[i]['joint'] == 'pick_joint' for i in (2, 3, 6, 7)), 'Incorrect joint sequence')
    require(action['success'] is True and action['status'] == 4 and action['fail_code'] == 'NONE'
            and action['goal_uuid'] == row['goal_uuid'] and action['idx'] == 0
            and tuple(action['feedback']) == PICK_PHASES
            and 0 < action['step_ms'] <= CFG['timeouts_ms']['pick_place_action'], 'Invalid action result')
    park = np.array(BENCH['park_rad'])
    tol = BENCH['joint_tolerance_rad']
    require(np.max(np.abs(grasp['joints_rad'] - park)) > tol and
            np.max(np.abs(clear['joints_rad'] - park)) <= tol, 'Missing arm motion or retraction')
    lift = (grasp['lifted_world_m'][2] - row['before_world_m'][2]) * 1000
    require(lift >= 8., 'Insufficient lift')  # Same lift check as Trial.move_part.
    target = destination(make_goal(row['part'], 'SLOT_A', 0, 'OK'))
    error = dist(verified['measured_m'], target) * 1000
    final = dist(row['after_world_m'], target + [0., 0., TABLE]) * 1000
    require(verified['source'] == 'gazebo_ground_truth'
            and isclose(error, action['place_err_mm'], abs_tol=1e-5)
            and error <= LIMIT_MM and final <= LIMIT_MM, 'Incorrect or displaced bearing')
    return dict(lift_mm=lift, place_err_mm=error, final_err_mm=final, step_ms=action['step_ms'])


def attempt(trial, meshes, row):
    empty_stop(trial)
    trial.require_retracted()
    serial, part = row['serial'], row['part']
    name = spawn_part(trial, part, serial, meshes)
    row['body'] = name
    trial.capture(f'before-{serial:02d}')
    row['before_world_m'] = trial.pos(name).tolist()
    goal = make_goal(part, 'SLOT_A', 0, 'OK')
    ticket = uuid4()
    row.update(goal_uuid=ticket.hex, first_event=trial.telemetry.index)
    trial.check_joint_allowed()
    result = send_pick(trial.node, goal, trial.arm.interrupt,
                       goal_uuid=RosUUID(uuid=list(ticket.bytes)), required_server=NODE)
    record_pick(trial, result)
    trial.require_retracted()
    trial.capture(f'after-{serial:02d}')
    trial.check_joint_allowed()
    require(monotonic() - trial.arm.received < timeout('modbus_io'), 'COM_TIMEOUT: stale joint state')
    row['after_world_m'] = trial.pos(name).tolist()
    events = read_records(trial.trace, 'telemetry')
    row.update(check_motion(row, events[row['first_event']:-1]))
    # Only unload this trial's own model, after confirming release, retraction and position.
    clear_fixture(trial, [name])
    trial.check_joint_allowed()
    row['complete'] = True


def audit(folder, report):
    rows = report['attempts']
    require(tuple(r['part'] for r in rows) == PLAN and all(r.get('complete') is True for r in rows),
            'Incomplete four-by-ten sequence')
    require(len({r['goal_uuid'] for r in rows}) == len(PLAN), 'Repeated action ID')
    events = read_records(folder, 'telemetry')
    cursor = 0
    for serial, row in enumerate(rows, 1):
        name = f"ut_{row['part']}_{serial}"
        require(row['serial'] == serial and row['body'] == name and row['first_event'] == cursor+1,
                'Out-of-order or missing bearing')
        block = events[cursor:cursor+15]
        require(len(block) == 15 and block[-1]['phase'] == 'fixture_unload'
                and block[-1]['removed'] == [name], 'Missing fixture cleanup')
        for evt, key in ((block[0], 'before'), (block[-2], 'after')):
            label = f'{key}-{serial:02d}'
            require(evt['phase'] == label and (folder/(label+'.png')).stat().st_size > 0,
                    'Missing diagnostic frame')
        values = check_motion(row, block[1:-2])
        require(all(row[k] == v for k, v in values.items()), 'Inconsistent motion metrics')
        cursor += len(block)
    require(len(events) == cursor, 'Unexpected activity in repeat trial')
    summary = {}
    for part in PARTS:
        group = [r for r in rows if r['part'] == part]
        summary[part] = dict(completed=len(group), min_lift_mm=min(r['lift_mm'] for r in group),
                             max_final_err_mm=max(r['final_err_mm'] for r in group),
                             max_step_ms=max(r['step_ms'] for r in group))
    return summary


def run(trial, meshes):
    report = dict(passed=False, source='gazebo_ground_truth', target='SLOT_A[0]',
                  dummy_proxy='608ZZ', attempts=[])
    path = trial.trace/'repeat.json'
    server = None
    dump(path, report, exclusive=True)
    try:
        trial.guard()
        services = dict(trial.node.get_service_names_and_types())
        require(not {'/cell/operator_cmd', '/mes/set_work_order'}.intersection(services),
                'Unexpected team controller')
        empty_stop(trial)
        if not np.allclose(trial.arm.position, BENCH['park_rad'], atol=BENCH['joint_tolerance_rad']):
            trial.arm.move(BENCH['park_rad'])
        server = RouteServer(trial)
        for serial, part in enumerate(PLAN, 1):
            row = dict(serial=serial, part=part, complete=False)
            report['attempts'].append(row)
            dump(path, report)
            attempt(trial, meshes, row)
            dump(path, report)
            print(f"{serial}/{len(PLAN)} {part} {row['final_err_mm']:.3f} mm", flush=True)
        empty_stop(trial)
        report['summary'] = audit(trial.trace, report)
        report['passed'] = True
        dump(path, report)
        print('PASS', report['summary'], flush=True)
    except BaseException as exc:
        if trial.guarded:
            with suppress(Exception):
                trial.arm.interrupt()
        report.update(passed=False, stage=trial.stage, reason=repr(exc))
        dump(path, report)
        with suppress(Exception):
            trial.record('failed', during=report['stage'], reason=repr(exc))
            if trial.guarded:
                trial.capture('failed')
        print('STOP. Preserve the trace and restart from a fresh world after review.', flush=True)
        raise
    finally:
        if server is not None:
            # During Ctrl+C an execute callback can still be unwinding a joint service.
            # Leave node cleanup to the executor if the callback still holds the lock.
            if server.busy.acquire(timeout=timeout('inspect_service')):
                try:
                    server.server.destroy()
                finally:
                    server.busy.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--audit', type=Path, help='Recheck an existing logs/dev trial without starting ROS')
    args = parser.parse_args()
    if args.audit:
        folder = dev_path(args.audit)
        report = json.loads((folder/'repeat.json').read_text())
        require(report['passed'] is True, 'This run did not pass')
        summary = audit(folder, report)
        require(summary == report['summary'], 'Incorrect summary')
        print('PASS', summary)
        return
    local_only()
    require(CFG['system']['mode'] == 'sim' and CFG['system']['exp_tag'] == 'dev_test'
            and os.getenv('RMW_IMPLEMENTATION') == 'rmw_cyclonedds_cpp' and not os.getenv('CYCLONEDDS_URI')
            and Path('bearing_ws/src/bearing_workcell').is_dir(), 'Use the local sim/dev_test workspace')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(NODE)
    try:
        trial = RouteTrial(node)
        for msg, topic in ((SpawnEntity, '/spawn_entity'), (DeleteEntity, '/delete_entity')):
            trial.calls[msg] = node.create_client(msg, topic, callback_group=ReentrantCallbackGroup())
        with spinning(node, multi=True), TemporaryDirectory(prefix='repeat-pick-') as tmp:
            run(trial, Path(tmp))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
