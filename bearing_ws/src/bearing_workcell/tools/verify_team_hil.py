"""Two fixed trays with B's CYCLE, Gazebo and a real Jetson. Automatic transport is parked.

Simulation fixture only. Stage one loose ring, verify B's decision and clear
only its rejected part after retraction. Never allocate a pocket or send a goal.
"""
import argparse
import json
from pathlib import Path
from queue import Empty
from tempfile import TemporaryDirectory
from time import monotonic, sleep
from uuid import UUID

from bearing_interfaces.action import PickPlace
from gazebo_msgs.srv import DeleteEntity, GetModelList, SpawnEntity
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup

from bearing_workcell.evidence import dump
from bearing_workcell.hil import spinning
from bearing_workcell.hil_action import JetsonActions, SERVER, stopped_belt_goal
from bearing_workcell.hil_plan import JetsonPlanner
from bearing_workcell.pick_action import record_pick
from bearing_workcell.route_action import PIECE, RouteTrial, destination
from bearing_workcell.settings import CFG, local_only, timeout
from bearing_workcell.trial import TABLE
from audit_team_hil import central
from team_test_operator import SCOPE, team_controller
from verify_mixed_hil import clear_fixture, inspect_stop, order_inputs, retention_mm
from verify_pick_routes import park_options, require_clear_view, spawn_part


def events(folder):
    # Read only complete rows from B's single writer.
    lines = (folder/'central/events.jsonl').read_bytes().split(b'\n')
    return [json.loads(line) for line in lines[:-1]]


def wait_done(folder, start, terminal):
    deadline = monotonic()+timeout('inspect_service')
    while monotonic() < deadline:
        rows = events(folder)[start:]
        if any(row['state'] == 'ERROR' for row in rows):
            raise RuntimeError('Controller error: '+str(rows[-1]))
        if any(row['event'] == terminal for row in rows):
            return
        sleep(.02)
    raise TimeoutError('COM_TIMEOUT: '+terminal)


def inspection(rows, run_id, goal, spec):
    target, slot, pocket, part, marked = spec
    if not rows or any(r['run_id'] != run_id or r['fail_code'] != 'NONE' for r in rows):
        raise RuntimeError('Unexpected work order or controller fault')
    feed, = [r for r in rows if r['event'] == 'CONVEYOR_STEP_DONE']
    inspected, = [r for r in rows if r['event'] == 'INSPECT_DONE']
    route, = [r['meta'] for r in rows if r['event'] == 'PICK_PLACE_START']
    data = inspected['meta']
    x, y, z = data['pick_xyz']
    response = dict(part_type=data['part_type'], verdict=data['verdict'],
                    glare_pixel_ratio=data['glare_pixel_ratio'], pick_x_m=x, pick_y_m=y,
                    pick_z_m=z, step_ms=inspected['step_ms'], fail_code=inspected['fail_code'])
    reject = marked or target != part
    expected = ('NG_ZONE', -1) if reject else (slot, pocket)
    if (not stopped_belt_goal(goal) or goal.part_type != part or data['part_type'] != part
            or data['verdict'] != ('NG' if marked else 'OK')
            or goal.verdict != ('NG' if reject else 'OK')
            or (goal.target_slot, goal.pocket_idx) != expected
            or (route['target_slot'], route['pocket_idx']) != expected
            or [goal.pick_x_m, goal.pick_y_m, goal.pick_z_m] != data['pick_xyz']):
        raise RuntimeError(f'Unexpected classification or route: {spec} {response} {goal}')
    return feed['step_ms'], response


def next_request(actions, cycles, folder, start):
    # The controller chooses the UUID. Only subsequent messages can be matched
    # against it. The board revalidates the UUID and deadline before any motion.
    deadline = monotonic()+timeout('conveyor_step')+2*timeout('inspect_service')
    while monotonic() < deadline:
        try:
            msg = actions.events.get(timeout=min(.1, max(0., deadline-monotonic())))
            break
        except Empty:
            # Preserve the first controller failure instead of timing out
            # waiting for an action that was deliberately withheld.
            for row in events(folder)[start:]:
                if row['state'] == 'ERROR':
                    raise RuntimeError(f"{row['fail_code']}: {row['event']}") from None
    else:
        raise TimeoutError('COM_TIMEOUT: controller did not dispatch a pick')
    if msg['event'] != 'execute' or not 0 < msg['remaining_s'] <= timeout('pick_place_action'):
        raise RuntimeError('Unexpected or expired action request')
    token = UUID(hex=msg['ticket']).hex
    if token != msg['ticket'] or any(row['action']['goal_uuid'] == token for row in cycles):
        raise ValueError('Invalid or repeated goal UUID')
    actions.ticket = token
    return msg


def cycle(trial, actions, operator, meshes, loaded, report, batch, spec, run_id, final):
    serial = len(report['cycles'])
    target, slot, pocket, part, marked = spec
    trial.check_joint_allowed()
    trial.record('feed', idx=serial, batch=batch, target=target, part=part, marked=marked)
    body = spawn_part(trial, part, serial, meshes, staged=True, marked=marked)
    # This pre-feed frame bounds acquisition time. The inspection image is the
    # Jetson's source.png, taken after B confirms the conveyor stopped.
    trial.capture(f'inspect-{serial}')
    start = len(events(trial.trace))
    operator('START' if not serial else 'RESUME')
    msg = next_request(actions, report['cycles'], trial.trace, start)
    actions.active = True
    try:
        # B's pause prevents the next request, without cancelling the current pick.
        if not final:
            operator('PAUSE')
        goal = PickPlace.Goal(**msg['goal'])
        feed_ms, response = inspection(events(trial.trace)[start:], run_id, goal, spec)
        trial.record('DONE', idx=serial, step_ms=feed_ms)
        trial.record('Jetson', idx=serial, response=response)
        if not actions.actuate(goal, msg):
            raise RuntimeError('Simulator aborted the goal')
        action = dict(operator('result', actions.ticket), idx=goal.pocket_idx,
                      host=actions.board['host'], server=SERVER)
        record_pick(trial, action)
    except BaseException:
        trial.arm.interrupt()
        raise
    finally:
        actions.active = False
        trial.arm.deadline = float('inf')
    full = pocket == CFG['system']['tray_capacity']-1
    terminal = 'CYCLE_COMPLETE_SWITCH_SLOT' if full else 'CYCLE_COMPLETE'
    wait_done(trial.trace, start, 'WAIT_SLOT_ENTER' if final else terminal)
    if final:
        operator('PAUSE')
    trial.require_retracted()
    trial.capture(f'seated-{serial}')
    xyz = destination(goal) + [0., 0., TABLE]
    reject = body if goal.target_slot == 'NG_ZONE' else None
    offsets, seated = retention_mm(trial, {**loaded, body: xyz}, reject=reject)
    report['cycles'].append(dict(serial=serial, run_id=run_id, batch=batch, part=part,
        target=target, marked=marked, response=response, slot=goal.target_slot,
        pocket=goal.pocket_idx, feed_ms=feed_ms, action=action, retention_mm=offsets, seated_delta_mm=seated))
    dump(trial.trace/'mixed.json', report)
    if goal.target_slot == 'NG_ZONE':
        clear_fixture(trial, [body], retain=loaded)
    else:
        loaded[body] = xyz
    if full:
        trial.record('fixture_full', batch=batch, slot=slot, parts=list(loaded)[-CFG['system']['tray_capacity']:])
    print('Cycle', serial+1, part, response['verdict'], goal.target_slot, goal.pocket_idx,
          'inspect_ms', response['step_ms'], 'retained', len(loaded), flush=True)


def check_idle_action(trial, actions):
    trial.require_retracted()
    if (trial.arm.estop or trial.arm.interrupted or actions.active or not actions.events.empty()
            or actions.process.poll() is not None or not actions.reader.is_alive()):
        raise RuntimeError('Interrupted or disconnected Jetson action at tray boundary')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--jetson-plan-socket', type=Path, required=True)
    park_options(parser)
    parser.add_argument('--mock-logistics', action='store_true',
                        help='After both fixed trays, test private local mock batch actions only')
    args = parser.parse_args()
    local_only()
    if CFG['system']['mode'] != 'sim' or CFG['system']['tray_capacity'] != 6:
        raise RuntimeError('Requires the six-pocket test cell')
    rclpy.init()
    node = rclpy.create_node('team_fixture_observer')
    trial = RouteTrial(node, native=True)
    report = dict(retention_version=1, team_controller=True, controller_scope=SCOPE, resume_target='CYCLE',
                  batches=2, interleaved_ng=True,
                  ros_master=True, passed=False, cycles=[])
    for msg, topic in ((SpawnEntity, '/spawn_entity'), (DeleteEntity, '/delete_entity')):
        trial.calls[msg] = node.create_client(msg, topic, callback_group=ReentrantCallbackGroup())
    try:
        with spinning(node, multi=True), TemporaryDirectory(prefix='team-sim-') as meshes:
            trial.guard()
            if any(PIECE.fullmatch(n) for n in trial.call(GetModelList, GetModelList.Request()).model_names):
                raise RuntimeError('Start with a fresh, empty test cell')
            if args.clear_park:
                trial.prepare_compact_park(view_check=require_clear_view)
            elif args.compact_park:
                trial.prepare_compact_park()
            loaded = {}
            with JetsonPlanner(args.jetson_plan_socket) as trial.planner, \
                    JetsonActions(trial, routes=True, ros_master=True) as actions, \
                    team_controller(trial.trace) as operator:
                empty = inspect_stop(trial, -1)
                if (empty['part_type'], empty['verdict'], empty['fail_code']) != ('UNKNOWN','NONE','NONE'):
                    raise RuntimeError('Empty inspection failed')
                for batch in range(report['batches']):
                    inputs = list(order_inputs(batch, interleaved_ng=True))
                    run_id = operator('order', inputs[0][0])
                    for i, spec in enumerate(inputs):
                        final = batch+1 == report['batches'] and i+1 == len(inputs)
                        cycle(trial, actions, operator, Path(meshes), loaded, report, batch, spec, run_id, final)
                report['final_retention_mm'], report['final_seated_delta_mm'] = retention_mm(trial, loaded)
                report['controller_snapshot'] = operator('snapshot')
                central(trial.trace, report, live=True)
                check_idle_action(trial, actions)
                if args.mock_logistics:
                    report['mock_logistics'] = operator('mock_logistics')
                    from batch_probe import audit_batches
                    audit_batches(trial.trace, report)
                    check_idle_action(trial, actions)
                    print('Mock batch return verified for both work orders', flush=True)
            trial.check_joint_allowed()
            report['central'] = central(trial.trace, report)
            trial.record('PASS')
            report['passed'] = True
            print('PASS: two full trays reached the controller wait state')
    except BaseException as exc:
        if trial.guarded:
            trial.arm.interrupt()
        report['reason'] = str(exc)
        trial.record('failed', during=trial.stage, reason=str(exc))
        raise
    finally:
        dump(trial.trace/'mixed.json', report)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
