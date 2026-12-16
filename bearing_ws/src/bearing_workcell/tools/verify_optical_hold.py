"""One isolated, intentionally defocused Gazebo feed. Never execute or resume a pick."""
import argparse
import csv
from hashlib import sha256
import json
from math import dist, isclose
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from audit_trial import check
from controller_log import COLUMNS, KEYS, SCOPE, idle_abort, timestamp
from bearing_workcell.evidence import dump, read_records
from bearing_workcell.settings import BENCH, CFG, LOCAL, PORT, UNIT, bearing_position, local_only, timeout


PART = '608ZZ'
FAULT = 'VIS_GLARE_FAIL'
EXPECTED = ['WORK_ORDER_APPLIED', 'OPERATOR_START', 'CONVEYOR_STEP_DONE', 'INSPECT_START', 'INSPECT_FAILED']
_LEGACY = object()  # Only archived reports omit controller_scope.


def check_events(rows, run_id):
    names = [r['event'] for r in rows]
    check(names == EXPECTED[:len(rows)] and all(r['run_id'] == run_id for r in rows),
          f'Unexpected controller transition or order: {names}')
    check(all(r['fail_code'] == (FAULT if r['event'] == 'INSPECT_FAILED' else 'NONE')
              for r in rows), 'Unexpected controller failure')
    if names == EXPECTED:
        check(rows[-1]['state'] == 'ERROR' and rows[0]['meta'].get('target_part_type') == PART,
              'Expected an inspection fault on the requested part')
        return True
    return False


def check_sample(sample):
    check(sample['registers'] == [0, 0] and sample['pending'] == 0, 'Unexpected feed or action')
    check(dist(sample['xyz_m'], bearing_position(1, PART)) <= BENCH['pick_tolerance_m'],
          'Part left the inspection stop')
    park = BENCH['park_rad']
    joints = sample['joints_rad']
    check(len(joints) == len(park) and all(abs(a-b) <= BENCH['joint_tolerance_rad']
          for a, b in zip(joints, park)), 'Arm moved')
    check(0 <= sample['feedback_age_s'] < timeout('modbus_io'), 'Stale arm feedback')


def check_window(samples):
    times = [s['elapsed_s'] for s in samples]
    window = timeout('inspect_service')
    check(times and times[0] == 0 and window <= times[-1] < window+timeout('modbus_io')
          and all(0 < b-a < timeout('modbus_io') for a, b in zip(times, times[1:])),
          'Incomplete or interrupted hold observation')
    for sample in samples:
        check_sample(sample)


def feedback(client):
    from pymodbus.exceptions import ModbusException
    start = monotonic()
    try:
        reply = client.read_holding_registers(0, 2, slave=UNIT)
    except (OSError, ModbusException) as exc:
        raise TimeoutError('COM_TIMEOUT: no simulated conveyor feedback') from exc
    if monotonic()-start >= timeout('modbus_io') or reply.isError():
        raise TimeoutError('COM_TIMEOUT: missing or late simulated conveyor feedback')
    return reply.registers


def observe(team, trial, actions, operator, body, run_id):
    from pymodbus.client import ModbusTcpClient
    poll = BENCH['poll_ms']/1000
    client = ModbusTcpClient(LOCAL, port=PORT, timeout=timeout('modbus_io'), retries=0)
    try:
        if not client.connect():
            raise TimeoutError('COM_TIMEOUT: no simulation registers')
        operator('START')
        deadline = monotonic()+timeout('conveyor_step')+2*timeout('inspect_service')
        while not check_events(team.events(trial.trace), run_id):
            if monotonic() >= deadline:
                raise TimeoutError('COM_TIMEOUT: no inspection failure')
            check(actions.events.empty(), 'Unexpected Jetson action')
            sleep(poll)
        # Keep the controller running untouched for one full service deadline.
        samples = []
        start = None
        while True:
            trial.check_joint_allowed()
            xyz = trial.pos(body).tolist()
            registers = feedback(client)
            with trial.arm.condition:
                now = monotonic()
                position, age = trial.arm.position, now-trial.arm.received
            if start is None:
                start = now
            sample = dict(elapsed_s=now-start, registers=registers, xyz_m=xyz,
                          pending=actions.events.qsize(), joints_rad=position, feedback_age_s=age)
            check_sample(sample)
            check(check_events(team.events(trial.trace), run_id), 'Lost failure event')
            samples.append(sample)
            if sample['elapsed_s'] >= timeout('inspect_service'):
                break
            sleep(poll)
        check_window(samples)
        trial.capture('held')
        trial.check_joint_allowed()
        trial.require_retracted()
        check(actions.events.empty() and check_events(team.events(trial.trace), run_id),
              'Unexpected action before shutdown')
        # Only after observation. The operator context also stops on exceptions.
        operator('ESTOP')
        return samples
    finally:
        client.close()


def run(socket):
    import verify_team_hil as team
    local_only()
    system = CFG['system']
    check((system['mode'], system['exp_tag'], system['tray_capacity']) == ('sim', 'dev_test', 6),
          'Requires the independent simulation')
    team.rclpy.init()
    node = team.rclpy.create_node('optical_hold_observer')
    trial = team.RouteTrial(node, native=True)
    trial.calls[team.SpawnEntity] = node.create_client(
        team.SpawnEntity, '/spawn_entity', callback_group=team.ReentrantCallbackGroup())
    try:
        with team.spinning(node, multi=True), TemporaryDirectory(prefix='optical-hold-') as meshes:
            trial.guard()
            trial.require_retracted()
            names = trial.call(team.GetModelList, team.GetModelList.Request()).model_names
            check(not any(team.PIECE.fullmatch(n) for n in names), 'Start an empty test cell')
            with team.JetsonPlanner(socket) as trial.planner, \
                    team.JetsonActions(trial, routes=True, ros_master=True) as actions, \
                    team.team_controller(trial.trace) as operator:
                empty = team.inspect_stop(trial, -1)
                check((empty['part_type'], empty['verdict'], empty['fail_code']) ==
                      ('UNKNOWN', 'NONE', 'NONE'), 'Failed empty-belt check')
                run_id = operator('order', PART)
                body = team.spawn_part(trial, PART, 0, Path(meshes), staged=True, marked=False)
                trial.capture('inspect-0')
                samples = observe(team, trial, actions, operator, body, run_id)
            # B writes its final abort during node destruction. Verify it before recording success.
            central(trial.trace/'central', run_id, controller_scope=SCOPE)
            dump(trial.trace/'optical_hold.json', dict(run_id=run_id, samples=samples, controller_scope=SCOPE),
                 exclusive=True)
            print('Hold observation complete. Audit the two board inspections.', flush=True)
    except BaseException as exc:
        if trial.guarded:
            trial.arm.interrupt()
        trial.record('failed', during=trial.stage, reason=str(exc))
        raise
    finally:
        node.destroy_node()
        team.rclpy.try_shutdown()


def central(folder, run_id, *, controller_scope=_LEGACY):
    """Require the exact test stop sequence after the unassisted observation window."""
    check(controller_scope is _LEGACY or controller_scope == SCOPE, 'Unexpected controller scope')
    raw = (folder/'events.jsonl').read_bytes()
    check(raw.endswith(b'\n'), 'Incomplete controller log')
    events = [json.loads(line) for line in raw.splitlines()]
    with (folder/'runs.csv').open(newline='') as stream:
        reader = csv.DictReader(stream)
        row, = reader
        check(reader.fieldnames == COLUMNS and None not in row and None not in row.values(),
              'Invalid cycle schema')
    check(all(isinstance(e, dict) and KEYS <= e.keys() and isinstance(e['meta'], dict)
              and type(e['step_ms']) is int and e['step_ms'] >= 0 for e in events), 'Invalid controller event')
    check(isinstance(run_id, str) and run_id.strip() and all(
        r['mode'] == 'sim' and r['exp_tag'] == 'dev_test' and r['run_id'] == run_id
        and r['jig_ver'] == CFG['system']['jig_ver'] for r in events+[row]), 'Wrong test profile')
    observed, shutdown = events[:len(EXPECTED)], events[len(EXPECTED):]
    check(check_events(observed, run_id) and [e['state'] for e in observed] ==
          ['IDLE', 'IDLE', 'IDLE', 'INSPECT', 'ERROR'], 'Incomplete controller trace')
    reason = 'dev_test Gazebo'
    check(observed[0]['meta'].get('tray_capacity') == CFG['system']['tray_capacity']
          and observed[1]['meta'] == {'target_fsm': 'ALL', 'note': reason}
          and observed[2]['meta'] == {'target_slot': 'SLOT_A', 'pocket_idx': 0},
          'Wrong order, operator or initial feed')
    check(len(shutdown) == (1 if controller_scope is _LEGACY else 3), 'Unexpected shutdown sequence')
    if controller_scope is _LEGACY:
        stop, = shutdown
    else:
        abort, stop, close = shutdown
        check(idle_abort(abort, reason) and idle_abort(close, 'NODE_SHUTDOWN'), 'Unexpected batch activity')
    check(stop['event'] == 'GLOBAL_ESTOP' and stop['state'] == 'ERROR' and stop['step_ms'] == 0
          and stop['fail_code'] == 'COM_TIMEOUT' and stop['meta'] == {'reason': reason}, 'Missing test shutdown')
    times = [timestamp(e) for e in events]
    failure, first_stop = times[len(observed)-1:len(observed)+1]
    check(times == sorted(times) and failure <= timestamp(row) <= first_stop
          and (first_stop-failure).total_seconds() >= timeout('inspect_service'),
          'Early stop or inconsistent controller timestamps')
    check(row['record_type'] == 'CYCLE' and row['part_type'] == PART and row['verdict'] == 'NG'
          and row['fail_code'] == FAULT and row['handover_wait_ms'] == row['recovery_ms'] == '0'
          and row['place_err_mm'] == row['dock_pos_err_mm'] == row['dock_yaw_err_deg'] == '',
          'Expected one failed cycle')
    return observed[-1]


def check_blocked(result):
    check(result['part_type'] == PART and result['verdict'] == 'NONE' and result['fail_code'] == FAULT
          and all(result[f'pick_{axis}_m'] == 0 for axis in 'xyz'), 'Unsafe inspection response')


def replay(path, data, low, high):
    from audit_mixed_hil import RecordedScores, audit_focus, read_capture
    from bearing_workcell.inspection import inspect
    check(data['recapture'] == 'unconfirmed' and data['recapture_block'] == 'second_uncertain',
          'Expected a second uncertain exposure')
    other = data['alternate']
    check({k: v for k, v in data['camera'].items() if k != 'stamp_ns'} ==
          {k: v for k, v in other['camera'].items() if k != 'stamp_ns'}, 'Camera changed')
    for frame, filename in ((data, 'source.png'), (other, 'alternate.png')):
        image, camera = read_capture(path, frame, low, high, filename)
        low = camera.stamp_ns
        check_blocked(frame['result'])
        trace = {}
        scores = RecordedScores(frame)
        measured = inspect(image, camera, scores, trace)
        check_blocked(vars(measured))
        audit_focus(data, frame, trace, optical=True)
        check(not scores.calls and trace['hold_reason'] == frame['hold_reason'] == 'focus_uncertain'
              and isclose(measured.glare_pixel_ratio, frame['result']['glare_pixel_ratio'], abs_tol=1e-7),
              'Could not reproduce focus hold')


def audit(trial, board, weights):
    from audit_jetson_trial import signature
    from audit_mixed_hil import inspect_original
    report = json.loads((trial/'optical_hold.json').read_text())
    samples = report['samples']
    check_window(samples)
    failed = central(trial/'central', report['run_id'], controller_scope=report.get('controller_scope', _LEGACY))
    records = read_records(trial, 'telemetry')
    check([r['phase'] for r in records] == ['empty', 'Jetson', 'inspect-0', 'held'],
          'Unexpected local sequence')
    empty, response, before, after = records
    check(after['t_ms']-before['t_ms'] >= CFG['timeouts_ms']['inspect_service']
          and response['idx'] == -1, 'Insufficient local observation or missing empty check')
    low, high = before['camera']['stamp_ns'], after['camera']['stamp_ns']
    paths = list(board.glob('*/inspection.json')) + list(board.glob('inspect-*/*/inspection.json'))
    first, second = sorted(paths, key=lambda path: int(path.parent.name))
    check(first.parent.parent == second.parent.parent and response['response']['part_type'] == 'UNKNOWN',
          'Wrong board session')
    model = sha256(weights.read_bytes()).hexdigest()
    inspect_original(first, response['response'], empty['camera']['stamp_ns'], low, model)
    data = json.loads(second.read_text())
    check(data['mode'] == 'sim' and data['trigger'] is True and data['model_sha256'] == model
          and str(data['received_ns']) == second.parent.name and 'error' not in data, 'Board provenance')
    replay(second, data, low, high)
    result = data['result']
    check(0 < failed['step_ms'] == result['step_ms'] < CFG['timeouts_ms']['inspect_service']
          and failed['meta']['glare_pixel_ratio'] == signature(result)[4], 'Controller response mismatch')
    return dict(run_id=report['run_id'], controller_scope=report.get('controller_scope', 'legacy'),
                samples=len(samples), held_s=samples[-1]['elapsed_s'],
                frame_ns=[frame['camera']['stamp_ns'] for frame in (data, data['alternate'])],
                step_ms=result['step_ms'], hold_reason=data['hold_reason'], passed=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--jetson-plan-socket', type=Path)
    group.add_argument('--audit', type=Path, nargs=2, metavar=('TRIAL', 'BOARD'))
    parser.add_argument('--weights', type=Path, default=Path('logs/dev/models/sim-mark-v1.pt'))
    args = parser.parse_args()
    if args.audit:
        print(json.dumps(audit(*args.audit, args.weights), indent=2, allow_nan=False))
    else:
        run(args.jetson_plan_socket)
