"""Opt-in integration probe only. No physical output, no replacement controller or slot state."""
from contextlib import contextmanager
import csv
import json
from math import ceil, dist, isclose, sqrt
import multiprocessing
import os
from time import monotonic, sleep
from uuid import UUID

from bearing_workcell.evidence import dev_path
from bearing_workcell.settings import CFG, timeout
from controller_log import COLUMNS, KEYS
from audit_trial import check


def local_actions(pipe, stop):
    # Spawn a clean process. Never attach test servers to the USB graph.
    os.environ.pop('CYCLONEDDS_URI', None)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    from batch_actions import BatchActions
    try:
        with BatchActions(stopped=stop.is_set) as actions:
            pipe.send('ready')
            while pipe.poll(timeout('nav2_action') + CFG['amr_waypoints']['dropoff_dwell_ms']/1000):
                op, args = pipe.recv()
                if op == 'close' or stop.is_set():
                    return
                call = {'dock': actions.dock, 'transfer': actions.transfer}[op]
                pipe.send(call(*args))
    finally:
        pipe.close()


@contextmanager
def isolated_actions(guard):
    ctx = multiprocessing.get_context('spawn')
    pipe, child = ctx.Pipe()
    stop = ctx.Event()
    process = ctx.Process(target=local_actions, args=(child, stop))
    process.start()
    child.close()

    def receive(limit):
        end = monotonic()+timeout(limit)
        while monotonic() < end:
            guard()
            if pipe.poll(.02):
                result = pipe.recv()
                guard()
                return result
        raise TimeoutError('COM_TIMEOUT: '+limit)

    def call(op, *args):
        guard()
        pipe.send((op, args))
        return receive('handover_action' if op == 'transfer' else 'docking_action')

    try:
        check(receive('pick_place_action') == 'ready', 'No mock action process')
        yield call
    finally:
        stop.set()
        try:
            pipe.send(('close', ()))
        except (BrokenPipeError, OSError):
            pass
        pipe.close()
        process.join(timeout('inspect_service'))
        if process.is_alive():
            process.terminate()
            process.join(timeout('operator_cmd_service'))
    check(process.exitcode == 0, 'Mock action process failed')


def segment():
    """Symmetric rest-to-rest profile for this straight mock route. No Nav2 or cmd_vel."""
    way = CFG['amr_waypoints']
    a, b = way['handover_pre_dock'], way['drop_off']
    check(a[1:] == b[1:] and a[2] == 0 and b[0] > a[0], 'Expected a straight +X test route')
    distance = dist(a[:2], b[:2])
    limits = CFG['safety_limits']
    accel = limits['tb3_max_linear_acc']
    velocity = min(limits['tb3_max_linear_vel'], sqrt(distance*accel))
    ramp = velocity/accel
    return distance, velocity, ramp, distance/velocity+ramp


def delay(seconds, guard):
    end = monotonic()+seconds
    while True:
        guard()
        left = end-monotonic()
        if left <= 0:
            break
        sleep(min(.02, left))


def travel(sign, guard):
    from bearing_logistics_py.twist_mux_core import TwistMuxCore
    limits = CFG['safety_limits']
    mux = TwistMuxCore(max_linear_vel=limits['tb3_max_linear_vel'],
                       max_angular_vel=limits['tb3_max_angular_vel'])
    distance, velocity, ramp, total = segment()
    check(total < timeout('nav2_action'), 'Route exceeds travel deadline')
    start = monotonic()
    # Include both breakpoints so trapezoidal integration is exact.
    n = ceil(total/.05)
    times = sorted({ramp, total-ramp, *(total*i/n for i in range(n+1))})
    prev_t = prev_v = displacement = 0.
    try:
        for t in times:
            delay(max(0., start+t-monotonic()), guard)
            if monotonic()-start > timeout('nav2_action'):
                raise TimeoutError('COM_TIMEOUT: mock travel')
            v = sign*velocity*max(0., min(1., t/ramp, (total-t)/ramp))
            mux.update_nav_cmd(v, 0.)
            cmd, source = mux.compute_output()
            check(source == 'NAV' and cmd.angular_z == 0 and isclose(cmd.linear_x,v), 'Unexpected mux output')
            displacement += (prev_v+cmd.linear_x)*(t-prev_t)/2
            prev_t, prev_v = t, cmd.linear_x
        check(isclose(displacement,sign*distance) and abs(prev_v)<1e-8, 'Wrong simulated travel')
        return dict(signed_m=displacement, step_ms=round(1000*(monotonic()-start)), samples=len(times))
    finally:
        mux.set_estop(True)
        zero, source = mux.compute_output()
        check(source == 'ESTOP_LOCK' and zero.linear_x == zero.angular_z == 0, 'Mux did not stop')


def validate_reply(op, reply):
    check(reply['success'] and reply['fail_code']=='NONE', 'Mock action failed: '+str(reply))
    check(UUID(hex=reply['goal_uuid']).hex == reply['goal_uuid'], 'Invalid mock action ID')
    if op == 'dock':
        d = CFG['docking']
        check(reply['feedback']==['APPROACH','MARKER_ALIGN','GUIDE_ENGAGE','SETTLE_CHECK']
              and 0 <= reply['dock_pos_err_mm'] <= d['dock_pos_tol_mm']
              and 0 <= reply['dock_yaw_err_deg'] <= d['dock_yaw_tol_deg']
              and 0 <= reply['retries_used'] <= d['dock_max_retries']
              and d['settle_ms'] <= reply['step_ms'] <= CFG['timeouts_ms']['docking_action'],
              'Unsettled or invalid simulated dock')
    else:
        check(reply['feedback']==['APPROACH_TRAY','GRASP_TRAY','TRANSFER','RELEASE_TRAY']
              and 0 <= reply['step_ms'] <= CFG['timeouts_ms']['handover_action'], 'Missing mock transfer phase')


def batch(master, logger, slot, part, call, guard):
    slots, corridor = master._slots, master._corridor
    start = previous = monotonic()
    state = 'LOAD_ERROR'

    def emit(phase, event, **meta):
        nonlocal previous
        guard()
        now = monotonic()
        logger.log_event(state=phase, event=event, step_ms=round(1000*(now-previous)),
                         meta=dict(slot=slot, simulated=True, elapsed_ms=round(1000*(now-start)),
                                   slot_state=slots.snapshot()[slot], **meta))
        previous = now

    def transfer(command):
        with corridor.acquire(actor='DOBOT', target_slot=slot, timeout_s=timeout('handover_action')) as locked:
            check(locked and corridor.locked_by=='DOBOT', 'Missing corridor lock')
            guard()
            reply = call('transfer', command, slot)
            validate_reply('transfer', reply)
            guard()
            if command=='LOAD_TO_AMR':
                slots.mark_loaded_on_amr(slot)
            else:
                slots.complete_return_to_slot(slot)
        return reply

    try:
        emit('TRAY_FULL', 'MOCK_BEGIN')
        approach = call('dock', 'HANDOVER_LOAD')
        validate_reply('dock', approach)
        guard()
        check(slots.claim_full_slot_for_handover()==slot, 'Controller selected a different tray')
        emit('DOCKED', 'MOCK_LOAD_DOCK', action=approach, station='HANDOVER_LOAD')
        load = transfer('LOAD_TO_AMR')
        emit('TRAY_LOADED','MOCK_LOADED', action=load, command='LOAD_TO_AMR')
        state = 'RETURN_DOCK_ERROR'
        outbound = travel(1,guard)
        delay(CFG['amr_waypoints']['dropoff_dwell_ms']/1000,guard)
        emit('MOVING_NEXT','MOCK_UNLOADED', travel=outbound)
        inbound = travel(-1,guard)
        dock = call('dock', 'HANDOVER_RETURN')
        validate_reply('dock',dock)
        guard()
        state = 'RETURN_HANDOVER_ERROR'
        slots.begin_return_to_slot(slot)
        emit('RETURN_DOCKED','MOCK_RETURN_DOCK', action=dock, travel=inbound, station='HANDOVER_RETURN')
        returned = transfer('RETURN_TO_SLOT')
        emit('WAIT_TRAY','MOCK_RETURNED', action=returned, command='RETURN_TO_SLOT')
    except Exception as exc:
        # A lost response cannot prove where the tray is. Never reset or auto-retry.
        failure = ('COM_TIMEOUT' if isinstance(exc, (TimeoutError, OSError, EOFError)) or 'COM_TIMEOUT' in str(exc)
                   else 'JIG_GRASP_FAIL')
        if 'DOCK_TOL_EXCEED' in str(exc):
            failure = 'DOCK_TOL_EXCEED'
        logger.log_event(state=state, event='MOCK_ABORT', fail_code=failure,
                         meta=dict(slot=slot, detail=str(exc), simulated=True, slots=slots.snapshot()))
        logger.log_batch(part,'NG', round(1000*(monotonic()-start)),fail_code=failure)
        raise
    guard()
    return logger.log_batch(part, 'OK', round(1000*(monotonic()-start)),
                            dock_pos_err_mm=max(x['dock_pos_err_mm'] for x in (approach,dock)),
                            dock_yaw_err_deg=max(x['dock_yaw_err_deg'] for x in (approach,dock)))


def require_batch_start(fsm):
    """Match B's dispatch gate without turning PAUSE into a mid-transfer ESTOP."""
    if not fsm.running or fsm.estop_latched or getattr(fsm, 'batch_paused', None) is not False:
        raise InterruptedError('Mock batch start blocked by controller')


def run_batches(master, folder, pending):
    from bearing_logistics_py.edge_logger import EdgeLogger
    from team_test_operator import require_parked
    cfg = CFG['system']
    check(cfg['mode']=='sim' and cfg['exp_tag']=='dev_test'
          and CFG['amr_waypoints']['dropoff_mode']=='timer', 'Only simulated timer unloading')
    fsm = master._orchestrator

    def guard():
        require_parked(master)
        if pending() or fsm.estop_latched or not fsm.paused or fsm.cell_state!='WAIT_AVAILABLE_SLOT':
            raise InterruptedError('Interrupted or unpaused mock trial')

    guard()
    require_batch_start(fsm)
    before = master._slots.snapshot()
    check(master._corridor.locked_by is None and len(before)==2 and all(
        v['fsm']=='FULL_WAIT' and v['count']==v['capacity']==cfg['tray_capacity'] for v in before.values()),
        'Need two full trays and a clear corridor')
    events = [json.loads(r) for r in (dev_path(folder)/'central/events.jsonl').read_text().splitlines()]
    orders = {r['run_id']:r['meta']['target_part_type'] for r in events if r['event']=='WORK_ORDER_APPLIED'}
    full = [(r['meta']['slot'],r['run_id']) for r in events if r['event']=='TRAY_FULL']
    check(len(orders)==len(full)==2 and {s for s,_ in full}==set(before)
          and {key for _,key in full}==set(orders), 'Missing original full tray provenance')
    # Use the B logger with mock mode in its own directory. Preserve the real cycle order context.
    out = dev_path(folder/'mock_transport')
    out.mkdir()
    rows = []
    with isolated_actions(guard) as call:
        for slot,key in full:
            guard()
            require_batch_start(fsm)
            logger = EdgeLogger(log_dir=out, run_id=key, mode='mock', exp_tag='dev_test', jig_ver=cfg['jig_ver'])
            rows.append(batch(master, logger, slot, orders[key], call, guard))
            print('Mock transport complete', slot, key, rows[-1]['total_ms'], flush=True)
    guard()
    after = master._slots.snapshot()
    check(master._corridor.locked_by is None and all(v['fsm']=='READY_EMPTY' and v['count']==0
                                                     for v in after.values()), 'Unreleased slot or corridor')
    return dict(before=before, after=after, rows=rows, simulated=True)

def audit_batches(folder, data):
    root = folder/'mock_transport'
    info = data['mock_logistics']
    with (root/'runs.csv').open(newline='') as stream:
        reader = csv.DictReader(stream)
        rows = list(reader)
        check(reader.fieldnames == COLUMNS and len(rows)==2 and info['rows']==rows
              and all(None not in row and None not in row.values() for row in rows), 'Invalid BATCH CSV')
    events = [json.loads(line) for line in (root/'events.jsonl').read_text().splitlines()]
    check(info['simulated'] is True and len(events)==12 and all(KEYS <= e.keys() for e in events),
          'Incomplete mock events')
    check(all(r['exp_tag']=='dev_test' and r['mode']=='mock' and r['fail_code']=='NONE'
              and r['jig_ver']==CFG['system']['jig_ver'] for r in rows+events), 'Unexpected batch profile')
    seen = set()
    for i,row in enumerate(rows):
        group = events[i*6:i*6+6]
        slot = group[0]['meta']['slot']
        check(slot not in seen and slot in ('SLOT_A','SLOT_B'), 'Repeated or invalid tray')
        seen.add(slot)
        targets = [c for c in data['cycles'] if c['slot']==slot]
        check(len(targets)==CFG['system']['tray_capacity'] and row['record_type']=='BATCH'
              and row['verdict']=='OK' and row['handover_wait_ms']==row['place_err_mm']==''
              and all(c['run_id']==row['run_id'] and c['part']==row['part_type']==c['target'] for c in targets),
              'Wrong source work order')
        check(all(e['run_id']==row['run_id'] and e['meta']['slot']==slot and e['meta']['simulated'] is True
                  for e in group), 'Unexpected batch provenance')
        check([e['event'] for e in group]==['MOCK_BEGIN','MOCK_LOAD_DOCK','MOCK_LOADED',
              'MOCK_UNLOADED','MOCK_RETURN_DOCK','MOCK_RETURNED'], 'Batch event sequence')
        check([e['state'] for e in group]==['TRAY_FULL','DOCKED','TRAY_LOADED','MOVING_NEXT',
                                             'RETURN_DOCKED','WAIT_TRAY'], 'Batch state sequence')
        check([e['meta']['slot_state']['fsm'] for e in group]==['FULL_WAIT','HANDOVER_LOCKED','ON_AMR',
              'ON_AMR','RETURNING_LOCKED','READY_EMPTY'], 'Slot state sequence')
        check(all(e['meta']['slot_state']['count']==len(targets) for e in group[:-1]),
              'Tray released before return')
        check(group[0]['meta']['slot_state']==info['before'][slot] and
              group[-1]['meta']['slot_state']==info['after'][slot] and info['after'][slot]['count']==0,
              'Missing empty return')
        check([group[n]['meta']['command'] for n in (2,5)] == ['LOAD_TO_AMR','RETURN_TO_SLOT']
              and [group[n]['meta']['station'] for n in (1,4)] == ['HANDOVER_LOAD','HANDOVER_RETURN'],
              'Missing command or station')
        for n in (1,2,4,5):
            reply = group[n]['meta']['action']
            validate_reply('dock' if n in (1,4) else 'transfer',reply)
            check(reply['goal_uuid'] not in seen, 'Repeated batch action')
            seen.add(reply['goal_uuid'])
        for name in ('dock_pos_err_mm','dock_yaw_err_deg'):
            check(row[name] == format(max(group[j]['meta']['action'][name] for j in (1,4)), '.3f'),
                  'Wrong dock summary')
        for n,sign in ((3,1),(4,-1)):
            check(isclose(group[n]['meta']['travel']['signed_m'], sign*segment()[0]), 'Wrong travel direction')
        check(int(row['total_ms']) >= 2000*segment()[3] + CFG['amr_waypoints']['dropoff_dwell_ms']
              + 2*CFG['docking']['settle_ms'], 'Incomplete dwell or travel duration')
    return dict(mock_batches=len(rows), mock_events=len(events), mock_actions=len(seen)-2,
                mock_total_ms=[int(r['total_ms']) for r in rows])
