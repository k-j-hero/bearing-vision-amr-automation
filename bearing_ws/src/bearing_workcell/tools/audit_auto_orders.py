"""Read B's automatic transport records for a clean, isolated simulation.

Never send commands, allocate pockets, modify the controller or rewrite its logs.
A fixed-tray trial with parked logistics has its own audit_team_hil checks.
"""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
from struct import pack, unpack
from uuid import UUID

from bearing_workcell.settings import BENCH, CFG
from audit_team_hil import check_completions, compare_cycle
from controller_log import COLUMNS, KEYS, check_counts, idle_abort, timestamp


TRANSFER = {
    'SLOT_CLAIMED_FULL': 'TRAY_FULL', 'DOCKED_FOR_LOAD': 'DOCKED',
    'TRAY_LOADED_ON_AMR': 'TRAY_LOADED', 'MOVING_TO_DROPOFF': 'MOVING_NEXT',
    'RETURN_DOCKED_READY': 'RETURN_DOCKED', 'BATCH_COMPLETE': 'WAIT_TRAY',
}
CYCLE_STATES = {
    'WORK_ORDER_APPLIED': 'IDLE', 'CONVEYOR_STEP_DONE': 'IDLE', 'INSPECT_START': 'INSPECT',
    'INSPECT_DONE': 'INSPECT', 'PICK_PLACE_START': 'PICK', 'TRAY_FULL': 'TRAY_FULL_EVENT',
    'CYCLE_COMPLETE': 'IDLE', 'CYCLE_COMPLETE_SWITCH_SLOT': 'IDLE',
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def _records(folder, *, live, strict):
    for name in ('runs.csv', 'events.jsonl'):
        file = folder/name
        with file.open('rb') as stream:
            require(file.stat().st_size > 0, 'Empty '+name)
            stream.seek(-1, 2)
            require(stream.read(1) == b'\n', 'Incomplete '+name)
    with (folder/'runs.csv').open(newline='') as stream:
        reader = csv.DictReader(stream)
        rows = list(reader)
        require(reader.fieldnames == COLUMNS and all(None not in r and None not in r.values()
                for r in rows), 'Invalid controller CSV')
    events = [json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    require(events and all(isinstance(e, dict) and KEYS <= e.keys() and isinstance(e['meta'], dict)
                           for e in events), 'Invalid controller events')
    require(all(r['mode'] == 'sim' and r['exp_tag'] == 'dev_test'
                and r['jig_ver'] == CFG['system']['jig_ver'] for r in rows+events),
            'Expected isolated simulation records')
    # Report the first process fault, even if the test later requests ESTOP
    # and the master logs another COM_TIMEOUT while shutting down.
    for idx, event in enumerate(events):
        if event['fail_code'] == 'NONE':
            continue
        if not live and idx == len(events)-1 and idle_abort(event, 'NODE_SHUTDOWN'):
            continue
        raise ValueError(f"Controller fault {event['run_id']} {event['event']} {event['fail_code']}")
    require(all(type(e['step_ms']) is int and e['step_ms'] >= 0 for e in events),
            'Invalid controller step time')
    if strict:
        if not live:
            require(len(events) > 1 and idle_abort(events[-1], 'NODE_SHUTDOWN')
                    and events[-1]['run_id'] == events[-2]['run_id']
                    and timestamp(events[-1]) >= timestamp(events[-2]), 'Missing or foreign idle shutdown')
    if not live and idle_abort(events[-1], 'NODE_SHUTDOWN'):
        events.pop()
    aborted = False
    for e in events:
        require(e['event'] not in ('SLOT_MANUAL_RESET', 'BATCH_SLOT_RESET', 'SLOT_RETURN_RESUME_REQUESTED',
                                   'RESUME_ON_AMR_DELIVERY', 'RESUME_ON_AMR_RETURN'),
                'Manual slot recovery requires reconciliation')
        if e['event'] in ('GLOBAL_ESTOP', 'BATCH_ABORT'):
            aborted = True
        if aborted and e['event'] in ('BATCH_COMPLETE', 'CYCLE_COMPLETE', 'CYCLE_COMPLETE_SWITCH_SLOT'):
            raise ValueError('Completion after stop requires reconciliation')
    require(not aborted, 'Interrupted trial requires reconciliation')
    require(all(r['fail_code'] == 'NONE' for r in rows+events), 'Controller fault')
    require(all(r['record_type'] in ('CYCLE', 'BATCH') for r in rows), 'Unknown record type')
    return rows, events


def _check_snapshot(state, run, cycles, batches, loaded):
    counts = state['counters']
    require(state['run_id'] == run and state['mode'] == 'sim' and state['exp_tag'] == 'dev_test'
            and state['cell_state'] == 'IDLE' and state['amr_state'] == 'WAIT_TRAY'
            and state['last_fail_code'] == 'NONE' and state['fail_event_seq'] == 0
            and state['corridor_locked_by'] is None, 'Controller not idle on the recorded order')
    empty = dict(fsm='READY_EMPTY', count=0, capacity=CFG['system']['tray_capacity'])
    require(state['slots'] == dict(SLOT_A=empty, SLOT_B=empty), 'Missing empty return')
    check_counts(counts, ({'part': row['part_type']} for row in cycles))
    expected = dict(batches_done=len(batches), ok_total=loaded, ng_total=len(cycles)-loaded)
    require(all(type(counts[k]) is int and counts[k] == v for k, v in expected.items()),
            'Controller totals disagree with the recorded cycles or batches')
    # Older saved trials predate the batch/recovery flags in B's merged snapshot.
    if 'batch_active' in state or 'interrupted_slots' in state:
        require(state.get('batch_active') is False and state.get('interrupted_slots') == []
                and state.get('running') is True and state.get('paused') is True
                and state.get('batch_paused') is False and state.get('estop_latched') is False,
                'Unexpected transfer or recovery state at order boundary')
    dock = state.get('amr_dock')
    limits = CFG['docking']
    require(isinstance(dock, dict) and type(dock.get('retries_used')) is int
            and 0 <= dock['retries_used'] <= limits['dock_max_retries'], 'Invalid return dock retries')
    for field, limit in (('dock_pos_err_mm', 'dock_pos_tol_mm'), ('dock_yaw_err_deg', 'dock_yaw_tol_deg')):
        value = dock.get(field)
        require(type(value) in (int, float) and 0 <= value <= limits[limit]
                and format(value, '.3f') == batches[-1][field], 'Return dock disagrees with BATCH')


def _check_docks(rows, events):
    # DOCKED_FOR_LOAD contains the approach. B's BATCH summary records the return.
    limits = CFG['docking']
    for event in events:
        if event['event'] in ('DOCKED_FOR_LOAD', 'RETURN_DOCKED_READY'):
            require(limits['settle_ms'] <= event['step_ms'] <= CFG['timeouts_ms']['docking_action'],
                    'Invalid docking duration')
        if event['event'] == 'DOCKED_FOR_LOAD':
            meta = event['meta']
            for field, limit in (('dock_pos_err_mm', 'dock_pos_tol_mm'), ('dock_yaw_err_deg', 'dock_yaw_tol_deg')):
                value = meta.get(field)
                require(type(value) in (int, float) and 0 <= value <= limits[limit],
                        'Invalid approach docking measurement')
    for row in rows:
        if row['record_type'] == 'BATCH':
            require(0 <= float(row['dock_pos_err_mm']) <= limits['dock_pos_tol_mm']
                    and 0 <= float(row['dock_yaw_err_deg']) <= limits['dock_yaw_tol_deg'],
                    'Docking outside configured tolerance')


def _compare_actions(events, rows, cycles):
    """Replay this two-order fixture without assigning a slot on B's behalf."""
    from audit_mixed_hil import check_retention
    from verify_mixed_hil import order_inputs

    goals = set()
    plan = [(batch, spec) for batch in range(2) for spec in order_inputs(batch, interleaved_ng=True)]
    require(len(cycles) == len(plan), 'Incomplete automatic input sequence')
    cursor, loaded = 0, []

    def take(name, state, **meta):
        nonlocal cursor
        require(cursor < len(events), 'Missing '+name)
        event = events[cursor]
        require(event['run_id'] == item['run_id'] and event['event'] == name and event['state'] == state
                and event['step_ms'] == 0 and event['meta'] == meta, 'Unexpected controller command '+name)
        cursor += 1

    for i, (item, row, (batch, spec)) in enumerate(zip(cycles, rows, plan, strict=True)):
        target, _, pocket, part, marked = spec
        require((item['batch'], item['target'], item['pocket'], item['part']) == (batch, target, pocket, part)
                and item['marked'] is marked and item['response']['verdict'] == ('NG' if marked else 'OK'),
                'Wrong fixture input or inspection verdict')
        goal = UUID(item['action']['goal_uuid'])
        require(goal.int and goal not in goals and item['serial'] == i, 'Missing or repeated action ID')
        goals.add(goal)
        require(item['response']['fail_code'] == 'NONE' and item['response']['part_type'] == part,
                'Missing or failed inspection')
        if not i or cycles[i-1]['batch'] != batch:
            loaded = []
            take('WORK_ORDER_APPLIED', 'IDLE', target_part_type=target, tray_capacity=CFG['system']['tray_capacity'])
        take('OPERATOR_RESUME' if i else 'OPERATOR_START', 'IDLE',
             target_fsm='CYCLE' if i else 'ALL', note='dev_test Gazebo')
        transitions = events[cursor:cursor+4]
        cursor += 4
        take('OPERATOR_PAUSE', 'PICK', target_fsm='CYCLE', note='dev_test Gazebo')
        size = 3 if pocket == CFG['system']['tray_capacity']-1 else 2
        compare_cycle(item, row, transitions+events[cursor:cursor+size])
        cursor += size
        name = f'ut_{part}_{i}'
        reject = name if item['slot'] == 'NG_ZONE' else None
        check_retention(item['retention_mm'], [*loaded, name], i, seated=item['seated_delta_mm'],
                        reject=reject, require_xyz=True)
        if not reject:
            loaded.append(name)
    require(cursor == len(events), 'Extra cycle events')


def _d435i_frame(record, image, previous):
    """Check the belt camera on every exposure, including an empty stop or retry."""
    import cv2
    import numpy as np

    camera = record.get('camera')
    width, height = BENCH['belt_camera']['image_px']
    require(isinstance(camera, dict) and camera.get('frame_id') == 'belt_camera_optical_frame'
            and (camera.get('width'), camera.get('height')) == (width, height),
            'Expected D435i belt camera frame and resolution')
    stamp = camera.get('stamp_ns')
    require(type(stamp) is int and stamp > previous, 'Stale or missing D435i capture timestamp')
    # Check the actual PNG dimensions before allocating a decoded image.
    header = b'\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR' + pack('>II', width, height)
    require(image.startswith(header), 'Invalid D435i PNG header or resolution')
    pixels = cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_UNCHANGED)
    require(pixels is not None and pixels.shape == (height, width, 3) and pixels.dtype == np.uint8,
            'Invalid D435i RGB image')
    return stamp


def check_images(images, data):
    """Use the actual vision worker output as an independent source for INSPECT_DONE."""
    if data.get('controller_scope') == 'automatic_ros_mock_transport':
        waypoints = CFG['amr_waypoints']
        route = [waypoints[k][:2] for k in ('drop_off', 'handover_pre_dock')]
        require(data.get('nav') == route*2, 'Invalid simulated navigation sequence')
        require(data.get('audit') == dict(orders=2, loaded=2*CFG['system']['tray_capacity'], batches=2)
                and data.get('retention_version') == 1, 'Missing automatic trial summary or XYZ evidence')
    paths = sorted(images.glob('*/inspection.json'))
    require(len(paths) == len(data['cycles'])+1, 'Expected an empty stop followed by one image per action')
    digest = data.get('model_sha256')  # Older trials recorded the digest only in the individual images.
    source = data.get('inspection_camera', 'overhead')
    require(source in ('overhead', 'd435i'), 'Unknown inspection camera')
    previous = 0
    for i, path in enumerate(paths):
        trace = json.loads(path.read_text())
        if i == 0 and digest is None:
            digest = trace['model_sha256']
        image = (path.parent/'source.png').read_bytes()
        require(str(trace['received_ns']) == path.parent.name and not trace.get('discarded')
                and digest and trace['model_sha256'] == digest and trace['source_file'] == 'source.png'
                and sha256(image).hexdigest() == trace['sha256'], 'Invalid or discarded camera evidence')
        if source == 'd435i':
            alternate = path.with_name('alternate.png')
            if 'recapture' in trace or 'alternate' in trace or alternate.exists():
                # On a confirmed retry the first exposure is stored as alternate.png.
                original = trace.get('alternate')
                require(trace.get('recapture') == 'confirmed' and isinstance(original, dict)
                        and original.get('source_file') == alternate.name and alternate.is_file(),
                        'Incomplete D435i recapture')
                raw = alternate.read_bytes()
                require(sha256(raw).hexdigest() == original.get('sha256'), 'Invalid D435i recapture checksum')
                previous = _d435i_frame(original, raw, previous)
            previous = _d435i_frame(trace, image, previous)
        result = trace['result']
        if not i:
            require((result['part_type'], result['verdict'], result['fail_code']) == ('UNKNOWN', 'NONE', 'NONE'),
                    'Invalid empty-stop inspection')
        else:
            # Python fields are double precision until InspectPart is serialized.
            for key in ('glare_pixel_ratio', 'pick_x_m', 'pick_y_m', 'pick_z_m'):
                result[key], = unpack('f', pack('f', result[key]))
            require(result == data['cycles'][i-1]['response'], 'Vision result differs from central record')


def audit(folder, *, snapshot=None, next_run_id=None, cycles=None, live=False):
    """Reconcile a clean trial offline. Never use log-derived counts to select a slot."""
    rows, events = _records(folder, live=live, strict=cycles is not None)
    capacity = CFG['system']['tray_capacity']
    orders, trays, completed, picks = {}, {}, [], []
    active = inspected = terminal = None
    # Loading can overlap a transfer, but B's single AMR cannot claim two slots at once.
    # SLOT_CLAIMED_FULL may precede the TRAY_FULL log write.
    in_transit = None
    for e in events:
        run, name, meta = e['run_id'], e['event'], e['meta']
        if name in CYCLE_STATES:
            require(e['state'] == CYCLE_STATES[name], 'Unexpected controller state for '+name)
        if name == 'ACTION_MOVE_PLACE':
            require(terminal is not None and e['state'] == 'PLACE_'+picks[-1][2],
                    'Unexpected controller place state')
        if name == 'WORK_ORDER_APPLIED':
            require(not trays and inspected is None and terminal is None,
                    'Order changed before previous trays returned')
            require(run and run not in orders and meta['tray_capacity'] == capacity,
                    'Duplicate order or unexpected capacity')
            orders[run] = meta['target_part_type']
            active = run
        elif name == 'INSPECT_DONE':
            require(run == active and inspected is None and terminal is None
                    and meta['verdict'] in ('OK', 'NG'), 'Unexpected inspection')
            inspected = meta
        elif name == 'PICK_PLACE_START':
            require(run == active and inspected is not None, 'Missing inspection for pick')
            slot, idx = meta['target_slot'], meta['pocket_idx']
            part = inspected['part_type']
            load = inspected['verdict'] == 'OK' and part == orders[run]
            # The feed event carries a provisional slot even for a rejected part.
            require(type(idx) is int, 'Invalid pocket index')
            terminal = 'CYCLE_COMPLETE'
            if load:
                require(slot in ('SLOT_A', 'SLOT_B'), 'Good part sent to rejection')
                tray = trays.setdefault(slot, dict(run=run, pockets=[], full=False, steps=[]))
                require(tray['run'] == run and idx == len(tray['pockets']) and idx < capacity,
                        'Repeated or missing pocket in '+slot)
                tray['pockets'].append(idx)
                if idx == capacity-1:
                    terminal = 'CYCLE_COMPLETE_SWITCH_SLOT'
            else:
                require((slot, idx) == ('NG_ZONE', -1), 'Unexpected reject destination')
            picks.append((run, part, 'OK' if load else 'NG', slot, idx))
            inspected = None
        elif name in ('CYCLE_COMPLETE', 'CYCLE_COMPLETE_SWITCH_SLOT'):
            require(run == active and name == terminal, 'Missing or unexpected cycle completion')
            terminal = None
        elif name == 'TRAY_FULL' or name in TRANSFER:
            slot = meta['slot']
            tray = trays.get(slot)
            require(tray and tray['run'] == run and len(tray['pockets']) == capacity,
                    'Wrong order or incomplete tray for '+slot)
            if name == 'TRAY_FULL':
                require(not tray['full'] and meta['count'] == capacity, 'Invalid full tray event')
                tray['full'] = True
            else:
                if name == 'SLOT_CLAIMED_FULL':
                    require(in_transit is None, 'Overlapping AMR transfers')
                    in_transit = slot
                require(in_transit == slot and e['state'] == TRANSFER[name],
                        'Unexpected batch slot or state for '+name)
                if name == 'MOVING_TO_DROPOFF':
                    require(meta.get('dropoff_mode') == 'timer', 'Expected simulated timer unloading')
                tray['steps'].append(name)
                if name == 'BATCH_COMPLETE':
                    require(tray['full'] and tray['steps'] == list(TRANSFER), 'Incomplete transfer for '+slot)
                    completed.append((run, orders[run], 'OK', meta['total_ms']))
                    in_transit = None
                    del trays[slot]

    require(not trays and terminal is None and inspected is None and completed
            and {b[0] for b in completed} == set(orders), 'Missing order, cycle or tray return')
    cycle_rows = [r for r in rows if r['record_type'] == 'CYCLE']
    check_completions(events, cycle_rows)
    require([(r['run_id'], r['part_type'], r['verdict']) for r in cycle_rows]
            == [p[:3] for p in picks], 'CYCLE rows disagree with inspection or routing')
    batches = [r for r in rows if r['record_type'] == 'BATCH']
    require([(r['run_id'], r['part_type'], r['verdict'], int(r['total_ms'])) for r in batches]
            == completed, 'BATCH rows disagree with original orders or returns')
    _check_docks(rows, events)
    require(next_run_id not in orders, 'Order number already used in this trial')
    loaded = sum(p[2] == 'OK' for p in picks)
    if snapshot is not None:
        _check_snapshot(snapshot, active, cycle_rows, batches, loaded)
    if cycles is not None:
        require(len(cycles) == len(picks), 'Incomplete action evidence')
        for item, (run, part, verdict, slot, idx) in zip(cycles, picks, strict=True):
            require((item['run_id'], item['part'], item['target'], item['slot'], item['pocket'])
                    == (run, part, orders[run], slot, idx) and item['action']['success'] is True
                    and item['action']['fail_code'] == 'NONE', 'Action disagrees with controller')
        # The two workers can interleave. Transfer order was verified per slot above.
        _compare_actions([e for e in events if e['event'] not in TRANSFER], cycle_rows, cycles)
    return dict(orders=len(orders), loaded=loaded, batches=len(batches))


def _boundary_state(master, initial):
    cycle = master._orchestrator
    state = master._merge_snapshot(cycle.state_snapshot())
    empty = dict(fsm='READY_EMPTY', count=0, capacity=CFG['system']['tray_capacity'])
    expected = not initial  # A subsequent order needs a running, paused cycle.
    require(not hasattr(master, 'transport_parked') and master._batch_fsm.active_slot is None
            and state.get('batch_active') is False and state.get('interrupted_slots') == []
            and cycle.running is expected and cycle.paused is expected
            and not cycle.estop_latched and not cycle.batch_paused
            and state['cell_state'] == 'IDLE' and state['amr_state'] == 'WAIT_TRAY'
            and state['corridor_locked_by'] is None and state['last_fail_code'] == 'NONE'
            and state['fail_event_seq'] == 0 and state['mode'] == 'sim' and state['exp_tag'] == 'dev_test'
            and state['slots'] == dict(SLOT_A=empty, SLOT_B=empty),
            'Need idle startup or paused CYCLE and all previous trays returned')
    return state


def require_order_boundary(master, folder, *, initial=False, next_run_id=None):
    """Read B twice so a change during file checks cannot authorize a test order."""
    state = _boundary_state(master, initial)
    if initial:
        counts = state['counters']
        check_counts(counts)
        events = folder/'events.jsonl'
        with (folder/'runs.csv').open(newline='') as stream:
            require(list(csv.reader(stream)) == [COLUMNS] and
                    (not events.exists() or not events.stat().st_size) and
                    all(counts[key] == 0 for key in ('ok_total', 'ng_total', 'batches_done')),
                    'Expected a fresh trial with no previous orders')
        report = dict(orders=0, loaded=0, batches=0)
    else:
        report = audit(folder, snapshot=state, next_run_id=next_run_id, live=True)
    current = _boundary_state(master, initial)
    require(current['run_id'] == state['run_id'] and current['counters'] == state['counters'],
            'Controller changed during order check')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='B controller directory with events.jsonl and runs.csv')
    parser.add_argument('--trial', type=Path, help='Also verify the automatic trial snapshot and actions')
    args = parser.parse_args()
    try:
        if args.trial:
            data = json.loads(args.trial.read_text())
            if data.get('passed') is not True:
                # A failed trial may have no final image export or snapshot.
                # Read its central records for diagnosis, never mark it successful.
                audit(args.folder)
                raise ValueError('Incomplete automatic trial')
            require(data['controller_scope'] == 'automatic_ros_mock_transport' and data['passed'] is True
                    and isinstance(data.get('controller_snapshot'), dict), 'Expected a completed automatic trial')
            images = args.trial.resolve().parent.parent/Path(data['images']).name
            require(images.name.startswith('inspect-') and not images.is_symlink(), 'Invalid image folder')
            check_images(images, data)
            report = audit(args.folder, snapshot=data['controller_snapshot'], cycles=data['cycles'])
        else:
            report = audit(args.folder)
        print(json.dumps(report))
    except (ValueError, OSError, KeyError, TypeError, OverflowError, AttributeError) as exc:
        parser.exit(1, f'Order check failed: {exc}\n')
