"""Check controller-owned logs against actual Jetson responses, ROS goals and Gazebo."""
import argparse
import csv
import json
from pathlib import Path
from math import isfinite

from audit_trial import check
from bearing_workcell.settings import CFG
from controller_log import COLUMNS, KEYS, SCOPE, check_counts, idle_abort, timestamp


def check_completions(events, rows):
    """B added all three destination fields together. A trial uses one schema throughout."""
    fields = {'target_slot', 'pocket_idx', 'place_err_mm'}
    ends = [e['meta'] for e in events if e['event'] in ('CYCLE_COMPLETE', 'TRAY_FULL')]
    goals = [e['meta'] for e in events if e['event'] == 'PICK_PLACE_START']
    check(len(ends) == len(goals) == len(rows), 'Missing completion or pick evidence')
    if not any(fields.intersection(meta) for meta in ends):
        return  # Complete legacy recording.
    for meta, goal, row in zip(ends, goals, rows, strict=True):
        error = meta.get('place_err_mm')
        check(fields <= meta.keys() and meta['target_slot'] == goal.get('target_slot')
              and type(meta['pocket_idx']) is int and meta['pocket_idx'] == goal.get('pocket_idx')
              and type(error) in (int, float) and isfinite(error) and error >= 0
              and format(error, '.3f') == row['place_err_mm'],
              'Incomplete or inconsistent controller completion metadata')


def compare_cycle(cycle, row, events):
    """Use the issued action destination, never the provisional pre-feed slot."""
    result, action = cycle['response'], cycle['action']
    run = cycle['run_id']
    ng = cycle['slot'] == 'NG_ZONE'
    expected = 'NG' if ng else 'OK'
    last = cycle['pocket'] == CFG['system']['tray_capacity']-1
    check(row['record_type'] == 'CYCLE' and row['part_type'] == cycle['part']
          and row['verdict'] == expected and row['run_id'] == run and row['fail_code'] == 'NONE'
          and row['place_err_mm'] == format(action['place_err_mm'], '.3f')
          and int(row['total_ms']) >= cycle['feed_ms'] + result['step_ms'] + action['step_ms'],
          'Central summary disagrees with cycle '+str(cycle['serial']))
    check(all(r['run_id'] == run for r in events), 'Work order changed during a cycle')
    required = ['CONVEYOR_STEP_DONE', 'INSPECT_START', 'INSPECT_DONE', 'PICK_PLACE_START', 'ACTION_MOVE_PLACE']
    required += ['TRAY_FULL', 'CYCLE_COMPLETE_SWITCH_SLOT'] if last else ['CYCLE_COMPLETE']
    check([e['event'] for e in events] == required, 'Missing or repeated controller transition')
    feed, _, inspected, pick, move = events[:5]
    check(feed['step_ms'] == cycle['feed_ms'], 'Conveyor timing mismatch')
    meta = inspected['meta']
    check(inspected['step_ms'] == result['step_ms'] and meta['verdict'] == result['verdict']
          and meta['part_type'] == result['part_type'] and meta['glare_pixel_ratio'] == result['glare_pixel_ratio']
          and meta['pick_xyz'] == [result[k] for k in ('pick_x_m', 'pick_y_m', 'pick_z_m')],
          'Unexpected inspection data')
    check(pick['meta']['target_slot'] == cycle['slot'] and pick['meta']['pocket_idx'] == cycle['pocket']
          and move['state'] == 'PLACE_'+expected, 'Controller destination mismatch')
    end = events[5]
    check(end['step_ms'] == action['step_ms'], 'Controller action timing mismatch')
    if 'place_err_mm' in end['meta']:
        check(end['meta']['place_err_mm'] == action['place_err_mm'],
              'Controller completion disagrees with pick result')
    if last:
        check(end['meta']['count'] == CFG['system']['tray_capacity'] and end['meta']['slot'] == cycle['slot'],
              'Incorrect tray-full event')


def check_boundary(snapshot, cycles, pause):
    capacity = CFG['system']['tray_capacity']
    full = dict(fsm='FULL_WAIT', count=capacity, capacity=capacity)
    counts = snapshot['counters']
    check_counts(counts, cycles)
    check(snapshot['run_id'] == cycles[-1]['run_id'] and snapshot['mode'] == 'sim'
          and snapshot['exp_tag'] == 'dev_test' and timestamp(snapshot) >= timestamp(pause)
          and snapshot['cell_state'] == 'WAIT_AVAILABLE_SLOT' and snapshot['amr_state'] == 'WAIT_TRAY'
          and snapshot['corridor_locked_by'] is None and snapshot['last_fail_code'] == 'NONE'
          and snapshot['fail_event_seq'] == 0 and snapshot['slots'] == dict(SLOT_A=full, SLOT_B=full)
          and counts['ok_total'] == 2*capacity and counts['ng_total'] == len(cycles)-2*capacity
          and counts['batches_done'] == 0, 'Expected two stationary full trays and no logistics')


def check_sequence(events, cycles, rows, *, fixed, resume_target):
    """Consume every command at its issue point, including the final wait before PAUSE."""
    cursor = 0

    def take(name, state, **meta):
        nonlocal cursor
        check(cursor < len(events), 'Missing '+name)
        row = events[cursor]
        check(row['run_id'] == cycle['run_id'] and row['event'] == name and row['state'] == state
              and row['step_ms'] == 0 and row['meta'] == meta, 'Unexpected controller event at '+str(cursor))
        cursor += 1

    capacity = CFG['system']['tray_capacity']
    # Early controller fixtures paused ALL. Never mix targets or accept ALL on current runs.
    pause_target = 'CYCLE'
    if not fixed and any(e['event'] == 'OPERATOR_PAUSE' and e['meta'].get('target_fsm') == 'ALL'
                         for e in events):
        pause_target = 'ALL'
    for i, (cycle, row) in enumerate(zip(cycles, rows, strict=True)):
        if i == 0 or cycles[i-1]['batch'] != cycle['batch']:
            take('WORK_ORDER_APPLIED', 'IDLE', target_part_type=cycle['target'], tray_capacity=capacity)
        take('OPERATOR_RESUME' if i else 'OPERATOR_START', 'IDLE',
             target_fsm=resume_target if i else 'ALL', note='dev_test Gazebo')
        transitions = events[cursor:cursor+4]
        cursor += 4
        if i < len(cycles)-1:
            take('OPERATOR_PAUSE', 'PICK', target_fsm=pause_target, note='dev_test Gazebo')
        length = 3 if cycle['pocket'] == capacity-1 else 2
        transitions += events[cursor:cursor+length]
        compare_cycle(cycle, row, transitions)
        states = ['IDLE', 'INSPECT', 'INSPECT', 'PICK', 'PLACE_'+row['verdict']]
        if length == 3:
            states.append('TRAY_FULL_EVENT')
        check([e['state'] for e in transitions] == states+['IDLE']
              and timestamp(transitions[4]) <= timestamp(row) <= timestamp(transitions[5]),
              'Invalid cycle state or summary time')
        cursor += length
    take('WAIT_SLOT_ENTER', 'WAIT_AVAILABLE_SLOT')
    take('OPERATOR_PAUSE', 'WAIT_AVAILABLE_SLOT', target_fsm=pause_target, note='dev_test Gazebo')
    check(cursor == len(events), 'Unexpected additional event')


def central(trial, data, *, live=False):
    from audit_mixed_hil import check_retention, retention_evidence

    cycles = data['cycles']
    check(data.get('team_controller') is True and len(cycles) == 18, 'Incomplete controller trial')
    with (trial/'central/runs.csv').open(newline='') as stream:
        reader = csv.DictReader(stream)
        rows = list(reader)
        check(reader.fieldnames == COLUMNS and len(rows) == len(cycles)
              and all(None not in r and None not in r.values() for r in rows), 'Invalid central CSV')
    raw = (trial/'central/events.jsonl').read_text()
    check(raw.endswith('\n'), 'Incomplete controller log')
    events = [json.loads(line) for line in raw.splitlines()]
    check(len(events) >= 2 and all(isinstance(e, dict) and KEYS <= e.keys() and isinstance(e['meta'], dict)
          and type(e['step_ms']) is int and e['step_ms'] >= 0 for e in events), 'Invalid event schema')
    check(all(e['exp_tag'] == 'dev_test' and e['mode'] == 'sim'
              and e['jig_ver'] == CFG['system']['jig_ver'] for e in events+rows), 'Unexpected test profile')
    times = [timestamp(e) for e in events]
    check(times == sorted(times), 'Reversed controller clock')
    fixed = data.get('controller_scope') == SCOPE
    check(fixed or ('controller_scope' not in data and 'controller_snapshot' not in data and not live),
          'Unknown controller scope')
    if fixed:
        snapshot = data['controller_snapshot']
        if not live:
            end = events.pop()
            check(idle_abort(end, 'NODE_SHUTDOWN') and end['run_id'] == cycles[-1]['run_id']
                  and timestamp(end) >= timestamp(snapshot), 'Missing or invalid idle shutdown')
        check_boundary(snapshot, cycles, events[-1])
    check(all(e['fail_code'] == 'NONE' for e in events+rows), 'Unexpected controller fault')
    check_completions(events, rows)
    check(all(r['recovery_ms'] == r['handover_wait_ms'] == '0' and r['dock_pos_err_mm'] == r['dock_yaw_err_deg'] == ''
              for r in rows), 'Unexpected recovery or docking data')
    orders = [e for e in events if e['event'] == 'WORK_ORDER_APPLIED']
    check(len(orders) == 2 and len({e['run_id'] for e in orders}) == 2, 'Expected two unique orders')
    for c in cycles:
        order = orders[c['batch']]
        check(order['run_id'] == c['run_id'] and order['meta']['target_part_type'] == c['target'],
              'Wrong work order')
    # Pre-PR #5 recordings used RESUME ALL. Only replay their original scope offline.
    if 'resume_target' in data:
        check(fixed and data['resume_target'] == 'CYCLE', 'Invalid resume target')
    else:
        check(not live, 'Missing live resume target')
    check_sequence(events, cycles, rows, fixed=fixed, resume_target=data.get('resume_target', 'ALL'))
    good = [f"ut_{c['part']}_{c['serial']}" for c in cycles if c['slot'] != 'NG_ZONE']
    evidence = retention_evidence(data)
    check_retention(data['final_retention_mm'], good, 'final', seated=data.get('final_seated_delta_mm'),
                    require_xyz=evidence == 'fixed_pocket_xyz')
    return dict(controller_cycles=len(rows), controller_events=len(events), orders=len(orders),
                controller_scope=data.get('controller_scope', 'legacy'), shutdown_observed=fixed and not live,
                max_cycle_ms=max(int(r['total_ms']) for r in rows),
                wrong_size_ok=sum(c['slot'] == 'NG_ZONE' and c['response']['verdict'] == 'OK' for c in cycles),
                retention_evidence=evidence, max_final_error_mm=max(data['final_retention_mm'].values()),
                final_state=events[-1]['state'])


if __name__ == '__main__':
    from audit_mixed_hil import audit

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path)
    parser.add_argument('board', type=Path)
    parser.add_argument('--weights', type=Path, default=Path('logs/dev/models/sim-mark-v1.pt'))
    args = parser.parse_args()
    report = audit(args.trial, args.board, args.weights)
    data = json.loads((args.trial/'mixed.json').read_text())
    report.update(central(args.trial, data))
    if 'mock_logistics' in data or (args.trial/'mock_transport').exists():
        from batch_probe import audit_batches
        report.update(audit_batches(args.trial, data))
    print(json.dumps(report, indent=2, allow_nan=False))
    if not report['passed']:
        raise SystemExit(1)
