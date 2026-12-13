"""Check controller-owned logs against actual Jetson responses, ROS goals and Gazebo."""
import argparse
import csv
import json
from pathlib import Path

from audit_mixed_hil import audit, check_retention
from audit_trial import check
from bearing_workcell.settings import CFG

COLUMNS = ('run_id,exp_tag,jig_ver,mode,record_type,part_type,verdict,total_ms,handover_wait_ms,'
           'recovery_ms,place_err_mm,dock_pos_err_mm,dock_yaw_err_deg,fail_code,timestamp').split(',')
KEYS = set('timestamp run_id exp_tag jig_ver mode state event step_ms fail_code meta'.split())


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
          and int(row['total_ms']) >= max(cycle['feed_ms'], action['step_ms']),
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
    if last:
        check(end['meta']['count'] == CFG['system']['tray_capacity'] and end['meta']['slot'] == cycle['slot'],
              'Incorrect tray-full event')


def central(trial, data):
    cycles = data['cycles']
    check(data.get('team_controller') is True and len(cycles) == 18, 'Incomplete controller trial')
    with (trial/'central/runs.csv').open(newline='') as stream:
        reader = csv.DictReader(stream)
        rows = list(reader)
        check(reader.fieldnames == COLUMNS and len(rows) == len(cycles)
              and all(None not in r and None not in r.values() for r in rows), 'Invalid central CSV')
    events = [json.loads(line) for line in (trial/'central/events.jsonl').read_text().splitlines()]
    check(all(KEYS <= e.keys() and isinstance(e['meta'], dict) for e in events), 'Invalid event schema')
    check(all(e['exp_tag'] == 'dev_test' and e['mode'] == 'sim' and e['fail_code'] == 'NONE'
              and e['jig_ver'] == CFG['system']['jig_ver'] for e in events+rows), 'Unexpected test profile or fault')
    orders = [e for e in events if e['event'] == 'WORK_ORDER_APPLIED']
    check(len(orders) == 2 and len({e['run_id'] for e in orders}) == 2, 'Expected two unique orders')
    for c in cycles:
        order = orders[c['batch']]
        check(order['run_id'] == c['run_id'] and order['meta']['target_part_type'] == c['target'],
              'Wrong work order')
    transitions = [e for e in events if e['event'] not in
                   ('WORK_ORDER_APPLIED', 'OPERATOR_PAUSE', 'OPERATOR_RESUME', 'OPERATOR_START')]
    check(transitions[-1]['event'] == 'WAIT_SLOT_ENTER' and transitions[-1]['state'] == 'WAIT_AVAILABLE_SLOT',
          'Did not stop on two full trays')
    cursor = 0
    for cycle, row in zip(cycles, rows, strict=True):
        length = 7 if cycle['pocket'] == CFG['system']['tray_capacity']-1 else 6
        compare_cycle(cycle, row, transitions[cursor:cursor+length])
        cursor += length
    check(cursor == len(transitions)-1, 'Unexpected additional command')
    good = [f"ut_{c['part']}_{c['serial']}" for c in cycles if c['slot'] != 'NG_ZONE']
    check_retention(data['final_retention_mm'], good, 'final')
    return dict(controller_cycles=len(rows), controller_events=len(events), orders=len(orders),
                max_cycle_ms=max(int(r['total_ms']) for r in rows),
                wrong_size_ok=sum(c['slot'] == 'NG_ZONE' and c['response']['verdict'] == 'OK' for c in cycles),
                max_final_error_mm=max(data['final_retention_mm'].values()), final_state=transitions[-1]['state'])


if __name__ == '__main__':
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
