"""Verify a complete 6 x 608ZZ Jetson + PickPlace run offline. No ROS or hardware access."""
import argparse
from collections import Counter
import json
from math import dist, isfinite
from pathlib import Path
import sys
from typing import NamedTuple

import yaml

if __name__ == '__main__':
    # Allow offline review from a source checkout without a ROS installation.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bearing_workcell.evidence import read_records


def check(condition, message):
    if not condition:
        raise ValueError(message)


def audit_fit(row, bench, part, idx, stage):
    """Reject nominally successful traces outside the individual pocket limits."""
    spec = '608ZZ' if part == 'DUMMY_608' else part
    gap = (bench['tray']['pocket_diameter_m']-bench['bearings'][spec][1])*500
    entry = stage == 'before_detach'
    ref = 1000*bench['handoff']['drop_clearance_m'] if entry else 0.
    radial = row['radial_mm']
    check(row['idx'] == idx and row['part_type'] == part and row['stage'] == stage
          and row['accepted'] is True and gap > 0 and abs(row['gap_mm']-gap) < 1e-9
          and abs(row['reference_z_mm']-ref) < 1e-9
          and 0 <= radial and (radial < gap-1e-9 if entry else radial <= gap+1e-9)
          and abs(row['dz_mm']) <= 1000*bench['handoff']['seat_z_tolerance_m'],
          'Pocket clearance or height mismatch')


class RecordedLayout(NamedTuple):
    pockets: tuple
    contact_m: float
    legacy: bool


def recorded_layout(bench):
    """Reconstruct the moving fixture from the run snapshot, without loading ROS."""
    tray = bench['tray']
    axes = ('suction_col_pitch_m', 'suction_row_pitch_m')
    legacy = any(key in tray for key in axes)
    if legacy:
        check(all(key in tray for key in axes), 'Incomplete archived suction pitch')
        dx, dy = (tray[key] for key in axes)
        contact = tray['height_m']
    else:
        dx = dy = bench['pocket_pitch_m']
        check('handle_contact_m' in tray, 'Missing team handle datum')
        contact = tray['handle_contact_m']
        check(contact > tray['height_m'] > 0, 'Handle datum must be above the tray body')
    check(all(isfinite(v) and v > 0 for v in (dx, dy, contact)), 'Invalid recorded tray layout')
    centres = tuple((col * dx, row * dy) for row in (-.5, .5) for col in (-1, 0, 1))
    return RecordedLayout(centres, contact, legacy)


def check_handover_poses(poses, bench, slot, deck, before):
    """Check planned world coordinates separately from simulated tracking errors."""
    layout = recorded_layout(bench)
    tolerance = bench['handoff']['pad_tolerance_m']
    lift = bench['handoff']['lift_m']
    start = before if layout.legacy else slot
    touch = [*start[:2], start[2] + layout.contact_m]
    drop = [*deck[:2], deck[2] + layout.contact_m]
    # Archived suction trials crossed the cell at a single deck-based height.
    top = [*start[:2], (drop if layout.legacy else touch)[2] + lift]
    over = [*deck[:2], drop[2] + lift]
    stages = ['park', 'approach', 'touch_pad', 'lift', 'above_deck', 'deck_contact', 'retreat']
    check([p['stage'] for p in poses] == stages, 'Missing measured Dobot poses')
    for pose, goal in zip(poses, (None, top, touch, top, over, drop, over)):
        if goal is not None:
            check(dist(pose['goal_m'], goal) <= 1e-8, 'Wrong simulated handover waypoint')
        check(dist(pose['goal_m'], pose['cup_m']) <= tolerance, 'Tool missed waypoint')
        if pose['stage'] in ('touch_pad', 'lift', 'above_deck', 'deck_contact'):
            tray_top = list(pose['tray_m'])
            tray_top[2] += layout.contact_m
            check(dist(pose['cup_m'], tray_top) <= tolerance, 'Tray did not follow tool')


def audit_dobot(folder, cfg, bench, transfer, handoff, actions, poses):
    fixture = bench['handoff']
    offsets = cfg['workspace_offsets_m']
    slot = offsets['slot_a_origin']
    dock = offsets['tb3_dock_deck']
    expected_mm = [1000*(end-start) for start,end in zip(slot, dock)]
    tolerance_mm = 1000 * fixture['pad_tolerance_m']
    check(handoff.get('method') == 'dobot_hil', 'Mismatched Dobot handoff method')
    check(len(actions) == 1, 'Expected one Dobot handover action')
    action = actions[0]
    check(action['command'] == 'LOAD_TO_AMR' and action['target_slot'] == 'SLOT_A',
          'Unexpected Dobot goal')
    check(action['status'] == 4 and action['result']['success'] is True
          and action['result']['fail_code'] == 'NONE', 'Dobot handover failed')
    check(action['feedback'] == ['APPROACH_TRAY', 'GRASP_TRAY', 'TRANSFER', 'RELEASE_TRAY'],
          'Missing Dobot handover phase')
    check(0 < action['result']['step_ms'] < cfg['timeouts_ms']['handover_action'],
          'Dobot action duration')
    before, after = transfer['tray_before_m'], transfer['tray_after_m']
    slot_world = [slot[0], slot[1], offsets['table_height_abs'] + slot[2]]
    dock_world = [dock[0], dock[1], offsets['table_height_abs'] + dock[2]]
    check(dist(before, slot_world) <= fixture['pad_tolerance_m'], 'Tray missed slot target')
    delta_mm = [1000*(b-a) for a,b in zip(before, after)]
    check(dist(transfer['deck_target_m'], dock_world) <= 1e-8, 'Wrong dock target')
    check(dist(after, dock_world) <= fixture['pad_tolerance_m'], 'Tray missed deck target')
    check(dist(transfer['expected_delta_mm'], expected_mm) <= 1e-5
          and dist(transfer['delta_mm'], delta_mm) <= 1e-4
          and dist(delta_mm, expected_mm) <= tolerance_mm, 'Wrong dock transfer')
    check(transfer['retention_released'] is True and transfer['cup_clearance_m'] > 0,
          'Dobot failed to release/retract')
    errors = transfer['part_error_mm']
    check(len(errors) == cfg['system']['tray_capacity']
          and all(0 <= err <= fixture['part_tolerance_m']*1000 for err in errors), 'Dobot tray retention')
    check_handover_poses(poses, bench, slot_world, dock_world, before)
    commands = json.loads((folder/'dobot-commands.json').read_text())
    check(isinstance(commands, list) and len(commands) == action['motor_commands'] > 0,
          'Dobot motor command evidence')
    motor_limits = yaml.safe_load((folder/'hardware.yaml').read_text())['magician']['joint_deg']
    check(all(a['t_s'] <= b['t_s'] for a,b in zip(commands,commands[1:])), 'Dobot command time order')
    for cmd in commands:
        check(len(cmd['target_m'])==3 and len(cmd['relative_joint_rad'])==5 and len(cmd['motor_deg'])==4
              and all(lo <= angle <= hi for angle,(lo,hi) in zip(cmd['motor_deg'],motor_limits)),
              'Dobot motor limit/dimensions')
        check(all(isfinite(v) for k in ('target_m', 'motor_deg', 'relative_joint_rad') for v in cmd[k]),
              'Invalid Dobot command')


def audit(folder):
    rows = read_records(folder, 'telemetry')
    bench = yaml.safe_load((folder/'bench.yaml').read_text())
    cfg = yaml.safe_load((folder/'config.yaml').read_text())
    limits = cfg['timeouts_ms']
    fixture = bench['handoff']
    check(rows and rows[-1]['phase'] == 'PASS', 'No final success record')
    check(all(a['t_ms'] <= b['t_ms'] for a, b in zip(rows, rows[1:])), 'Non-monotonic trace')
    check(not any(r['phase']=='failed' for r in rows), 'Failure recorded')
    n = cfg['system']['tray_capacity']
    check(n == 6, 'Expected six pockets')
    def select(stage):
        return [r for r in rows if r['phase']==stage]
    def actions(stage):
        records = select(stage)
        check([r['idx'] for r in records] == list(range(n)), 'Missing, duplicate or unordered '+stage)
        return records
    feeds = actions('DONE')
    vision = actions('Jetson')
    arm = actions('PickPlace')
    targets = actions('APPROACH_PICK')
    layout = recorded_layout(bench)
    sx, sy, sz = cfg['workspace_offsets_m']['slot_a_origin']
    centre_z = sz + bench['tray']['floor_m'] + bench['bearings']['608ZZ'][2]/2
    for target, (dx, dy) in zip(targets, layout.pockets):
        check(dist(target['target_m'], (sx+dx, sy+dy, centre_z)) < 1e-7,
              'PickPlace target differs from recorded tray layout')
    seats = actions('RELEASE')
    if 'seat_z_tolerance_m' in fixture:
        fits = select('PocketFit')
        check(len(fits) == 2*n, 'Missing moving tray clearance checks')
        for i in range(n):
            before, after = fits[2*i:2*i+2]
            audit_fit(before, bench, '608ZZ', i, 'before_detach')
            audit_fit(after, bench, '608ZZ', i, 'after_retract')
            check(targets[i]['t_ms'] <= before['t_ms'] <= seats[i]['t_ms'] <= after['t_ms']
                  <= arm[i]['t_ms'], 'Pocket measurement order')
    datums = select('TrayDatum')
    if datums:
        stages = ('before_lower', 'after_detach', 'after_retract')
        if any(row['stage'] in ('at_entry', 'before_detach') for row in datums):
            stages = ('before_lower', 'at_entry', 'before_detach', 'after_detach', 'after_retract')
            lowered = actions('MOVE_PLACE')
            gap = (bench['tray']['pocket_diameter_m'] - bench['bearings']['608ZZ'][1])/2
            for row in datums:
                if row['stage'] == 'before_detach':
                    actual = lowered[row['idx']]['actual_world_m']
                    check(dist(actual[:2], row['datum_world_m'][:2]) < gap, 'Part outside pocket')
        check([(row['idx'], row['stage']) for row in datums] ==
              [(i, stage) for i in range(n) for stage in stages], 'Incomplete tray datum sequence')
        for row in datums:
            target = list(targets[row['idx']]['target_m'])
            target[2] += cfg['workspace_offsets_m']['table_height_abs']
            error_mm = 1000 * dist(target, row['datum_world_m'])
            check(abs(error_mm - row['error_mm']) < 1e-6, 'Tray datum error does not match position')
            check(error_mm <= 1000 * fixture['pad_tolerance_m'], 'Pocket left the tray nest')
    verify = select('verify')
    check(len(verify)==2*n and [r['idx'] for r in verify]==list(range(n))*2, 'Incomplete optical check')
    check(all(0 <= r['optical_mm'] <= 1000*fixture['part_tolerance_m'] for r in verify), 'Optical offset')
    for i,(f,v,g,a,r) in enumerate(zip(feeds,vision,targets,arm,seats)):
        obs = v['response']
        check(f['t_ms'] <= v['t_ms'] <= g['t_ms'] <= r['t_ms'] <= a['t_ms'], 'Cycle order')
        check(a['t_ms'] < feeds[i+1]['t_ms'] if i<n-1 else True, 'Overlapping cycles')
        check((obs['part_type'],obs['verdict'],obs['fail_code'])==('608ZZ','OK','NONE'), 'Unexpected verdict')
        check(0 <= obs['glare_pixel_ratio'] <= cfg['vision']['glare_threshold'], 'Excessive glare')
        check(dist([obs['pick_'+k+'_m'] for k in 'xyz'],g['detected_m']) < 1e-6, 'Pose mismatch')
        check(a['success'] and a['fail_code']=='NONE', 'PickPlace failure')
        check(a['feedback']==['APPROACH_PICK','GRASP','MOVE_PLACE','RELEASE'], 'Missing phase')
        seat_rows = [row for row in select('JetsonSeat') if row['idx'] == i and row.get('timing') == 'before_result']
        if select('SeatVerificationReady'):
            check(len(seat_rows) == 1 and rows.index(seat_rows[0]) < rows.index(a), 'Missing in-action seating result')
            optical = seat_rows[0]['place_err_mm']
        else:
            check(not seat_rows, 'Missing seating worker startup')
            optical = verify[i]['optical_mm']
        check(abs(a['place_err_mm']-optical) < .001, 'Result differs from camera')
        check(not f.get('recovered'), 'Full fresh-feed audit cannot time a recovered DONE')
        check(0 <= r['centre_err_mm'] <= fixture['part_tolerance_m']*1000, 'Model centre error')
        for sample, key in [(f,'conveyor_step'),(obs,'inspect_service'),(a,'pick_place_action')]:
            check(0 < sample['step_ms'] < limits[key], 'Time limit '+key)
        check(len(r['joints_rad'])==6 and all(map(isfinite, r['joints_rad'])), 'Invalid joint data')
        for image in [f'inspect-{i}.png', f'seated-{i}.png']:
            check((folder/image).is_file(), 'Missing '+image)
    check(Counter(x['joint'] for x in select('joint_request'))==
          Counter(x['joint'] for x in select('joint_complete')), 'Outstanding joint request')
    moved = select('transfer')
    check(len(moved)==1 and len(select('handoff'))==1, 'Missing handoff')
    check(moved[0]['t_ms']-select('handoff')[0]['t_ms'] < limits['handover_action'], 'Handoff timeout')
    transfer = moved[0]
    if not layout.legacy:
        check(transfer.get('virtual_grip') is True and select('handoff')[0].get('virtual_grip') is True,
              'Missing virtual grip evidence')
    if transfer.get('method') == 'dobot_hil':
        audit_dobot(folder, cfg, bench, transfer, select('handoff')[0], select('DobotHandover'), select('DobotPose'))
    else:
        check(dist(transfer['delta_mm'], [-1000*fixture['transport_m'], 0, 1000*fixture['lift_m']])
              <= fixture['pad_tolerance_m']*1000, 'Transport mismatch')
    return dict(run=folder.name, total_ms=rows[-1]['t_ms'],
                simulated_contact='legacy_suction' if layout.legacy else 'virtual_handle',
                contact_above_support_mm=layout.contact_m*1000,
                feed_ms=[r['step_ms'] for r in feeds], inspect_ms=[r['response']['step_ms'] for r in vision],
                action_ms=[r['step_ms'] for r in arm], arm_ms=[r['step_ms'] for r in seats],
                release_mm=[round(r['place_err_mm'],3) for r in arm],
                final_mm=[round(r['optical_mm'],3) for r in verify[n:]],
                tray_delta_mm=moved[0]['delta_mm'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('trial', type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(audit(args.trial), ensure_ascii=False))
    except (KeyError, ValueError, OSError) as error:
        parser.error(str(error))
