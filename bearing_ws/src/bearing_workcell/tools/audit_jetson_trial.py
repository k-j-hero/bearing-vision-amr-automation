"""Offline cross-check of one Gazebo batch against the original files copied from Jetson."""
import argparse
from collections import defaultdict
from hashlib import sha256
import json
from math import dist, isclose
from pathlib import Path
from types import SimpleNamespace
from uuid import UUID

import cv2
import numpy as np
import yaml

from audit_trial import audit, check, recorded_layout
from archive_projection import ArchivedTopView
from verify_seating import file_frame
from bearing_workcell.arm import joint_limits
from bearing_workcell.hil_plan import urdf_digest, verify_solution
from bearing_workcell.inspection import INSPECT_TARGET_MS, estimate, marker_center, measure_ring
from bearing_workcell.evidence import read_records, source_filename
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.tray import pockets


WIRE_FLOATS = ('glare_pixel_ratio', 'pick_x_m', 'pick_y_m', 'pick_z_m')


def signature(response):
    # The service sends IEEE float32 fields. The board sidecar retains Python doubles.
    return (response['part_type'], response['verdict'], response['fail_code'], response['step_ms'],
            *(float(np.float32(response[k])) for k in WIRE_FLOATS))


def point(obj):
    return [obj['pick_'+k+'_m'] for k in 'xyz']


def read_inspections(board):
    candidates = defaultdict(list)
    for path in board.glob('inspect-*/*/inspection.json'):
        data = json.loads(path.read_text())
        if 'camera' in data and data.get('trigger') is True and data.get('mode') == 'sim':
            candidates[signature(data['result'])].append((path, data))
    return candidates


def verify_inspection(matches, low_stamp, high_stamp, weight):
    matches = [(p,d) for p,d in matches if low_stamp < d['camera']['stamp_ns'] < high_stamp]
    check(len(matches) == 1, 'Expected one exact board response in this camera-time interval')
    path, original = matches[0]
    check(original['model_sha256'] == weight, 'Wrong simulated inspection weights')
    check(int(path.parent.name) == original['received_ns'], 'Wrong inspection time or folder')
    payload = path.with_name(source_filename(original)).read_bytes()
    check(sha256(payload).hexdigest() == original['sha256'], 'Inspection image digest')
    image = cv2.imdecode(np.frombuffer(payload,np.uint8),cv2.IMREAD_COLOR)
    camera = SimpleNamespace(**original['camera'])
    check(image is not None and image.shape[:2] == (camera.height, camera.width)
          and camera.frame_id == 'camera_d435i_optical_frame', 'Inspection camera mismatch')
    if 'calibration' in original:
        check(original['calibration']['method'] == 'aruco_solvepnp', 'Unexpected recorded calibration method')
        geometry, crop = estimate(image, camera)
    else:
        check(original.get('source_file', 'source.jpg') == 'source.jpg', 'Missing calibration record')
        pose = ArchivedTopView(camera)
        marker = marker_center(image)
        origin = (0., 0., 0.)
        check(marker is not None and np.linalg.norm(marker-pose.project(origin))
              <= BENCH['pick_tolerance_m']*pose.scale_at(origin), 'Missing archived marker')
        geometry, crop = measure_ring(image, pose)
    saved_roi = cv2.imread(str(path.with_name('roi.png')), cv2.IMREAD_COLOR)
    check(crop is not None and saved_roi is not None and np.array_equal(crop, saved_roi),
          'Reconstructed ROI differs from saved board ROI')
    geometry_result = original['geometry']
    check(geometry.part_type == geometry_result['part_type'] == original['result']['part_type']
          and geometry.fail_code == geometry_result['fail_code'] == 'NONE'
          and np.allclose(point(vars(geometry)), point(geometry_result), atol=1e-7, rtol=0)
          and np.allclose(point(geometry_result), point(original['result']), atol=1e-7, rtol=0),
          'Source image does not reproduce measured part/position')
    kept = [c for c, score in original['candidates'] if score >= BENCH['inspection']['min_confidence']]
    check(kept == [0] and original['result']['verdict'] == 'OK', 'Recorded model candidates differ from verdict')
    return path, original


def expected_targets(obs, index, *, archive_bench=None):
    bench = BENCH if archive_bench is None else archive_bench
    h = bench['handoff']
    x, y, top = point(obs)
    part_height = bench['bearings'][obs['part_type']][2]
    z = top-part_height/2
    dx,dy = (pockets() if archive_bench is None else recorded_layout(bench).pockets)[index]
    sx,sy,sz = OFFSETS['slot_a_origin']
    u,v = sx+dx,sy+dy
    destination_z = sz+bench['tray']['floor_m']+part_height/2
    low = destination_z + h['drop_clearance_m']
    high, safe = h['lift_pose_m'],h['pre_place_m']
    opened, grip = h['open_rad'], h['hold_rad']
    return ((x,y,high,opened),(x,y,z,opened),(x,y,z,grip),(x,y,high,grip),
            (u,v,safe,grip),(u,v,low,grip),(u,v,low,opened),(u,v,safe,opened)), [u,v,destination_z]


def verify_seat(row, index, trial, board, *, archive_bench=None):
    count = index+1
    relative = Path(trial.name+'-seats') / f'pocket-{count}'
    check(Path(row['saved']) == Path('logs/dev')/relative, 'Unexpected board seating path')
    folder = board/relative
    stored = json.loads((folder/'result.json').read_text())
    check(row['result'] == stored and stored['passed'] is True, 'Seat response differs from board record')
    frame, = stored['frames']
    camera = json.loads((folder/'camera.json').read_text())
    check(frame['passed'] is True and frame['expected_filled'] == count
          and frame['image'] == source_filename(camera) and frame['sim_stamp_ns'] == camera['stamp_ns'],
          'Stale or incorrect seat capture metadata')
    source = folder/source_filename(camera)
    method = frame.get('calibration_method')
    check(method in (None, 'aruco_solvepnp'), 'Unexpected seat calibration method')
    replay = file_frame(source, camera, count, archive_pose=ArchivedTopView if method is None else None,
                        archive_bench=archive_bench)
    check(replay['sha256'] == frame['sha256'] and replay['passed'] is True, 'Board seating image/hash mismatch')
    check(len(frame['pockets']) == 6 and not frame['failures'], 'Incomplete pocket evidence')
    for idx, (pocket, actual) in enumerate(zip(frame['pockets'],replay['pockets'])):
        found = pocket['candidates']
        check(pocket['idx'] == idx and len(found) == int(idx < count), 'Wrong occupied pocket sequence')
        for a,b in zip(found, actual['candidates']):
            check(dist(a['center_px'],b['center_px']) <= .05 and abs(a['offset_mm']-b['offset_mm']) <= .05,
                  'Seating measurements do not reproduce from original')
    return frame


def check_goal(goal, pick, obs, plan, index, seen):
    token = goal['goal_uuid']
    check(len(token)==32 and UUID(hex=token).hex==token and token not in seen, 'Invalid/duplicate goal UUID')
    check(pick['goal_uuid'] == token and pick['status']==4 and goal['server']==pick['server']=='jetson_sim_pick_server'
          and goal['host']==pick['host']==plan['host'], 'Wrong action server/result')
    fields = goal['goal']
    check(fields['part_type']==obs['part_type'] and fields['verdict']==obs['verdict']
          and fields['target_slot']=='SLOT_A' and fields['pocket_idx']==index and fields['pick_mode']=='DETERMINISTIC'
          and point(fields)==point(obs), 'Jetson received a different pick goal')
    check(goal['t_ms'] <= plan['t_ms'], 'Goal recorded after planning')
    seen.add(token)


def recorded_bench(path):
    """Only archived suction fixtures predate the independent T-handle datum."""
    fixture = yaml.safe_load(path.read_text())
    if recorded_layout(fixture).legacy:
        fixture['tray'].setdefault('handle_contact_m', BENCH['tray']['handle_contact_m'])
    return fixture


def check_fixture(fixture):
    """Allow archived pitch and lift only when the recorded motions use that layout."""
    legacy = recorded_layout(fixture).legacy
    tray, handoff = fixture['tray'].copy(), fixture['handoff'].copy()
    if legacy:
        for key in ('suction_col_pitch_m', 'suction_row_pitch_m', 'pad_diameter_m'):
            tray.pop(key, None)
        # The archived lift is checked against its own transfer in audit_trial.
        handoff['lift_m'] = BENCH['handoff']['lift_m']
    else:
        check(fixture['pocket_pitch_m'] == BENCH['pocket_pitch_m'], 'Team pocket pitch mismatch')
    check(tray == BENCH['tray'], 'Installed tray differs from recorded fixture')
    check(handoff == BENCH['handoff'], 'Installed handoff differs from recorded fixture')
    return fixture if legacy else None


def verify_trial(trial, board, weights):
    base = audit(trial)
    model_sha = sha256(weights.read_bytes()).hexdigest()
    manifest = weights.with_name('SHA256SUMS').read_text().splitlines()
    check(any(line.split()==[model_sha,weights.name] for line in manifest), 'Unknown local model hash')
    config = yaml.safe_load((trial/'config.yaml').read_text())
    fixture = recorded_bench(trial/'bench.yaml')
    archive_bench = check_fixture(fixture)
    for key in ('camera_yaw_rad','marker_id','marker_side_m','pick_tolerance_m'):
        check(fixture[key]==BENCH[key], f'Installed {key} differs from recorded fixture')
    for group in ('inspection', 'bearings'):
        installed = BENCH[group].copy()
        if 'marker_surface_z_m' not in fixture:
            if group == 'inspection':
                installed.pop('marker_max_rms_px', None)
            elif 'DUMMY_608' not in fixture[group]:
                installed.pop('DUMMY_608', None)
        check(fixture[group] == installed, f'Installed {group} differs from recorded fixture')
    if 'marker_surface_z_m' in fixture:
        check(fixture['marker_surface_z_m'] == BENCH['marker_surface_z_m'], 'Marker plane differs')
    check(config['workspace_offsets_m']==OFFSETS, 'Installed offsets differ from recorded fixture')
    records = read_records(trial, 'telemetry')
    stages = defaultdict(list)
    for row in records:
        stages[row['phase']].append(row)
    expected_indices = list(range(config['system']['tray_capacity']))
    for kind in ('JetsonPlan','JetsonSeat','Jetson','PickPlace'):
        check([r['idx'] for r in stages[kind]] == expected_indices, 'Missing/reordered '+kind)
    action_goals = stages['JetsonActionGoal']
    if action_goals or any(row.get('server') == 'jetson_sim_pick_server' for row in stages['PickPlace']):
        check([row['idx'] for row in action_goals] == expected_indices, 'Incomplete board action evidence')
    urdf, limits = urdf_digest(), joint_limits()
    originals = read_inspections(board)
    last_received, last_seat_stamp = -1, -1
    previous_host = None
    checked, seen_uuids = [], set()
    for i in expected_indices:
        response,plan,seat,pick = (stages[k][i] for k in ('Jetson','JetsonPlan','JetsonSeat','PickPlace'))
        obs = response['response']
        capture_stamp = stages[f'inspect-{i}'][0]['camera']['stamp_ns']
        placed_stamp = stages['verify'][i]['camera']['stamp_ns']
        check(last_seat_stamp < capture_stamp < placed_stamp, 'Stale local camera trace')
        path, original = verify_inspection(originals[signature(obs)], capture_stamp, placed_stamp, model_sha)
        check(original['received_ns'] > last_received, 'Board inspection order')
        last_received = original['received_ns']
        check(plan['arch']=='aarch64' and 'Jetson' in plan['device'] and plan['urdf_sha256']==urdf,
              'Board identity or URDF mismatch')
        check(bool(plan['host']) and plan['host']==seat['host']
              and (previous_host is None or previous_host==plan['host']), 'Inconsistent board identity')
        previous_host = plan['host']
        check(0 < plan['solve_ms'] and 0 < plan['roundtrip_ms'] and 0 < seat['roundtrip_ms'],
              'Invalid board timing')
        targets, destination = expected_targets(obs, i, archive_bench=archive_bench)
        if any(r['stage'] == 'at_entry' and r['idx'] == i for r in stages['TrayDatum']):
            entry = (*destination[:2], destination[2]+fixture['tray']['collar_height_m'],
                     fixture['handoff']['hold_rad'])
            targets = (*targets[:5], entry, *targets[5:])
        check(np.allclose(targets, plan['targets_m_rad'], rtol=0, atol=1e-7)
              and dist(destination, stages['APPROACH_PICK'][i]['target_m']) < 1e-7,
              'Board plan differs from requested motion or selected pocket')
        worst_mm = verify_solution(targets, plan['commands_rad'], limits)
        check(isclose(worst_mm,plan['max_fk_error_mm'],abs_tol=1e-6), 'Recorded FK residual differs')
        approach = stages['APPROACH_PICK'][i]
        check(response['t_ms'] <= plan['t_ms'] <= approach['t_ms'] <= pick['t_ms'],
              'Inspection, plan or action out of order')
        if stages['SeatVerificationReady']:
            check(len(stages['SeatVerificationReady']) == 1 and
                  [r['idx'] for r in stages['RETRACT_CLEAR']] == expected_indices,
                  'Missing seating worker or arm retraction')
            release, retract = stages['RELEASE'][i], stages['RETRACT_CLEAR'][i]
            order = [approach, release, retract, stages['verify'][i], seat, pick]
            check(all(records.index(a) < records.index(b) for a,b in zip(order, order[1:])),
                  'Board seating confirmation did not precede the action result after retraction')
            check(seat.get('timing') == 'before_result' and seat['after_stamp_ns'] == placed_stamp and
                  seat['roundtrip_ms'] <= config['timeouts_ms']['workcell_verify_place'],
                  'Incorrect board seating clock or timeout')
        else:
            check('timing' not in seat and records.index(pick) < records.index(seat),
                  'Legacy trial must confirm seating after its action result')
        if i+1 < len(expected_indices):
            check(max(records.index(seat), records.index(pick)) < records.index(stages['feed'][i+1]),
                  'Next feed preceded board seat confirmation or action result')
        if action_goals:
            check_goal(action_goals[i],pick,obs,plan,i,seen_uuids)
        frame = verify_seat(seat, i, trial, board, archive_bench=archive_bench)
        check(placed_stamp < frame['sim_stamp_ns'], 'Board seating frame is not fresh')
        if stages['SeatVerificationReady']:
            offset = frame['pockets'][i]['candidates'][0]['offset_mm']
            check(abs(offset-pick['place_err_mm']) < .001, 'Result differs from Jetson measurement')
        last_seat_stamp = frame['sim_stamp_ns']
        checked.append(dict(pocket_idx=i, board_source=str(path.relative_to(board)), response=obs,
                            inspection_sha256=original['sha256'], inspection_stamp_ns=original['camera']['stamp_ns'],
                            max_fk_error_mm=worst_mm, seat_source=seat['saved'], seat_sha256=frame['sha256'],
                            seat_stamp_ns=last_seat_stamp, seat_count=i+1))
    slow = sum(ms >= INSPECT_TARGET_MS for ms in base['inspect_ms'])
    return dict(**base, jetson_audit_passed=slow == 0, inspections_ge_500_ms=slow,
                board=previous_host, model_sha256=model_sha,
                urdf_sha256=urdf, action_endpoint='jetson' if action_goals else 'laptop',
                handoff=stages['transfer'][0].get('method','proxy'), pockets=checked)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial',type=Path)
    parser.add_argument('board_logs_dev', type=Path, help='local copy of board logs/dev')
    parser.add_argument('--weights', type=Path, default=Path('logs/dev/models/sim-mark-v1.pt'))
    args = parser.parse_args()
    try:
        report = verify_trial(args.trial, args.board_logs_dev, args.weights)
        print(json.dumps(report, indent=2, allow_nan=False))
        if not report['jetson_audit_passed']:
            raise SystemExit(1)
    except (KeyError, ValueError, OSError, IndexError) as exc:
        parser.error(str(exc))
