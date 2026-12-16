"""Audit recorded HIL scores and geometry. Optionally copy inputs for fresh GPU replay."""
import argparse
from hashlib import sha256
import json
from math import dist, isclose, isfinite
from pathlib import Path
from types import SimpleNamespace
from uuid import UUID

import cv2
import numpy as np
import yaml

from audit_jetson_trial import point, recorded_bench, signature
from audit_trial import audit_fit, check
from verify_mixed_hil import ORDERS, check_retained_fit, order_inputs
from bearing_workcell.arm import joint_limits
from bearing_workcell.evidence import dev_path, read_records
from bearing_workcell.hil_action import SERVER, part_height, stopped_belt_goal
from bearing_workcell.hil_plan import urdf_digest, verify_solution
from bearing_workcell.inspection import (INSPECT_TARGET_MS, confirm_weak_surface,
                                         inspect, optical_retry, recapture_block)
from bearing_workcell.pick_action import PICK_PHASES
from bearing_workcell.route_action import destination, park_pose
from bearing_workcell.settings import BENCH, CFG, OFFSETS, resolution


H = BENCH['handoff']
TOL_MM = H['part_tolerance_m'] * 1000
TIME = CFG['timeouts_ms']


class RecordedScores:
    """Feed recorded YOLO outputs to the same contrast, threshold and retry logic."""
    def __init__(self, data):
        self.calls = [data[k] for k in ('initial_candidates', 'candidates') if k in data]
        if data.get('geometry', {}).get('part_type') == 'DUMMY_608':
            # Plastic rings store an empty candidate list, but do not run YOLO.
            check(self.calls == [[]] and data.get('surface_method') == 'sim_dummy_contrast',
                  'Unexpected detector evidence for a simulated dummy')
            self.calls.clear()

    def classify(self, roi):
        check(self.calls, 'Missing model output')
        self.scores = self.calls.pop(0)
        check(all(c in (0, 1) and 0 <= s <= 1 for c, s in self.scores), 'Invalid model output')
        kept = [c for c, s in self.scores if s >= BENCH['inspection']['min_confidence']]
        return {0: 'OK', 1: 'NG'}[kept[0]] if len(kept) == 1 else 'NONE'


def read_capture(path, data, low, high, filename):
    camera = SimpleNamespace(**data['camera'])
    check(low < camera.stamp_ns < high and camera.frame_id == 'camera_d435i_optical_frame'
          and (camera.width, camera.height) == resolution(False), 'Stale or wrong camera frame')
    check(data['source_file'] == filename, 'Expected native PNG')
    raw = path.with_name(filename).read_bytes()
    check(raw.startswith(b'\x89PNG\r\n\x1a\n') and sha256(raw).hexdigest() == data['sha256'],
          'Board image format or checksum')
    image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_UNCHANGED)
    check(image is not None and image.shape == (camera.height, camera.width, 3), 'Board image shape')
    return image, camera


def audit_focus(record, saved, computed, *, optical=False):
    """Check both exposures against replay, including missing diagnostic fields."""
    if 'diameter_guard_m' in BENCH['inspection']:
        for key in ('diameter_method', 'model_border_px', 'diameter_uncertain', 'before_diameter'):
            check((key in saved) == (key in computed) and saved.get(key) == computed.get(key),
                  'Size replay mismatch: '+key)
        for key in ('measured_od_mm', 'cutoff_distance_mm', 'diameter_guard_mm'):
            check((key in saved) == (key in computed)
                  and (key not in saved or (type(saved[key]) in (int, float) and isfinite(saved[key])
                                            and isclose(saved[key], computed[key], abs_tol=1e-5))),
                  'Size replay mismatch: '+key)
    if 'focus_version' in record:
        check(type(record['focus_version']) is int and record['focus_version'] == 1,
              'Unknown focus diagnostics version')
    # Legacy board runs predate rim scoring. A new field in either exposure
    # means the complete set applicable to that replay must be present.
    current = any(key in frame for frame in (record, record.get('alternate', {}))
                  for key in ('focus_version', 'rim_focus', 'focus_reason', 'surface_rms'))
    if current:
        check(('focus_reason' in saved) == ('focus_reason' in computed)
              and saved.get('focus_reason') == computed.get('focus_reason'),
              'Optical replay mismatch: focus_reason')
    for key in ('marker_focus', 'rim_focus', 'surface_rms'):
        required = (current and key in computed) or (optical and key == 'marker_focus')
        if required or key in saved:
            value = saved.get(key)
            check(type(value) in (int, float) and isfinite(value) and key in computed
                  and isclose(value, computed[key], abs_tol=1e-5),
                  'Optical replay mismatch: '+key)


def audit_recapture(path, data, low, final_trace, candidate, new_image):
    original = data['alternate']
    image, camera = read_capture(path, original, low, data['camera']['stamp_ns'], 'alternate.png')
    check({k: v for k, v in original['camera'].items() if k != 'stamp_ns'}
          == {k: v for k, v in data['camera'].items() if k != 'stamp_ns'},
          'Recapture camera mismatch')
    trace = {}
    replay = RecordedScores(original)
    first = inspect(image, camera, replay, trace)
    optical = optical_retry(trace)
    if not optical:
        replay.calls.append(original['confirm_candidates'])
    check(first.fail_code == 'VIS_GLARE_FAIL' and first.verdict == 'NONE'
          and first.part_type == original['result']['part_type']
          and original['result']['fail_code'] == first.fail_code
          and original['result']['verdict'] == first.verdict
          and point(original['result']) == point(vars(first))
          and (optical or confirm_weak_surface(trace, replay)) and not replay.calls
          and recapture_block(trace, final_trace, candidate, image, camera, new_image) is None,
          'Unconfirmed recapture')
    check(np.array_equal(trace['roi'], cv2.imread(str(path.with_name('alternate-roi.png')),
                                                  cv2.IMREAD_UNCHANGED)), 'Initial ROI mismatch')
    for key in ('surface_method', 'hold_reason', 'surface_contrast', 'candidates',
                'initial_candidates', 'confirm_candidates', 'confirm_border_px', 'before_focus'):
        check(original.get(key) == trace.get(key), 'Initial surface replay mismatch: '+key)
    audit_focus(data, original, trace, optical=optical)
    audit_focus(data, data, final_trace, optical=optical)


def inspect_original(path, obs, low, high, model):
    data = json.loads(path.read_text())
    check(data['mode'] == 'sim' and data['trigger'] is True and data['model_sha256'] == model
          and str(data['received_ns']) == path.parent.name and 'error' not in data, 'Board provenance')
    image, camera = read_capture(path, data, low, high, 'source.png')
    result = data['result']
    check(signature(result) == signature(obs) and 0 < obs['step_ms'] < TIME['inspect_service']
          and obs['fail_code'] == 'NONE', 'Board response or timeout')
    trace = {}
    measured = inspect(image, camera, RecordedScores(data), trace)
    if 'recapture' in data or 'alternate' in data or path.with_name('alternate.png').exists():
        check(data.get('recapture') == 'confirmed', 'Unexpected recapture state')
        audit_recapture(path, data, low, trace, measured, image)
    else:
        audit_focus(data, data, trace)
    crop = trace['roi']
    geometry = data['geometry']
    check(data['calibration']['method'] == 'aruco_solvepnp'
          and measured.fail_code == geometry['fail_code'] == 'NONE'
          and measured.part_type == geometry['part_type'] == obs['part_type']
          and measured.verdict == obs['verdict']
          and all(dist(point(vars(measured)), point(row)) < 1e-7
                  and abs(measured.glare_pixel_ratio-row['glare_pixel_ratio']) < 1e-7
                  for row in (geometry, result)), 'Source measurement mismatch')
    roi_path = path.with_name('roi.png')
    if obs['part_type'] == 'UNKNOWN':
        check(crop is None and not roi_path.exists() and not data.get('candidates')
              and obs['verdict'] == 'NONE', 'Expected empty belt')
        return
    check(crop is not None and np.array_equal(crop, cv2.imread(str(roi_path), cv2.IMREAD_UNCHANGED)),
          'Board colour ROI differs from replay')
    for key in ('surface_method', 'surface_contrast', 'candidates', 'initial_candidates',
                'retry_border_px', 'local_contrast_mark'):
        check(data.get(key) == trace.get(key), 'Surface replay mismatch: '+key)


def verify_plan(plan, goal, dst, urdf, limits, *, guided=False):
    check(plan['arch'] == 'aarch64' and 'Jetson' in plan['device'] and plan['urdf_sha256'] == urdf
          and 0 < plan['solve_ms'] <= plan['roundtrip_ms'] < TIME['pick_place_action'], 'Jetson planner')
    x, y, top = point(vars(goal))
    z = top - part_height(goal.part_type)/2
    u, v, floor = dst
    low, high, safe = floor + H['drop_clearance_m'], H['lift_pose_m'], H['pre_place_m']
    opened, grip = H['open_rad'], H['hold_rad']
    targets = [(x, y, high, opened), (x, y, z, opened), (x, y, z, grip), (x, y, high, grip),
               (u, v, safe, grip), (u, v, low, grip), (u, v, low, opened), (u, v, safe, opened)]
    if guided:
        check(goal.pocket_idx >= 0, 'Unexpected guided descent in reject zone')
        targets.insert(5, (u, v, (safe+low)/2, grip))
    check(np.shape(plan['targets_m_rad']) == (len(targets), 4)
          and np.allclose(plan['targets_m_rad'], targets, atol=1e-7, rtol=0), 'Wrong plan targets')
    worst = verify_solution(targets, plan['commands_rad'], limits)
    check(isclose(worst, plan['max_fk_error_mm'], abs_tol=1e-6), 'FK residual mismatch')
    return worst


def verify_goal(goal, row, *, team_controller):
    """Keep the inspection verdict distinct from the controller's routing decision."""
    obs = row['response']
    verdict = obs['verdict']
    if team_controller and obs['part_type'] != row['target']:
        verdict = 'NG'
    check(stopped_belt_goal(goal) and goal.part_type == obs['part_type'] and goal.verdict == verdict
          and goal.target_slot == row['slot'] and goal.pocket_idx == row['pocket']
          and point(vars(goal)) == point(obs), 'Unexpected Jetson action goal')


def recorded_park(trial):
    path = trial/'route_park.json'
    if not path.exists():
        return BENCH['park_rad']
    data = json.loads(path.read_text())
    pose = park_pose(data['profile'])
    if data['profile'] == 'clear':
        from check_route_park import frustum
        check(frustum(pose)['passed'], 'Invalid simulated field of view')
    check(data['park_rad'] == pose
          and np.shape(data['initial_rad']) == (len(pose),)
          and np.allclose(data['initial_rad'], pose, atol=BENCH['joint_tolerance_rad'], rtol=0),
          'Unverified fixed-tray park pose')
    return pose


def verify_action(take, row, body, seen, urdf, limits, *, team_controller=False, park=None):
    idx, slot, obs = row['pocket'], row['slot'], row['response']
    start = take('JetsonActionGoal', idx=idx, server=SERVER)
    token, goal = start['goal_uuid'], SimpleNamespace(**start['goal'])
    check(isinstance(token, str) and UUID(hex=token).hex == token and token not in seen,
          'Invalid or duplicate goal UUID')
    seen.add(token)
    verify_goal(goal, row, team_controller=team_controller)
    dst = destination(goal)
    if idx < 0:
        reject = take('RejectTarget', part=body, retained=[])
        check(dist(dst, reject['target_m']) < 1e-7, 'Expected empty NG fixture')
    route = take('route', part=body, part_type=goal.part_type, slot=slot, idx=idx, verdict=goal.verdict)
    plan = take('JetsonPlan', idx=idx, host=start['host'])
    guided = route.get('guided_descent', False)
    check(type(guided) is bool and ('guided_descent' not in route or guided == (idx >= 0)),
          'Unexpected entry profile')
    error = verify_plan(plan, goal, dst, urdf, limits, guided=guided)
    approach = take('APPROACH_PICK', idx=idx, detected_m=point(obs))
    check(dist(dst, approach['target_m']) < 1e-7, 'Wrong placement target')
    take('joint_request', joint='pick_joint', service='Attach')
    take('joint_complete', joint='pick_joint')
    table = OFFSETS['table_height_abs']
    lifted = take('GRASP', idx=idx)['lifted_world_m']
    moved = take('MOVE_PLACE', idx=idx)['actual_world_m']
    if idx >= 0:
        audit_fit(take('PocketFit'), BENCH, goal.part_type, idx, 'before_detach')
    check(lifted[2] >= table + goal.pick_z_m - part_height(goal.part_type)/2 + .008
          and dist(moved[:2], dst[:2])*1000 <= TOL_MM, 'Lift or transfer mismatch')
    take('joint_request', joint='pick_joint', service='Detach')
    take('joint_complete', joint='pick_joint')
    release = take('RELEASE', idx=idx)
    clear = take('RETRACT_CLEAR', idx=idx)
    # RELEASE reads the centre and then samples the model again while it settles.
    settled, = release['parts_world_m']
    check(dist(settled, dst + [0, 0, table])*1000 <= TOL_MM
          and 0 <= release['centre_err_mm'] <= TOL_MM and len(clear['joints_rad']) == 6
          and np.allclose(clear['joints_rad'], BENCH['park_rad'] if park is None else park,
                          atol=BENCH['joint_tolerance_rad'], rtol=0),
          'Release or parking error')
    if idx >= 0:
        audit_fit(take('PocketFit'), BENCH, goal.part_type, idx, 'after_retract')
    measured = take('route_verified', source='gazebo_ground_truth', part=body)
    offset = dist(dst, measured['measured_m'])*1000
    check(dist(dst, measured['target_m']) < 1e-7 and offset <= TOL_MM
          and isclose(offset, measured['place_err_mm'], abs_tol=1e-6), 'Gazebo placement mismatch')
    result = take('PickPlace', idx=idx, goal_uuid=token, host=plan['host'], server=SERVER,
                  feedback=list(PICK_PHASES), status=4, fail_code='NONE')
    check(result['success'] is True and result['place_err_mm'] == float(np.float32(measured['place_err_mm']))
          and 0 < release['step_ms'] <= result['step_ms'] < TIME['pick_place_action']
          and {k: v for k, v in result.items() if k not in ('phase', 't_ms', 'joints_rad')} == row['action'],
          'Action did not match recorded result or timeout')
    return error, plan['host']


def export_stops(directory, paths, cycles):
    """Choose the first three accepted feeds per size in time order, without score filtering."""
    dev_path(directory)
    chosen = {part: [] for part in ORDERS}
    for path, row in zip(paths, cycles, strict=True):
        if row['pocket'] >= 0 and len(chosen[row['part']]) < 3:
            chosen[row['part']].append(path)
    check(all(len(group) == 3 for group in chosen.values()), 'Need complete batches for all four sizes')
    directory.mkdir(parents=True, exist_ok=False)
    for i, part in enumerate(ORDERS):
        for j, path in enumerate(chosen[part]):
            record = json.loads(path.read_text())
            raw = path.with_name('source.png').read_bytes()
            check(sha256(raw).hexdigest() == record['sha256'], 'Source changed during copy')
            prefix = directory / f'stop-{3*i+j}'
            prefix.with_suffix('.png').write_bytes(raw)
            meta = dict(record['camera'], spec=part, mark=False, sha256=record['sha256'],
                        source_received_ns=record['received_ns'])
            prefix.with_suffix('.json').write_text(json.dumps(meta, indent=2)+'\n')


def inspection_times(empty, cycles):
    timings = [empty['step_ms']] + [r['response']['step_ms'] for r in cycles]
    over = sum(t >= INSPECT_TARGET_MS for t in timings)
    return dict(passed=over == 0, inspections_ge_500_ms=over,
                median_inspect_ms=float(np.median(timings)),
                p95_inspect_ms=float(np.percentile(timings, 95)), max_inspect_ms=max(timings))


def retention_evidence(report):
    """Archived norms do not prove that earlier pieces still fit their pockets."""
    if 'retention_version' not in report:
        check('final_seated_delta_mm' not in report
              and all('seated_delta_mm' not in row for row in report['cycles']),
              'Missing retention evidence version')
        return 'legacy_norm_only'
    check(type(report['retention_version']) is int and report['retention_version'] == 1,
          'Unknown retention evidence version')
    return 'fixed_pocket_xyz'


def check_retention(offsets, expected, cycle, *, seated=None, reject=None, require_xyz=False):
    check(isinstance(offsets, dict) and set(offsets) == set(expected)
          and all(type(v) in (int, float) and 0 <= v <= TOL_MM for v in offsets.values()),
          f'Missing or displaced part at cycle {cycle}')
    if not require_xyz and seated is None:
        return
    check(isinstance(seated, dict) and set(seated) == set(expected)-{reject},
          f'Missing or unexpected seated part at cycle {cycle}')
    for name, delta in seated.items():
        check(isinstance(delta, list) and len(delta) == 3
              and all(type(v) in (int, float) and isfinite(v) for v in delta)
              and isclose(dist(delta, (0., 0., 0.)), offsets[name], abs_tol=1e-9),
              f'Invalid seated displacement at cycle {cycle}: {name}')
        try:
            check_retained_fit(name, delta)
        except RuntimeError as exc:
            raise ValueError(f'Unseated part at cycle {cycle}: {exc}') from exc


def audit_unload(take, removed, retained, cycle, *, require_xyz=False):
    event = take('fixture_unload', removed=removed)
    # Earlier trials always unloaded an otherwise empty fixture and recorded no retained_mm.
    offsets = event.get('retained_mm', {})
    check_retention(offsets, retained, cycle, seated=event.get('seated_delta_mm'), require_xyz=require_xyz)
    return max(offsets.values(), default=0.)


def audit(trial, board, weights, export=None):
    for folder in (trial, board):
        check(yaml.safe_load((folder/'config.yaml').read_text()) == CFG, f'Config mismatch: {folder}/config.yaml')
        check(recorded_bench(folder/'bench.yaml') == BENCH, f'Config mismatch: {folder}/bench.yaml')
    model = sha256(weights.read_bytes()).hexdigest()
    manifest = weights.with_name('SHA256SUMS').read_text().splitlines()
    check(any(line.split() == [model, weights.name] for line in manifest), 'Unknown model hash')
    report = json.loads((trial/'mixed.json').read_text())
    n, cycles = report['batches'], report['cycles']
    evidence = retention_evidence(report)
    require_xyz = evidence == 'fixed_pocket_xyz'
    interleaved = report.get('interleaved_ng', False)
    team_controller = report.get('team_controller', False)
    check(team_controller is False or (team_controller is True and report.get('ros_master') is True
          and interleaved is True and n == 2), 'Invalid team controller trial')
    capacity = CFG['system']['tray_capacity']
    per_batch = len(list(order_inputs(0, interleaved_ng=interleaved)))
    check(CFG['system']['mode'] == 'sim' and capacity == 6 and isinstance(interleaved, bool)
          and report['passed'] is True and n > 0 and len(cycles) == per_batch*n, 'Incomplete mixed trial')
    paths = sorted(board.glob('*/inspection.json'), key=lambda p: int(p.parent.name))
    check(len(paths) == len(cycles)+1, 'Expected one board inspection per cycle and one empty check')
    rows = read_records(trial, 'telemetry')
    check(all(a['t_ms'] <= b['t_ms'] for a, b in zip(rows, rows[1:])), 'Non-monotonic telemetry')
    events = iter(rows)

    def take(phase, **fields):
        event = next(events, {})
        check(event.get('phase') == phase and all(event[k] == v for k, v in fields.items()),
              f'Expected {phase} {fields} at {event.get("t_ms")} ms')
        return event

    def capture(phase):
        camera = take(phase)['camera']
        image = cv2.imread(str(trial/(phase+'.png')), cv2.IMREAD_UNCHANGED)
        check(image is not None and image.shape == (camera['height'], camera['width'], 3)
              and (camera['width'], camera['height']) == resolution(False)
              and camera['frame_id'] == 'camera_d435i_optical_frame', 'Local capture '+phase)
        return camera['stamp_ns']

    urdf, limits = urdf_digest(), joint_limits()
    park = recorded_park(trial)
    seen, hosts, errors = set(), set(), []
    previous = capture('empty')
    empty = take('Jetson', idx=-1)['response']
    check(empty['part_type'] == 'UNKNOWN', 'Expected empty belt before starting')
    loaded = []
    worst_retention = 0.
    for i, row in enumerate(cycles):
        batch, position = divmod(i, per_batch)
        target, slot, idx, part, marked = list(order_inputs(batch, interleaved_ng=interleaved))[position]
        route = 'NG_ZONE' if idx == -1 else slot
        obs = row['response']
        check((row['serial'], row['batch'], row['target'], row['part'], row['slot'], row['pocket'])
              == (i, batch, target, part, route, idx) and row['marked'] is marked
              and obs['part_type'] == part and obs['verdict'] == ('NG' if marked else 'OK'),
              f'Wrong input, verdict or routing at cycle {i}')
        take('feed', idx=i, batch=batch, part=part, target=target, marked=marked)
        # The external controller calls InspectPart immediately after Modbus DONE.
        # Its local camera bound must be captured before handing over the feed.
        if team_controller:
            low = capture(f'inspect-{i}')
        take('DONE', idx=i, step_ms=row['feed_ms'])
        check(0 < row['feed_ms'] < TIME['conveyor_step'], 'Conveyor timeout')
        if not team_controller:
            low = capture(f'inspect-{i}')
        check(previous < low, 'Stale local camera frame')
        if i == 0:
            inspect_original(paths[0], empty, previous, low, model)
        take('Jetson', idx=i, response=obs)
        body = f'ut_{part}_{i}'
        error, host = verify_action(take, row, body, seen, urdf, limits,
                                    team_controller=team_controller, park=park)
        errors.append(error)
        hosts.add(host)
        previous = capture(f'seated-{i}')
        inspect_original(paths[i+1], obs, low, previous, model)
        offsets = row['retention_mm']
        check_retention(offsets, [*loaded, body], i, seated=row.get('seated_delta_mm'),
                        reject=body if idx == -1 else None, require_xyz=require_xyz)
        worst_retention = max(worst_retention, *offsets.values())
        if idx == -1:
            after = audit_unload(take, [body], loaded, i, require_xyz=require_xyz)
            worst_retention = max(worst_retention, after)
            continue
        # The controller keeps slot A occupied while it fills slot B. Check all
        # seated bodies above, but count only the current slot for its full event.
        slot_start = batch*capacity if team_controller else 0
        check(idx == len(loaded)-slot_start, 'Unexpected pocket order')
        loaded.append(body)
        if len(loaded)-slot_start == capacity:
            take('fixture_full', batch=batch, slot=slot, parts=loaded[slot_start:])
            if batch+1 < n and not team_controller:
                audit_unload(take, loaded, [], i, require_xyz=require_xyz)
                loaded = []
    finish = take('PASS')
    check(next(events, None) is None and len(hosts) == 1 and all(hosts), 'Extra events or changed board')
    if export is not None:
        export_stops(export, paths[1:], cycles)
    return dict(**inspection_times(empty, cycles), board=hosts.pop(), batches=n,
                inspections=len(paths), actions=len(seen),
                loaded=capacity*n, rejects=len(cycles)-capacity*n, marked=sum(r['marked'] for r in cycles),
                total_ms=finish['t_ms'],
                max_action_ms=max(r['action']['step_ms'] for r in cycles), max_fk_error_mm=max(errors),
                placement_source='gazebo_ground_truth',
                max_retention_error_mm=worst_retention, retention_evidence=evidence,
                model_sha256=model, urdf_sha256=urdf)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path)
    parser.add_argument('board', type=Path, help='One copied Jetson inspect-* directory')
    parser.add_argument('--export-stops', type=Path, help='Optional new logs/dev folder for --thin-marks')
    parser.add_argument('--weights', type=Path, default=Path('logs/dev/models/sim-mark-v1.pt'))
    args = parser.parse_args()
    try:
        report = audit(args.trial, args.board, args.weights, args.export_stops)
        print(json.dumps(report, indent=2, allow_nan=False))
        if not report['passed']:
            raise SystemExit(1)
    except (KeyError, ValueError, TypeError, OSError, IndexError, cv2.error, yaml.YAMLError) as exc:
        parser.error(str(exc))
