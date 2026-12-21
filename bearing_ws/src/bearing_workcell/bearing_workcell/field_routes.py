"""Offline SO-101 teaching checks. No ROS graph, camera, serial port or motor access."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from math import cos, dist, isfinite, radians
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from .evidence import dump
from .field_arm import ArmFault, Axis, _bounds, _TICK, load_axes
from .field_belt import check_belt, check_pick_budget
from .field_calibration import SLOTS, TEACH_LIMIT
from .field_cycle import INSERT_STAGES, Route, STAGES
from .hardware import SERVO
from .hil_action import PARTS, part_height
from .jaw_geometry import NORMALS, SLOPE, jaw_support
from .kinematics import TCP, _frames, _rotation, forward
from .settings import ARM, BENCH, CFG, OFFSETS
from .tray_profile import SUCTION_V2, profile_for
from .tray_policy import check_xy_error_mm


def _number(value):
    return type(value) in (int, float) and isfinite(value)


def _xyz(value):
    if not isinstance(value, (list, tuple)) or len(value) != 3 or not all(map(_number, value)):
        raise ValueError('Expected three finite coordinates in metres')
    return np.asarray(value, dtype=float)


def _keys(include_dummy):
    destinations = [(s, i) for s in SLOTS for i in range(CFG['system']['tray_capacity'])]
    destinations.append(('NG_ZONE', -1))
    for part in PARTS if include_dummy else BENCH['bearings']:
        for slot, index in destinations:
            yield part, slot, index


def route_map(items):
    """Reject duplicate keys before building the runtime lookup table."""
    if not isinstance(items, list) or not items:
        raise ValueError('No commissioned routes')
    routes = {}
    for i, row in enumerate(items):
        try:
            route = Route(**row)
            key = route.part, route.slot, route.index
            if type(route.index) is not int or not all(isinstance(k, str) for k in key[:2]):
                raise ValueError('Invalid route identity')
            if key in routes:
                raise ValueError(f'Duplicate taught route {key}')
            routes[key] = route
        except (TypeError, ValueError) as exc:
            raise ValueError(f'Invalid route at index {i}: {exc}') from exc
    return routes


def _pick_error_mm(part, xyz):
    # Never apply the sim-only loose entry rectangle, even under a bench shell.
    x, y, z = OFFSETS['conveyor_pick_zone']
    return 1000*dist(xyz, (x, y, z+part_height(part)))


def _survey(survey):
    profile = profile_for(survey)
    offsets = survey['workspace_offsets_m']
    for key in ('so101_base', 'conveyor_pick_zone', 'slot_a_origin', 'slot_b_origin'):
        if not np.array_equal(_xyz(offsets[key]), OFFSETS[key]):
            raise ValueError('Survey and installed team settings differ at '+key)
    if not _number(survey['base_yaw_rad']):
        raise ValueError('No measured SO-101 base yaw')
    rot = _rotation(0, 0, survey['base_yaw_rad'])
    floor = survey['tray_floor_m']
    if not _number(floor) or not 0 < floor < profile.top_m:
        raise ValueError('Invalid tray seat height')
    if survey['vision']['conveyor_surface_z_m'] != offsets['conveyor_pick_zone'][2]:
        raise ValueError('Survey conveyor and pick heights differ')
    fit = survey['print_fit']
    if 'belt_check' in survey:
        lot = fit['max_od_mm'].values()
        if (not all(_number(od) and od > 0 for od in lot)
                or survey['belt_check']['max_od_mm'] < max(lot)):
            raise ValueError('Belt clearance does not cover the measured lot OD')
    if profile != profile_for(fit):
        raise ValueError('Survey and print fit use different tray profiles')
    check_xy_error_mm(fit['xy_error_mm'])
    drop, z_error = fit['drop_mm'], fit['z_error_mm']
    if not all(map(_number, (drop, z_error))) or not 0 < z_error < drop < (profile.top_m-floor)*1000:
        raise ValueError('Invalid measured release height or uncertainty')
    uncertainty = survey['measurement_uncertainty_m']
    if not _number(uncertainty) or not 0 <= uncertainty < TEACH_LIMIT:
        raise ValueError('Missing or excessive field measurement uncertainty')
    if profile.name == SUCTION_V2 and abs(floor-profile.seat_m)+uncertainty >= TEACH_LIMIT:
        raise ValueError('Measured seat height differs from suction_tray_v2')
    seat_grid = profile.pockets()
    targets = {('NG_ZONE', -1): _xyz(OFFSETS['ng_zone'])}
    for slot in SLOTS:
        origin = _xyz(offsets[slot.lower()+'_origin'])
        for i, (measured, xy) in enumerate(zip(survey['pockets_m'][slot], seat_grid, strict=True)):
            seat = _xyz(measured)
            if dist(seat, origin+[*xy, floor])+uncertainty >= TEACH_LIMIT:
                raise ValueError(f'Check surveyed pocket identity {slot}/{i}')
            if profile.name == SUCTION_V2:
                rim = fit['rim_z_mm'][f'{slot}/{i}']
                if (not _number(rim) or rim/1000 <= seat[2]
                        or abs(rim/1000-origin[2]-profile.top_m)+uncertainty >= TEACH_LIMIT
                        or abs(seat[2]-origin[2]-profile.seat_m)+uncertainty >= TEACH_LIMIT):
                    raise ValueError(f'Check suction_tray_v2 pocket heights at {slot}/{i}')
            targets[slot, i] = seat
    return _xyz(offsets['so101_base']), rot, targets


def _encoded(route, axes, bounds):
    # Route.check is the same all-segment test used before a real command. The
    # fixture supplies only a known start; the live encoder check remains mandatory.
    arm = SimpleNamespace(axes=axes, bounds=bounds, read=lambda: route.clear_rad)
    x, y, z = route.pick_m
    goal = SimpleNamespace(part_type=route.part, target_slot=route.slot, pocket_idx=route.index,
                           verdict='NG' if route.slot == 'NG_ZONE' else 'OK', pick_mode='DETERMINISTIC',
                           pick_x_m=x, pick_y_m=y, pick_z_m=z)
    route.check(goal, arm)

    def encode(q):
        return tuple(a.encode(v, b) for a, v, b in zip(axes, q, bounds, strict=True))

    clear = previous = encode(route.clear_rad)
    stages = {}
    for stage, q in route.steps:
        ticks = encode(q)
        # The previous measured pose can be off by tolerance_tick when settled.
        if any(abs(t-p)+a.tolerance_tick > a.max_step_tick for t, p, a in zip(ticks, previous, axes)):
            raise ValueError(f'No step margin for encoder tolerance at {stage}')
        if stage == 'OPEN' and (ticks[-1]-previous[-1])*axes[-1].sign < 0:
            raise ValueError('OPEN closes the jaw')
        stages[stage] = tuple(a.angle(t) for a, t in zip(axes, ticks))
        previous = ticks
    return clear, stages


def _trajectory(stages, path):
    """Concurrent interpolation between rounded targets, at most one tick per axis."""
    segments = []
    for a, b in zip(path, path[1:]):
        start, end = np.array(stages[a][:5]), np.array(stages[b][:5])
        intervals = max(1, round(np.max(np.abs(end-start))/_TICK))
        segments.append(np.linspace(start, end, intervals+1))
    samples = np.concatenate(segments)
    frames = np.eye(4)
    turn = np.tile(np.eye(4), (len(samples), 1, 1))
    for origin, angle in zip(_frames()[0], samples.T, strict=True):
        turn[:, 0, 0] = turn[:, 1, 1] = np.cos(angle)
        turn[:, 0, 1] = -np.sin(angle)
        turn[:, 1, 0] = np.sin(angle)
        frames = frames @ origin @ turn
    return samples, frames


def _wall_margin(route, stages, profile, fit, base, rotation, jaw_tolerance):
    """Screen the nominal taught approach, release and withdrawal against the v2 wall."""
    path = [key for key in ('TRANSFER', 'INSERT', 'LOWER', 'RELEASE', 'WITHDRAW', 'RAISE')
            if key in stages]
    angles = [stages[key][-1] for key in path]
    requested = [q[-1] for key, q in route.steps if key in path]
    if max(angles+requested) > profile.open_limit_rad:
        raise ValueError('Gripper opening exceeds the suction_tray_v2 limit')
    shape_error = fit['handle_error_mm']
    if not _number(shape_error) or shape_error <= 0:
        raise ValueError('Missing measured wall error bound')
    extent, radius = jaw_support(min(angles)-jaw_tolerance, max(angles)+jaw_tolerance)
    samples, frames = _trajectory(stages, path)
    origin = np.asarray(OFFSETS[route.slot.lower()+'_origin'])
    tcp = base-origin+(frames[:, :3, 3]+frames[:, :3, :3]@TCP)@rotation.T
    # Bound motion between samples by the sum of joint arc lengths to the
    # nearest sample. All distances and the four support planes are in metres.
    links = np.array([np.linalg.norm(t[:3, 3]) for t in _frames()[0]])
    reach = links[::-1].cumsum()[::-1]-links+np.linalg.norm(TCP)+radius
    arc = np.max(abs(np.diff(samples, axis=0))@reach)/2
    tool = rotation@frames[:, :3, :3]
    reference = np.eye(3)
    reference[0, 0] = reference[1, 1] = np.sign(tool[0, 0, 0])
    tilt = radius*np.linalg.norm(NORMALS@(tool-reference), axis=2)
    # Stay within the straight portion of both X walls, including the four
    # rounded corners. Ignore the extra space in the top chamfer.
    x, y = profile.wall_half_m
    walls = np.repeat([x, y-profile.wall_corner_m], 2)
    uncertainty = (shape_error+fit['xy_error_mm']+SLOPE*(shape_error+fit['z_error_mm']))/1000
    projected = tcp@NORMALS.T+extent+tilt+arc*np.linalg.norm(NORMALS, axis=1)
    margin = np.min(walls-projected-SLOPE*profile.height_m-uncertainty)
    if not isfinite(margin) or margin <= 0:
        raise ValueError('Insufficient gripper clearance at the suction_tray_v2 wall')
    return float(margin*1000)


def _descent(stages, base, rotation, offset, target, height, fit, label, bore, od):
    """Screen a carried cylinder at <= one encoder tick per axis per sample.

    This models concurrent joint interpolation between encoder-rounded commands.
    A measured endpoint residual and the change in centre along the path are
    separate terms. The motor controller need not follow this interpolation.
    """
    path = ['TRANSFER']+(['INSERT'] if 'INSERT' in stages else [])+['LOWER']
    samples, frames = _trajectory(stages, path)
    local = frames[:, :3, 3]+frames[:, :3, :3] @ (TCP+offset)
    centres = 1000*(base+local @ rotation.T)
    axis = frames[:, :3, 2] @ rotation.T
    tilt = np.linalg.norm(axis[:, :2], axis=1)
    bottom = centres[:, 2]-(height*1000*np.abs(axis[:, 2])+od*tilt)/2
    rim = fit['rim_z_mm'][label]
    if not _number(rim) or not rim > bottom[-1]+fit['z_error_mm']:
        raise ValueError('Release not inside the measured rim')
    near = bottom-fit['z_error_mm'] <= rim
    if min(bottom)-fit['z_error_mm'] <= 1000*target[2]:
        raise ValueError('Payload intersects seat during descent')
    delta = np.linalg.norm(centres[near, :2]-centres[-1, :2], axis=1)
    margin = (bore-od)/2-fit['xy_error_mm']-max(delta+500*height*tilt[near])
    if margin <= 0:
        raise ValueError(f'Insufficient bore clearance during descent ({margin:.4f} mm)')
    return dict(samples=len(samples), rim_margin_mm=float(margin),
                max_rim_drift_mm=float(max(delta)))


def _geometry(route, survey, stages, base, rotation, target, jaw_tolerance):
    """Validate taught endpoints and screen the nominal loaded tray descent."""
    part, slot = route.part, route.slot
    profile = profile_for(survey)
    pick = _xyz(route.pick_m)
    top = survey['pick_top_z_m'][part]
    belt = OFFSETS['conveyor_pick_zone'][2]
    limit = BENCH['pick_tolerance_m']
    if not _number(top) or top <= belt or not _number(route.pick_radius_m):
        raise ValueError('Invalid measured part height or pick radius')
    stop = (*OFFSETS['conveyor_pick_zone'][:2], top)
    belt_check = survey.get('belt_check')
    if belt_check:
        check_pick_budget(route, stop, belt_check['stop_bound_mm'])
    if (_pick_error_mm(part, pick) > 1000*limit or dist(pick, stop) > route.pick_radius_m
            or _pick_error_mm(part, stop) > 1000*limit):
        raise ValueError('Taught pick outside the physical stopped-belt envelope')
    height = top-belt
    pick[2] -= height/2  # InspectPart specifies the top. FK follows the centre.
    near, far = SERVO['radial_window_m']
    if any(not near <= dist(p[:2], base[:2]) <= far for p in (pick, target)):
        raise ValueError('Target outside SO-101 radial reach')

    tcp = {}
    via = ('INSERT', 'WITHDRAW') if 'INSERT' in stages else ()
    for stage in ('ABOVE', 'GRASP', 'LIFT', 'TRANSFER', 'LOWER', 'RAISE', *via):
        local, orientation = forward(stages[stage])
        # Same vertical tool tolerance as the deterministic IK solver.
        if orientation[2, 2] < cos(radians(.3)):
            raise ValueError(f'Non-vertical tool at {stage}')
        frame = rotation@orientation
        if (slot != 'NG_ZONE' and stage in ('TRANSFER', 'LOWER', 'RAISE', *via)
                and abs(frame[0, 0]) < cos(radians(.3))):
            raise ValueError(f'Jaw axis misaligned with tray relief at {stage}')
        tcp[stage] = base+rotation@local, frame

    grasp, wrist = tcp['GRASP']
    # A single moving finger offsets the part from the URDF TCP. Carry the
    # measured grasp offset rigidly to LOWER. Never translate it during RELEASE.
    offset = wrist.T@(pick-grasp)
    if np.linalg.norm(offset) > limit:
        raise ValueError('Grasp FK outside the measured pick region')
    held = {stage: point+frame@offset for stage, (point, frame) in tcp.items()}
    for stage in ('ABOVE', 'LIFT'):
        if (belt_check and held[stage][2]-height/2 <=
                belt_check['frame_top_mm']/1000 + survey['measurement_uncertainty_m']):
            raise ValueError(f'Payload does not clear the measured conveyor frame at {stage}')
        if held[stage][2]-height/2 <= top or dist(held[stage][:2], pick[:2]) >= TEACH_LIMIT:
            raise ValueError(f'Expected vertical pick clearance at {stage}')
    drop = held['LOWER']
    is_ng = slot == 'NG_ZONE'
    for stage in ('TRANSFER', 'RAISE'):
        clearance = target[2] if is_ng else OFFSETS[slot.lower()+'_origin'][2]+profile.height_m
        if (held[stage][2]-height/2 <= clearance or held[stage][2] <= drop[2]
                or dist(held[stage][:2], target[:2]) >= TEACH_LIMIT):
            raise ValueError(f'Expected vertical placement clearance at {stage}')

    descent = None
    xy_mm = 1000*dist(drop[:2], target[:2])
    bottom_mm = 1000*(drop[2]-height/2-target[2])
    if is_ng:
        if xy_mm >= 1000*TEACH_LIMIT or bottom_mm <= 0:
            raise ValueError('NG release misses the configured destination')
    else:
        fit = survey['print_fit']
        if abs(bottom_mm-fit['drop_mm']) > fit['z_error_mm']:
            raise ValueError('Release height disagrees with the measured tray')
        # This is the total radial budget, not extra error to add to each axis.
        if xy_mm > fit['xy_error_mm']:
            raise ValueError(f'Release FK exceeds measured XY bound ({xy_mm:.4f} mm)')
        spec = '608ZZ' if part == 'DUMMY_608' else part
        od = fit['max_od_mm'][spec]
        label = f'{slot}/{route.index}'
        bore = fit['bore_mm'][label]
        for stage, high in zip(via, ('TRANSFER', 'RAISE')):
            point = held[stage]
            if (dist(point[:2], target[:2]) >= TEACH_LIMIT or point[2] >= held[high][2]
                    or (point[2]-height/2)*1000 <= fit['rim_z_mm'][label]+fit['z_error_mm']):
                raise ValueError(f'Expected taught waypoint above tray rim at {stage}')
        if (not all(map(_number, (od, bore))) or not 0 < od < bore
                or (min(bore, BENCH['tray']['pocket_diameter_m']*1000)-od)/2 <= fit['xy_error_mm']):
            raise ValueError('Insufficient radial clearance at release')
        descent = _descent(stages, base, rotation, offset, target, height, fit, label,
                           min(bore, BENCH['tray']['pocket_diameter_m']*1000), od)
        if profile.name == SUCTION_V2:
            descent['jaw_wall_mm'] = _wall_margin(route, stages, profile, fit, base, rotation, jaw_tolerance)
    return dict(part=part, slot=slot, index=route.index, fk_xy_mm=float(xy_mm), descent=descent,
                release_gap_mm=float(bottom_mm), pick_offset_mm=_pick_error_mm(part, route.pick_m))


def validate_routes(survey, routes, axes, *, require_dummy=False):
    """Validate the full commissioned route matrix without acquiring a device."""
    try:
        if not isinstance(routes, dict) or not all(isinstance(r, Route) for r in routes.values()):
            raise ValueError('Expected a route lookup table')
        if (len(axes) != len(ARM) or not all(isinstance(a, Axis) for a in axes)
                or len({a.motor_id for a in axes}) != len(ARM)):
            raise ValueError('Require six distinct measured axes')
        safety = CFG['safety_limits']
        for scale, attr in (('so101_max_vel_scale', 'velocity_limit'),
                            ('so101_max_acc_scale', 'acceleration_limit')):
            # The driver checks existing positive integer register settings.
            if (not _number(safety[scale]) or not 0 < safety[scale] <= .3
                    or any(safety[scale]*getattr(axis, attr) < 1 for axis in axes)):
                raise ValueError('No usable register range for '+scale)
        dummy = require_dummy or any(r.part == 'DUMMY_608' for r in routes.values())
        keys = list(_keys(dummy))
        if routes.keys() != set(keys):
            missing = [k for k in keys if k not in routes]
            extra = [k for k in routes if k not in keys]
            raise ValueError(f'Incomplete route coverage: missing={missing}, unexpected={extra}')
        base, rotation, targets = _survey(survey)
        bounds = _bounds()
        clear = None
        rows = []
        for key in keys:
            route = routes[key]
            try:
                if key != (route.part, route.slot, route.index):
                    raise ValueError('Route identity mismatch')
                start, stages = _encoded(route, axes, bounds)
                if clear is not None and start != clear:
                    raise ValueError('Different RETRACT_CLEAR between routes')
                clear = start
                rows.append(_geometry(route, survey, stages, base, rotation, targets[key[1:]],
                                      axes[-1].tolerance_tick*_TICK))
            except (ValueError, TypeError, KeyError, IndexError, OverflowError, ArmFault) as exc:
                raise ValueError(f'{key}: {exc}') from exc
    except (TypeError, KeyError, IndexError, OverflowError) as exc:
        raise ValueError(f'Invalid route inputs: {exc}') from exc
    ng = sum(r['slot'] == 'NG_ZONE' for r in rows)
    return dict(tray_profile=profile_for(survey).name, routes_checked=len(rows),
                tray_routes=len(rows)-ng, ng_routes=ng, dummy=dummy,
                motion_authorized=False, endpoints_only=False, cases=rows)


def _unique(pairs):
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError('Duplicate JSON property')
    return data


def _read(path):
    raw = path.read_bytes()
    return json.loads(raw, object_pairs_hook=_unique), sha256(raw).hexdigest()


def replay(paths):
    """Compare HIL actions against the field envelope, independent of sim flags."""
    limit = 1000*BENCH['pick_tolerance_m']
    rows = []
    for path in paths:
        data, _ = _read(path)
        if not isinstance(data, dict) or not data.get('cycles'):
            raise ValueError(f'No cycles in {path}')
        for i, cycle in enumerate(data['cycles']):
            part = cycle['response']['part_type']
            if part not in PARTS:
                raise ValueError(f'Unsupported part at {path} cycle {i}')
            xyz = _xyz(cycle['goal_xyz'])
            xy = 1000*dist(xyz[:2], OFFSETS['conveyor_pick_zone'][:2])
            error = _pick_error_mm(part, xyz)
            rows.append(dict(source=str(path), cycle=i, part=part, xy_mm=xy,
                             xyz_mm=error, outside=error > limit))
    return dict(motion_authorized=False, envelope_only=True, limit_mm=limit, total=len(rows),
                outside=sum(row['outside'] for row in rows), min_xy_mm=min(r['xy_mm'] for r in rows),
                max_xy_mm=max(r['xy_mm'] for r in rows), cases=rows)


def _template(require_dummy, insertion=False):
    return [dict(part=part, slot=slot, index=index, pick_m=[None]*3, pick_radius_m=None,
                 clear_rad=[None]*len(ARM), steps=[[s, [None]*len(ARM)] for s in
                 (INSERT_STAGES if insertion and slot != 'NG_ZONE' else STAGES)])
            for part, slot, index in _keys(require_dummy)]


def _teaching(items, axes):
    """Accept explicit radian lists or complete read-only field_arm snapshots."""
    from .field_arm import State, _angles

    bounds = _bounds()

    def position(value):
        if isinstance(value, list):
            return value
        if not isinstance(value, dict) or set(value) != set(ARM):
            raise ValueError('Expected six angles or an entire field_arm snapshot')
        records = [dict(value[name]) for name in ARM]
        angles = [rec.pop('position_rad') for rec in records]
        states = [State(**rec) for rec in records]
        if (not all(map(_number, angles)) or any(s.moving is not False for s in states)
                or any(type(s.tick) is not int for s in states)
                or tuple(angles) != tuple(_angles(states, axes, bounds))):
            raise ValueError('Stationary snapshot does not match the axis profile')
        return angles

    if not isinstance(items, list):
        raise ValueError('Expected a list of taught routes without prior hash bindings')
    for item in items:
        item['clear_rad'] = position(item['clear_rad'])
        item['steps'] = [[stage, position(q)] for stage, q in item['steps']]
    return route_map(items)


def _review(args):
    from .field_runtime import check_print

    _, axis_sha = _read(args.axes)
    axes = load_axes(args.axes)
    if sha256(args.axes.read_bytes()).hexdigest() != axis_sha:
        raise ValueError('Axes changed during review')
    survey, survey_sha = _read(args.survey)
    tray, tray_sha = _read(args.tray)
    survey['print_fit'] = check_print(tray, survey)
    bindings = dict(axes_sha256=axis_sha, survey_sha256=survey_sha, tray_sha256=tray_sha)
    if args.belt:
        data, bindings['belt_sha256'] = _read(args.belt)
        survey['belt_check'] = check_belt(data, survey)
    elif CFG['system']['mode'] == 'real':
        raise ValueError('Real route review requires measured --belt belt.json')
    if args.command == 'prepare':
        items, _ = _read(args.taught)
        routes = _teaching(items, axes)
    else:
        document, _ = _read(args.routes)
        if not isinstance(document, dict) or any(document.get(k) != v for k, v in bindings.items()):
            raise ValueError('Route files differ from the bound axes, survey or tray')
        routes = route_map(document['routes'])
    report = validate_routes(survey, routes, axes, require_dummy=args.require_dummy)
    if args.command == 'prepare':
        document = dict(**bindings, routes=[asdict(route) for route in routes.values()])
        dump(args.out, document, exclusive=True)
        report['candidate'] = str(args.out)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    for name in ('template', 'prepare', 'check'):
        sub = commands.add_parser(name)
        sub.add_argument('--require-dummy', action='store_true', help='Require all 13 DUMMY_608 routes')
        if name == 'template':
            sub.add_argument('--with-insertion', action='store_true',
                             help='Include measured INSERT and WITHDRAW waypoints on tray routes')
        if name != 'check':
            sub.add_argument('--out', type=Path, required=True, help='New .json file in logs/dev')
        if name != 'template':
            sub.add_argument('--config', type=Path, help='Local real/dev_test team configuration')
            sub.add_argument('--belt', type=Path, help='Measured V3 belt.json for real routes')
            for key in ('axes', 'survey', 'tray', 'routes' if name == 'check' else 'taught'):
                sub.add_argument('--'+key, type=Path, required=True)
    trial = commands.add_parser('replay')
    trial.add_argument('--config', type=Path, help='Local real/dev_test team configuration')
    trial.add_argument('trials', type=Path, nargs='+', help='HIL local.json files')
    args = parser.parse_args(argv)
    try:
        if getattr(args, 'config', None) is not None:
            from .field_host import activate
            activate(yaml.safe_load(args.config.read_text()))
        if args.command == 'template':
            items = _template(args.require_dummy, args.with_insertion)
            dump(args.out, items, exclusive=True)
            result = dict(template=str(args.out), routes=len(items), motion_authorized=False)
        elif args.command == 'replay':
            result = replay(args.trials)
        else:
            result = _review(args)
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))
        return int(bool(result.get('outside')))
    except (ArmFault, ValueError, TypeError, KeyError, IndexError, OverflowError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    raise SystemExit(main())
