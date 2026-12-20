"""Offline screen for the team T-handle and Part B suction v2 prints. Never authorizes motion."""
import argparse
from functools import lru_cache
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import numpy as np
import yaml

from check_route_transfer import interpolate, path
from check_team_tray import measure
from bearing_workcell.arm import joint_limits
from bearing_workcell.route_motion import RouteArm
from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.field_calibration import TEACH_LIMIT
from bearing_workcell.kinematics import solve
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.tray_policy import HOLD_MS, MAX_XY_ERROR_MM, check_xy_error_mm
from bearing_workcell.team_tray import INNER, THROUGH_R, check_shell, design
from bearing_workcell.tray_profile import SUCTION_V2, TEAM_PRINT, V2_SHA256, V2_STL, profile_for

HAND = BENCH['handoff']
SLOTS = ('SLOT_A', 'SLOT_B')
KEYS = ('x_mm', 'y_mm', 'seat_z_mm', 'rim_z_mm', 'bore_mm')
BUDGETS = ('xy_error_mm', 'z_error_mm', 'handle_error_mm')


def reference(tray_profile=TEAM_PRINT):
    """Coordinates relative to the worktable marker, not Gazebo world."""
    profile = profile_for(dict(tray_profile=tray_profile))
    coordinates = {}
    for slot in SLOTS:
        x, y, z = OFFSETS[slot.lower()+'_origin']
        for i, (dx, dy) in enumerate(profile.pockets()):
            values = (x+dx, y+dy, z+profile.seat_m, z+profile.top_m, 2*INNER)
            coordinates[f'{slot}/{i}'] = dict(zip(KEYS, [round(v*1000, 6) for v in values]))
    return coordinates


def template(tray_profile=TEAM_PRINT):
    data = dict(**dict.fromkeys(BUDGETS), pockets={k: dict.fromkeys(KEYS) for k in reference(tray_profile)})
    if tray_profile != TEAM_PRINT:
        data['tray_profile'] = tray_profile
    return data


def validate(survey):
    def numeric(value):
        return type(value) in (int, float) and isfinite(value)

    profile = profile_for(survey)
    grid = reference(profile.name)
    if (set(survey) - {'tray_profile'} != {*BUDGETS, 'pockets'}
            or not isinstance(survey['pockets'], dict)
            or set(survey['pockets']) != set(grid)
            or any(not numeric(survey[k]) or survey[k] < 0 for k in BUDGETS)):
        raise ValueError('Require error bounds in mm and all 12 measured pocket centres')
    for label, row in survey['pockets'].items():
        if (not isinstance(row, dict) or set(row) != set(KEYS)
                or not all(map(numeric, row.values())) or not 0 < row['seat_z_mm'] < row['rim_z_mm']
                or not THROUGH_R*2000 < row['bore_mm'] < BENCH['pocket_pitch_m']*1000):
            raise ValueError(f'Check measurements and millimetre units for {label}')
        if profile.name == SUCTION_V2:
            # The wall and suction pad are located relative to the surveyed slot origin.
            # Do not accept a 32x32 report relabelled as a v2 print.
            ref = grid[label]
            if (np.hypot(row['x_mm']-ref['x_mm'], row['y_mm']-ref['y_mm']) >= TEACH_LIMIT*1000
                    or any(abs(row[key]-ref[key]) >= TEACH_LIMIT*1000 for key in ('seat_z_mm', 'rim_z_mm'))):
                raise ValueError('Wrong v2 pocket or slot datum: '+label)


def verify_v2(path):
    # Use B's checked-in CAD, never the A fixture or a second generated copy.
    data = path.read_bytes()
    if sha256(data).hexdigest() != V2_SHA256:
        raise ValueError('Unreviewed v2 tray or wrong STL units')
    faces = np.frombuffer(data, offset=84, dtype=[
        ('n', '<f4', 3), ('xyz', '<f4', (3, 3)), ('tag', '<u2')])['xyz']
    return check_shell(faces.astype(float)), {V2_STL: V2_SHA256}


def verify_exports(folder):
    """Reject mixed versions, stale exports and unit errors before screening any path."""
    faces = design()
    volume = check_shell(faces)
    paths = []
    for unit, scale in [('m', 1), ('mm', 1000)]:
        stl = dev_path(folder/f'team-tray-{unit}.stl')
        paths.append(stl)
        with stl.open('rb') as f:
            header = f.read(84)
        if (len(header) != 84 or int.from_bytes(header[-4:], 'little') != len(faces)
                or stl.stat().st_size != 84 + len(faces)*50):
            raise ValueError(f'Unexpected STL triangle count in {stl}')
        data = np.fromfile(stl, offset=84, dtype=[
            ('n', '<f4', 3), ('xyz', '<f4', (3, 3)), ('tag', '<u2')])
        if not np.array_equal(data['xyz'], np.float32(faces * scale)):
            raise ValueError(f'Geometry or units mismatch in {stl}')
    archive = dev_path(folder/'team-tray.3mf')
    paths.append(archive)
    with ZipFile(archive) as zf:
        tree = ET.fromstring(zf.read('3D/3dmodel.model'))
    item, = tree.iterfind('.//{*}item')
    obj, = tree.iterfind('.//{*}object')
    if (tree.get('unit') != 'millimeter' or item.get('transform')
            or item.get('objectid') != obj.get('id')):
        raise ValueError('Unexpected 3MF reference or units')
    vertices = np.array([[float(v.get(k)) for k in 'xyz'] for v in tree.iterfind('.//{*}vertex')])
    tris = np.array([[int(t.get(k)) for k in ('v1', 'v2', 'v3')]
                     for t in tree.iterfind('.//{*}triangle')])
    if (tris.shape != faces.shape[:2] or tris.min() < 0 or tris.max() >= len(vertices)
            or not np.allclose(vertices[tris], faces*1000, rtol=0, atol=1e-6)):
        raise ValueError('Unexpected 3MF geometry')
    return volume, {s.name: sha256(s.read_bytes()).hexdigest() for s in paths}


@lru_cache(maxsize=72)
def descent(label, spec, approach_mm):
    """Simulated guided descent to the PRINT seat, retaining all trajectory knots."""
    ref = reference()[label]
    x, y = ref['x_mm']/1000, ref['y_mm']/1000
    _, diameter, height, _ = BENCH['bearings'][spec]
    release = ref['seat_z_mm']/1000 + height/2 + HAND['drop_clearance_m']
    upper = approach_mm / 1000
    arm = RouteArm.__new__(RouteArm)
    arm.limits = joint_limits()
    arm.position, middle, target = [
        solve(x, y, z, HAND['hold_rad']) for z in (upper, (upper+release)/2, release)]
    command, _ = arm.planned_descent(middle, target)
    xyz, axes = path(interpolate(command, 501))
    tilt = np.linalg.norm(axes[:, :2], axis=1)
    radius = diameter/2 + height/2*tilt
    bottom = xyz[:, 2] - height/2*np.abs(axes[:, 2]) - diameter/2*tilt
    return xyz[:, :2]*1000, radius*1000, bottom*1000


def screen(stats, survey, approach_mm, jaw_profile):
    """Nominal commanded XY stays unchanged. A survey can only reveal lost margin."""
    validate(survey)
    reference_grid = reference()
    cases = [p for p in stats['payload_paths'] if p['approach_mm'] == approach_mm]
    expected = {(i, j, spec) for i in range(2) for j in range(6) for spec in BENCH['bearings']}
    if len(cases) != len(expected) or {(p['slot'], p['idx'], p['spec']) for p in cases} != expected:
        raise ValueError('Expected both slots with six pockets and all three bearings')
    xy_err, z_err, handle_err = (survey[k] for k in BUDGETS)
    displacement = max(abs(survey['pockets'][key][k]-ref[k])
                       for key, ref in reference_grid.items() for k in ('x_mm', 'y_mm'))
    expansion = max(0., max(r['bore_mm']/2 - INNER*1000 for r in survey['pockets'].values()))
    results = []
    for row in cases:
        key = f"{SLOTS[row['slot']]}/{row['idx']}"
        measured = survey['pockets'][key]
        xy, radius, bottom = descent(key, row['spec'], approach_mm)
        radial = np.linalg.norm(xy - [measured['x_mm'], measured['y_mm']], axis=1) + radius
        # Assume the full bore radius even in the chamfer. Include the release pose.
        near = bottom-z_err <= measured['rim_z_mm']
        near[-1] = True
        margins = dict(
            bore=measured['bore_mm']/2 - radial[near].max() - xy_err,
            seat=bottom.min() - z_err - measured['seat_z_mm'],
            inside_rim=measured['rim_z_mm'] - (bottom[-1]+z_err),
            handle=row['handle_mm'] - max(xy_err, z_err) - handle_err)
        results.append(dict(pocket=key, spec=row['spec'], samples=len(bottom),
                            margins_mm={k: round(float(v), 5) for k, v in margins.items()},
                            risks=[k for k, v in margins.items() if v <= 0]))
    jaws = stats['jaws']
    # Jaw margins are at the nominal Z and nominal wrist orientation only. Avoid
    # extrapolating a 2D separation bound to a changed vertical cross-section.
    same_z = z_err == 0 and all(all(survey['pockets'][key][k] == ref[k]
                                for k in ('seat_z_mm', 'rim_z_mm'))
                             for key, ref in reference_grid.items())
    jaw_gap = jaws[jaw_profile]['neighbour_x_mm']-xy_err-displacement-expansion
    return dict(approach_mm=approach_mm, open_rad=jaws[jaw_profile+'_open_rad'],
                evaluated=len(results), rejected=sum(bool(r['risks']) for r in results),
                minimum_mm={k: min(r['margins_mm'][k] for r in results)
                            for k in results[0]['margins_mm']},
                jaw_neighbour_x_at_nominal_z_mm=round(jaw_gap, 5) if same_z else None,
                jaw_recheck_required=bool(not same_z or jaw_gap <= 0), cases=results)


def review(folder, measured=None, *, max_od_mm=None, sweep=False, tray_profile=TEAM_PRINT):
    from print_routes import evaluate, sweep as corner_sweep
    folder = dev_path(folder)
    nominal = dict(pockets=reference(tray_profile), **dict.fromkeys(BUDGETS, 0.))
    if tray_profile != TEAM_PRINT:
        nominal['tray_profile'] = tray_profile
    profile = (json.loads(measured.read_text(encoding='utf-8')) if measured else
               dict(nominal, xy_error_mm=MAX_XY_ERROR_MM, z_error_mm=.5, handle_error_mm=.5))
    validate(profile)
    if profile_for(profile).name != tray_profile:
        raise ValueError('Selected tray and measurements disagree')
    report = dict(tray_profile=tray_profile, geometry_only=True, motion_authorized=False,
                  physical_grasp_validated=False, reference_mm=nominal['pockets'], screens={})
    if tray_profile == SUCTION_V2:
        mesh = Path(__file__).resolve().parents[2]/'bearing_logistics/meshes/tray'/V2_STL
        volume, digests = verify_v2(mesh)
        folder.mkdir(parents=True, exist_ok=True)
        report.update(export_sha256=digests, volume_cm3=volume*1e6)
    else:
        # These historical paths and handle geometry apply only to the T print.
        volume, digests = verify_exports(folder)
        stats = measure(volume)
        delta = stats['delta_open_bench_z_mm']
        report.update(export_sha256=digests, volume_cm3=stats['volume_cm3'],
                      delta_open_bench_z_mm=delta,
                      old_command_bottom_vs_print_seat_mm=round(HAND['drop_clearance_m']*1000-delta, 5),
                      positive_separation_at_hold_mm=stats['jaws']['positive_separation_at_hold_mm'])
        surveys = ({'measured': profile} if measured else
                   {'design': nominal, 'hypothetical_xy_0.5_mm': dict(nominal, xy_error_mm=.5)})
        for label, survey in surveys.items():
            report['screens'][label] = dict(
                inputs=survey,
                configured=screen(stats, survey, HAND['pre_place_m']*1000, 'configured'),
                hypothesis=screen(stats, survey, 48., 'candidate'))
    # Keep out-of-policy measurements visible for diagnosis without authorizing use.
    try:
        check_xy_error_mm(profile['xy_error_mm'])
        within_limit = True
    except ValueError:
        within_limit = False
    report['tray_control'] = dict(hold_ms=HOLD_MS, max_xy_error_mm=MAX_XY_ERROR_MM,
                                  residual_accepted=within_limit)
    report['corrected'] = evaluate(profile, max_od_mm)
    report['source'] = 'measured' if measured else 'assumptions'
    report['od_source'] = 'lot_max' if max_od_mm is not None else 'bench'
    if sweep:
        report['corner_stress'] = corner_sweep(tray_profile)
    if measured is None:
        blank = dev_path(folder/'measurements-template.json')
        if not blank.exists():
            dump(blank, template(tray_profile), exclusive=True)
    output = folder/('preflight-measured.json' if measured else 'preflight.json')
    dump(output, report, exclusive=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--folder', type=Path, required=True)
    parser.add_argument('--tray-profile', choices=(TEAM_PRINT, SUCTION_V2), default=TEAM_PRINT)
    parser.add_argument('--config', type=Path, help='Reviewed local real/dev_test offsets for measured data')
    parser.add_argument('--measurements', type=Path)
    parser.add_argument('--max-od', type=Path, help='JSON with upper lot diameters in mm')
    parser.add_argument('--sweep', action='store_true', help='Also replay eight synthetic installations')
    args = parser.parse_args()
    if args.config:
        from bearing_workcell.field_host import activate
        activate(yaml.safe_load(args.config.read_text()))
    bounds = json.loads(args.max_od.read_text()) if args.max_od else None
    if args.max_od and not isinstance(bounds, dict):
        parser.error('Expected the three upper OD bounds')
    result = review(args.folder, args.measurements, max_od_mm=bounds, sweep=args.sweep,
                    tray_profile=args.tray_profile)
    for kind, screens in result['screens'].items():
        for name in ['configured', 'hypothesis']:
            item = screens[name]
            print(kind, name, item['rejected'], '/', item['evaluated'], 'payload risks',
                  item['minimum_mm'], 'jaw X (mm)', item['jaw_neighbour_x_at_nominal_z_mm'])
    corrected = result['corrected']
    print('print routes', corrected['rejected'], '/', corrected['evaluated'],
          'risks', corrected['minimum_mm'])
    stress = result.get('corner_stress')
    if stress:
        print('synthetic offsets and tick rounding', stress['rejected'], '/', stress['evaluated'], 'risks')
    print('Offline screen only. No motion authorization.')
    if not result['tray_control']['residual_accepted']:
        print('Reject calibration: measured radial residual must be positive and at most',
              MAX_XY_ERROR_MM, 'mm including uncertainty.')
        raise SystemExit(1)
    if corrected['rejected'] or (stress and stress['rejected']):
        raise SystemExit(1)
