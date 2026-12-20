"""Part A print-specific offline trajectories. Never send these poses to a motor."""
from functools import lru_cache
from math import asin, ceil, cos, hypot, isfinite, pi, sqrt

import numpy as np

from bearing_workcell.arm import joint_limits
from bearing_workcell.kinematics import _frames, _rotation, solve, TCP
from bearing_workcell.route_motion import RouteArm
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.tray_profile import SUCTION_V2, TEAM_PRINT, profile_for
from bearing_workcell.team_tray import (INNER, OUTER, SLOT_W,
                                         STEM_D, STEM_H, TOP)
from check_route_transfer import interpolate, path
from check_team_tray import meshes, transformed, under

# Only applies to the team's printed tray. Heights and distances in mm.
OVER = 54.
GUIDE = 26.
DROP = 3.4
RELEASE_TRAVEL = .022  # radians from predicted first contact
RELIEF = .84           # retract the fixed face while opening the opposite jaw
PARTS = BENCH['bearings']
PITCH = 1000*BENCH['pocket_pitch_m']
ORIENTATION = np.diag([-1., -1., 1.])
# team_tray.design uses 48 chords per retained sector. Check the inscribed radius.
FACET = cos((pi-2*asin(SLOT_W/(2*INNER)))/96)
NOMINAL = {name: round(od*1000, 6) for name, (_, od, _, _) in PARTS.items()}


@lru_cache(maxsize=1)
def _geometry():
    fixed, moving, hinge = meshes()
    return (fixed-TCP)*1000 @ ORIENTATION, moving, hinge


def _moving(angle):
    _, moving, hinge = _geometry()
    return (transformed(moving @ _rotation(0, 0, angle).T, hinge)-TCP)*1000 @ ORIENTATION


@lru_cache(maxsize=24)
def grasp(diameter, height):
    """Ideal tangent planes only. The fixed finger sets an eccentric payload centre."""
    fixed, moving, _ = _geometry()
    edge = under(fixed, height/2)[:, 0].min()
    bias = float(edge-diameter/2)
    def opening(q):
        return edge-under(_moving(q), height/2)[:, 0].max()
    low, high = 0., BENCH['handoff']['open_rad']
    if not opening(low) < diameter < opening(high-RELEASE_TRAVEL):
        raise ValueError('No modelled grasp and release stroke for this diameter')
    for _ in range(22):
        mid = (low+high)/2
        if opening(mid) < diameter:
            low = mid
        else:
            high = mid
    # Enclose the swept mesh with a bound for the nearest sampled hinge angle.
    angles = np.linspace(high, high+RELEASE_TRAVEL, 43)
    pad = np.linalg.norm(moving[..., :2], axis=2).max()*1000*np.diff(angles).max()/2
    return high, bias, float(pad), float(opening(angles[-1])-diameter-RELIEF)


@lru_cache(maxsize=3)
def _jaw_cloud(diameter, height):
    """Store only the low triangles used by the clipper, in the nominal table attitude."""
    q, _, _, _ = grasp(diameter, height)
    fixed, _, _ = _geometry()
    pieces = [fixed]
    for a in np.linspace(q, q+RELEASE_TRAVEL, 43):
        jaw = _moving(a)
        pieces.append(jaw[jaw[:, :, 2].min(axis=1) < TOP*1000+STEM_H*1000])
    return np.concatenate(pieces)


@lru_cache(maxsize=256)
def _section(diameter, height, ceiling):
    if ceiling >= (TOP+STEM_H)*1000:
        raise ValueError('Jaw envelope exceeds checked section')
    vertices = under(_jaw_cloud(diameter, height), ceiling)
    if not len(vertices):
        # No part of either finger can reach this obstacle height.
        return (0., 0., 0.)
    return (float(vertices[:, 0].min()), float(vertices[:, 0].max()),
            float(abs(vertices[:, 1]).max()))


def print_ticks(angles, stage, diameter):
    """Encode the vertical 608ZZ stroke on the SO-101 joint grid.

    Independent pitch rounding can move the tip sideways by a full wrist tick.
    Advance shoulder and elbow on a common integer sum, then counter-rotate
    the wrist. No physical pocket location or simulated contact is an input.
    """
    from bearing_workcell.field_arm import _TICK
    units = angles/_TICK
    ticks = np.rint(units)
    if diameter >= NOMINAL['608ZZ'] and stage in ('insert', 'open', 'withdraw'):
        progress = units[:, 1]+units[:, 2]
        grid = np.rint(progress)
        if stage == 'open':
            # The opening stroke uses opposing shoulder and elbow motion.
            # Use the same synchronized fraction as the gripper, bounded
            # by the two quantized vertical poses, including the held pose.
            span = units[-1, 5]-units[0, 5]
            if not span > 0:
                raise ValueError('Expected a positive opening stroke')
            u = (units[:, 5]-units[0, 5])/span
            ticks[:, 2] = grid-ticks[:, 1]
            start, end = ticks[[0, -1], 1:3]
            ticks[:, 1:3] = np.rint(start+u[:, None]*(end-start))
        else:
            # During a vertical stroke both axes move in the same direction.
            # Sample shoulder at the shared tick crossing to avoid reversals.
            sign = 1 if stage == 'insert' else -1
            if np.any(sign*np.diff(progress) < 0):
                raise ValueError('Non-monotone vertical pitch trajectory')
            shoulder = np.interp(sign*grid, sign*progress, units[:, 1])
            shoulder[grid == grid[0]] = units[0, 1]
            shoulder[grid == grid[-1]] = units[-1, 1]
            ticks[:, 1] = np.rint(shoulder)
            ticks[:, 2] = grid-ticks[:, 1]
        ticks[:, 3] = np.rint(units[:, 1:4].sum(axis=1))-ticks[:, 1:3].sum(axis=1)
        low, high = _frames()[1]
        if np.any((ticks[:, :5]*_TICK < low) | (ticks[:, :5]*_TICK > high)):
            raise ValueError('Quantized print route exceeds SO-101 joint limits')
    return ticks*_TICK


def _sample(command, seconds, ticks, stage, diameter):
    """Bound chord error over each controller interval, retaining all exact knots."""
    knots = command.points
    q = np.array([p.positions[:5] for p in knots])
    v = np.array([p.velocities[:5] for p in knots])
    times = [p.time_from_start.sec+p.time_from_start.nanosec*1e-9 for p in knots]
    dt = np.diff(times)[:, None]
    # Derivative of a cubic Bezier segment has three quadratic control values.
    middle = 3*np.diff(q, axis=0)/dt-v[1:]-v[:-1]
    speed = max(abs(np.vstack([v, middle])).sum(axis=1))
    accel = max(abs(np.vstack([2*(middle-v[:-1])/dt, 2*(v[1:]-middle)/dt])).sum(axis=1))
    link_mm = 1000*sum(np.linalg.norm(f[:3, 3]) for f in _frames()[0])
    # Add a conservative tool length for any payload or jaw point.
    bound = (link_mm+250)*(accel+speed**2)
    count = max(501, 1+ceil(seconds*sqrt(bound/(8*.002))))
    traj = interpolate(command, max(2001, count) if ticks else count)
    if ticks:
        traj = print_ticks(traj, stage, diameter)
    tcp, rot = path(traj, rotation=True)
    return tcp*1000, rot, bound*(seconds/(count-1))**2/8


def _command(arm, start, destination, operation, ticks, diameter, middle=None):
    arm.position = start
    if operation == 'carry':
        cmd, duration = arm.planned_transfer(destination)
    elif middle is not None:
        cmd, duration = arm.planned_descent(middle, destination)
    else:
        cmd, duration = arm.planned_move(destination)
    return _sample(cmd, duration, ticks, operation, diameter), dict(
        phase=operation, seconds=duration,
        knots=[dict(t_ns=p.time_from_start.sec*10**9+p.time_from_start.nanosec,
                    q_rad=list(p.positions), velocity_rad_s=list(p.velocities)) for p in cmd.points])


@lru_cache(maxsize=40)
def _plan(x, y, floor, diameter, height, ticks):
    grip, bias, _, _ = grasp(diameter, height)
    opened = grip+RELEASE_TRAVEL
    arm = RouteArm.__new__(RouteArm)
    arm.limits = joint_limits()
    def ik(z, released=False):
        return solve((x-bias+(RELIEF if released else 0.))/1000, y/1000, z/1000,
                     opened if released else grip)
    pick_x, pick_y, _ = OFFSETS['conveyor_pick_zone']
    start = solve(pick_x-bias/1000, pick_y, BENCH['handoff']['lift_pose_m'], grip)
    release = floor+height/2+DROP
    if not 0 < release < GUIDE < OVER:
        raise ValueError('Invalid measured approach heights')
    phases = [_command(arm, start, ik(OVER), 'carry', ticks, diameter)]
    for stage, z0, z1, out in [('approach', OVER, GUIDE, False), ('insert', GUIDE, release, False),
                                ('withdraw', release, GUIDE, True), ('raise', GUIDE, OVER, True)]:
        if stage == 'withdraw':
            phases.append(_command(arm, ik(release), ik(release, True), 'open', ticks, diameter))
        phases.append(_command(arm, ik(z0, out), ik(z1, out), stage, ticks, diameter,
                               ik((z0+z1)/2, out)))
    return phases


def _extents(data, bias, diameter, height):
    pos, rot, pad = data
    center = pos-rot[:, :, 0]*bias
    tilt = np.linalg.norm(rot[:, :2, 2], axis=1)
    radius = diameter/2 + height/2*tilt + pad
    bottom = center[:, 2]-height/2*abs(rot[:, 2, 2])-diameter/2*tilt-pad
    return center, radius, bottom


def _prior_radius(bore, diameter):
    # A small bearing can protrude beyond the nominal circle in the 12 mm relief.
    h = SLOT_W*500
    return diameter/2 + sqrt((bore/2)**2-h*h)-sqrt((diameter/2)**2-h*h)


def _floor(row):
    return row['seat_z_mm']


def _rim(row):
    return row['rim_z_mm']


def _check(label, part, survey, ods, ticks=False):
    profile = profile_for(survey)
    targets = survey['pockets']
    site = targets[label]
    x, y = site['x_mm'], site['y_mm']
    diameter, height = ods[part], 1000*PARTS[part][2]
    xy, dz, handle = (survey[k] for k in ('xy_error_mm', 'z_error_mm', 'handle_error_mm'))
    grip, bias, swing, opened_gap = grasp(diameter, height)
    phases = _plan(x, y, _floor(site), diameter, height, ticks)
    carry = phases[0][0]
    pos, rot, pad = carry
    fixed, _, _ = _geometry()
    jaw = _moving(grip)
    # Bound the vertical extent at every sampled tilt, including inclined transfers.
    boxes = np.array([[mesh.min(axis=(0, 1)), mesh.max(axis=(0, 1))] for mesh in (fixed, jaw)])
    z_axes = rot[:, 2, :] @ ORIENTATION
    tip = np.minimum(z_axes[:, None, :]*boxes[:, 0], z_axes[:, None, :]*boxes[:, 1]).sum(axis=2)
    centre, radius, bottom = _extents(carry, bias, diameter, height)
    obstacle = max(map(_rim, targets.values())) + 1000*(profile.height_m-profile.top_m) + handle + dz
    gaps = dict(carry_part=bottom.min()-obstacle,
                carry_jaw=(pos[:, 2]+tip.min(axis=1)).min()-pad-obstacle)
    # The two inbound vertical segments are checked at actual FK XY, not commanded XY.
    bore = min(site['bore_mm'], INNER*2000)*FACET/2
    for (data, _) in phases[1:3]:
        center, r, low = _extents(data, bias, diameter, height)
        drift = np.linalg.norm(center[:, :2]-[x, y], axis=1)
        near = low <= _rim(site)+dz+2*data[2]
        if near.any():
            near[:-1] |= near[1:]
            near[1:] |= near[:-1]
            gaps['bore'] = min(gaps.get('bore', bore), bore-(r+drift)[near].max()-xy)
        gaps['seat'] = min(gaps.get('seat', OVER), low.min()-_floor(site)-dz)
    gaps['bore'] = min(gaps.get('bore', bore), bore-(r+drift)[-1]-xy)
    gaps['capture'] = _rim(site)-(_floor(site)+DROP+dz)-data[2]
    # Both jaws sweep inside the same relief on descent, opening AND retraction.
    local = phases[1:]
    tcp = np.vstack([d[0] for d, _ in local])
    deviations = [np.linalg.norm(d[1]-ORIENTATION, axis=(1, 2)).max()/sqrt(2) for d, _ in local]
    length = max(np.linalg.norm(f, axis=2).max() for f in (fixed, jaw))
    inflate = length*max(deviations)+max(d[2] for d, _ in local)+swing
    if ticks:
        from bearing_workcell.field_arm import _TICK
        inflate += _TICK/2*np.linalg.norm(_geometry()[1][:, :, :2], axis=2).max()*1000
    zmin = tcp[:, 2].min()-inflate-dz
    low_tip = _jaw_cloud(diameter, height)[:, :, 2].min()
    def clip(z):
        return _section(diameter, height, ceil((z-zmin)*100)/100)
    dx, dy = tcp[:, 0]-x, abs(tcp[:, 1]-y).max()
    same_row = [row for name, row in targets.items() if abs(y-row['y_mm']) < PITCH/2]
    half_slot = SLOT_W*500
    max_rim = max(map(_rim, same_row))
    gaps['jaw_slot'] = (half_slot-clip(max_rim)[2]-dy-inflate-xy
                        -max(abs(y-other['y_mm']) for other in same_row))
    gaps['jaw_floor'] = zmin+low_tip-max(map(_floor, same_row))
    gaps['jaw_bottom'] = zmin+low_tip-max_rim+(profile.top_m-profile.groove_m)*1000
    row_half = min(abs(y-OFFSETS[k][1]*1000) for k in ('slot_a_origin', 'slot_b_origin'))
    side = row_half-(profile.pad_radius_m or STEM_D/2)*1000-handle-xy
    gaps['jaw_handle'] = side-clip(obstacle-dz)[2]-dy-inflate
    gaps['part_handle'] = side-max(
        (np.abs(c[:, 1]-y)+rad).max() for c, rad, _ in
        (_extents(d, bias, diameter, height) for d, _ in phases[1:3]))
    if profile.name == SUCTION_V2:
        # The stacking wall is higher than the bearing lip. Clip the swept jaws at
        # wall height, including residuals. Restrict Y to the straight X-wall span
        # so the rounded inside corners cannot be counted as free space.
        slot = label.split('/')[0]
        sx, sy, sz = np.array(OFFSETS[slot.lower()+'_origin'])*1000
        hx, hy = np.array(profile.wall_half_m)*1000
        corner = profile.wall_corner_m*1000
        wall = max(obstacle-dz, sz+profile.height_m*1000+handle)
        left, right, half_y = clip(wall)
        room = min(hx+tcp[:, 0].min()-sx+left, hx-tcp[:, 0].max()+sx-right,
                   hy-corner-abs(tcp[:, 1]-sy).max()-half_y)
        gaps['jaw_wall'] = room-inflate-xy-handle
        # The circular load fits the other inscribed rectangle: full Y extent,
        # stopping short of both corners along X. No corner volume is assumed.
        gaps['part_wall'] = min(
            (np.minimum(hx-corner-abs(c[:, 0]-sx), hy-abs(c[:, 1]-sy))-rad).min()
            for c, rad, _ in (_extents(d, bias, diameter, height) for d, _ in phases[1:3]))-xy-handle
        if grip+RELEASE_TRAVEL > profile.open_limit_rad:
            raise ValueError('Opening exceeds the v2 tray limit')
    for name, other in targets.items():
        if name == label:
            continue
        sx, sy = other['x_mm']-x, other['y_mm']-y
        spacing = hypot(sx, sy)
        gaps['pitch'] = min(gaps.get('pitch', PITCH), spacing-2*OUTER*1000)
        for prior, (_, _, thickness, _) in PARTS.items():
            # Smallest prior OD can slide furthest into the lateral U opening.
            radius = _prior_radius(max(INNER*2000, other['bore_mm']), NOMINAL[prior])
            left, right, width = clip(_floor(other)+1000*thickness)
            gap = max(abs(sy)-width-dy,
                      sx-right-dx.max() if sx >= 0 else left+dx.min()-sx)
            gaps['jaw_neighbour'] = min(gaps.get('jaw_neighbour', PITCH), gap-radius-inflate-xy)
    pull = np.vstack([data[0] for data, _ in phases[-2:]])
    pull_drift = abs(pull[:, 0]-x+bias-RELIEF).max()
    gaps['withdraw_opening'] = min(RELIEF, opened_gap)-xy-inflate-pull_drift
    return dict(pocket=label, spec=part, target_mm=[x, y, _floor(site)], bias_mm=bias,
                hold_rad=grip, open_rad=grip+RELEASE_TRAVEL,
                samples=sum(len(d[0]) for d, _ in phases), path=[k for d, k in phases],
                margins_mm={k: round(float(v), 6) for k, v in gaps.items()},
                risks=[k for k, v in gaps.items() if v <= 0 or not np.isfinite(v)])


def evaluate(survey, max_od_mm=None, *, ticks=False, include_paths=True):
    """Replan at the measured centres, charging only independently bounded residuals."""
    from field_tray import reference, validate
    validate(survey)
    ods = NOMINAL if max_od_mm is None else max_od_mm
    if (not isinstance(ods, dict) or ods.keys() != NOMINAL.keys()
            or any(type(v) not in (float, int) or not isfinite(v)
                   or not NOMINAL[k] <= v <= NOMINAL[k]+BENCH['inspection']['diameter_tolerance_m']*1000
                   for k, v in ods.items())):
        raise ValueError('Require the three upper OD bounds in mm, including measurement error')
    # Gross translation and frame mistakes must not silently move the workcell.
    grid = reference(profile_for(survey).name)
    for key, ref in grid.items():
        row = survey['pockets'][key]
        if any(abs(row[k]-ref[k]) >= PITCH/2 for k in ('x_mm', 'y_mm', 'rim_z_mm', 'seat_z_mm')):
            raise ValueError('Check pocket identity, frame and units: '+key)
    results = []
    for part in PARTS:
        for key in grid:
            try:
                result = _check(key, part, survey, ods, ticks)
            except ValueError as exc:
                result = dict(pocket=key, spec=part, margins_mm={}, risks=['geometry'], reason=str(exc))
            if not include_paths:
                result.pop('path', None)
            results.append(result)
    rejected = sum(bool(r['risks']) for r in results)
    minima = {k: min(r['margins_mm'][k] for r in results if k in r['margins_mm'])
              for k in sorted(set().union(*(r['margins_mm'] for r in results)))}
    return dict(evaluated=len(results), rejected=rejected, minimum_mm=minima, cases=results,
                max_od_mm=ods, motion_authorized=False, tick_sampling=ticks, inputs=survey,
                approach_mm=OVER, guide_mm=GUIDE, drop_mm=DROP, release_shift_mm=RELIEF)


def sweep(tray_profile=TEAM_PRINT):
    """Eight corner installations. Offset each tray oppositely, reteach and sample discrete axes."""
    from itertools import product
    from field_tray import reference
    rows = []
    for tx, ty, tz in product((-.5, .5), repeat=3):
        centres = reference(tray_profile)
        for key, row in centres.items():
            sign = 1 if key.startswith('SLOT_A/') else -1
            for k, shift in zip(('x_mm', 'y_mm', 'rim_z_mm', 'seat_z_mm'), (tx, ty, tz, tz)):
                row[k] += sign*shift
        test = dict(pockets=centres, xy_error_mm=.15, z_error_mm=.5, handle_error_mm=.5)
        if tray_profile != TEAM_PRINT:
            test['tray_profile'] = tray_profile
        report = evaluate(test, ticks=True, include_paths=False)
        rows.append(dict(slot_a_offset_mm=[tx, ty, tz], slot_b_offset_mm=[-tx, -ty, -tz], **report))
    return dict(installations=rows, evaluated=sum(r['evaluated'] for r in rows),
                rejected=sum(r['rejected'] for r in rows), motion_authorized=False)
