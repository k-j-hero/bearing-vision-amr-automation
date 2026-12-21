"""Synthetic pose fixture for tests only. No device, servo driver or training data."""
from functools import lru_cache
from itertools import product
from math import ceil, dist, floor
from pathlib import Path

import yaml

from bearing_workcell.field_arm import Axis, _TICK
from bearing_workcell.field_cycle import INSERT_STAGES, Route, STAGES
from bearing_workcell.hil_action import PARTS, part_height
from bearing_workcell.kinematics import _frames, forward, solve
from bearing_workcell.settings import ARM, BENCH, OFFSETS, SHARE
from bearing_workcell.team_tray import SEAT, TOP, pockets
from bearing_workcell.tray_policy import HOLD_MS, MAX_XY_ERROR_MM


@lru_cache(maxsize=128)
def _pose(x, y, z):
    # Rounding each joint independently can compound the TCP error. Check
    # the two bracketing encoder ticks per joint (at most 32 combinations).
    angles = solve(x, y, z)[:-1]
    target, _ = forward(angles)
    options = []
    for angle, low, high in zip(angles, *_frames()[1], strict=True):
        tick = angle/_TICK
        options.append([i*_TICK for i in range(floor(tick), ceil(tick)+1)
                        if low <= i*_TICK <= high])

    def error(q):
        point, frame = forward(q)
        # Same 0.1 m/rad orientation weighting as joints_for_tcp.
        tilt = dist(frame[:, 2], (0, 0, 1))
        jaw = dist(frame[:, 0], (1, 0, 0))
        return dist(point, target)**2 + .1**2*(tilt**2 + jaw**2)

    return min(product(*options), key=error)


def example(include_dummy=False):
    """Return fresh survey, {(part, slot, index): Route}, axes for an offline check."""
    axes = tuple(Axis(i, 2048, (-1)**i, 0, 4095, 0, 80, 40, 1, 3000)
                 for i in range(1, len(ARM)+1))
    x, y, belt = OFFSETS['conveyor_pick_zone']
    offsets = {k: list(OFFSETS[k]) for k in ('conveyor_pick_zone', 'so101_base', 'camera_d435i',
                                             'slot_a_origin', 'slot_b_origin')}
    seats, targets = {}, {}
    for slot in ('SLOT_A', 'SLOT_B'):
        sx, sy, sz = offsets[slot.lower()+'_origin']
        seats[slot] = [[sx+dx, sy+dy, sz+SEAT] for dx, dy in pockets()]
        targets.update({(slot, i): p for i, p in enumerate(seats[slot])})
    fit = dict(xy_error_mm=MAX_XY_ERROR_MM, drop_mm=3.4, z_error_mm=.5,
               max_od_mm={p: round(b[1]*1000, 6) for p, b in BENCH['bearings'].items()},
               rim_z_mm={f'{s}/{i}': TOP*1000 for s, i in targets},
               bore_mm={f'{s}/{i}': BENCH['tray']['pocket_diameter_m']*1000 for s, i in targets})
    survey = dict(status='synthetic', workspace_offsets_m=offsets, print_fit=fit, pockets_m=seats,
                  vision=dict(conveyor_surface_z_m=belt), base_yaw_rad=BENCH['base_yaw_rad'],
                  pick_top_z_m={part: belt+part_height(part) for part in PARTS},
                  measurement_uncertainty_m=.00001, tray_floor_m=SEAT)
    targets['NG_ZONE', -1] = OFFSETS['ng_zone']
    clear = tuple(yaml.safe_load((Path(SHARE)/'config/route_park.yaml').read_text())['clear_rad'])
    above = _pose(x, y, BENCH['handoff']['lift_pose_m'])
    opened = max(clear[-1], BENCH['handoff']['open_rad'])
    closed = BENCH['handoff']['hold_rad']
    routes = {}
    for part in PARTS if include_dummy else BENCH['bearings']:
        h = part_height(part)
        pick = _pose(x, y, belt+h/2)
        for (slot, idx), (tx, ty, floor) in targets.items():
            over = _pose(tx, ty, .054)
            low = _pose(tx, ty, floor+h/2+fit['drop_mm']/1000)
            positions = [(*above, clear[-1]), (*above, opened), (*pick, opened), (*pick, closed),
                         (*above, closed), (*over, closed), (*low, closed), (*low, clear[-1]),
                         (*over, clear[-1]), clear]
            names = STAGES
            if slot != 'NG_ZONE':
                via = _pose(tx, ty, .027)  # Synthetic test only. No live defaults.
                positions.insert(6, (*via, closed))
                positions.insert(9, (*via, clear[-1]))
                names = INSERT_STAGES
            routes[part, slot, idx] = Route(part, slot, idx, (x, y, belt+h),
                                            .001, clear, tuple(zip(names, positions, strict=True)))
    return survey, routes, axes


def print_report(survey):
    # Synthetic fixture for check_print's input format. Never a field measurement.
    fit = survey['print_fit']
    inputs = dict(xy_error_mm=fit['xy_error_mm'], z_error_mm=fit['z_error_mm'],
                  handle_error_mm=.5, pockets={})
    margins = dict(bore=.1, jaw_neighbour=.1, jaw_handle=.1, withdraw_opening=.1)
    rows = []
    for slot, centres in survey['pockets_m'].items():
        for i, point in enumerate(centres):
            label = f'{slot}/{i}'
            site = [a*1000 for a in point]
            inputs['pockets'][label] = dict(x_mm=site[0], y_mm=site[1], seat_z_mm=site[2],
                                            rim_z_mm=fit['rim_z_mm'][label], bore_mm=fit['bore_mm'][label])
            for spec in BENCH['bearings']:
                rows.append(dict(pocket=label, spec=spec, target_mm=site, risks=[], margins_mm=margins))
    return dict(source='measured', od_source='lot_max',
                tray_control=dict(hold_ms=HOLD_MS, max_xy_error_mm=MAX_XY_ERROR_MM, residual_accepted=True),
                corrected=dict(max_od_mm=fit['max_od_mm'], rejected=0, tick_sampling=False, evaluated=len(rows),
                               inputs=inputs, cases=rows, drop_mm=fit['drop_mm']))
