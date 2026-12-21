"""Offline stop-and-pick clearance checks. No pulse generation or hardware access."""
from math import dist, isfinite

from .field_calibration import VISION_LIMIT
from .settings import BENCH, CFG, OFFSETS, VISION


def template():
    """Millimetres in the worktable marker frame. No simulated data in a site form."""
    return dict(step_pulses=None, flat_length_mm=None, usable_width_mm=None,
                entry_inset_mm=None, pick_to_exit_mm=None, min_side_mm=None,
                frame_top_mm=None, max_od_mm=None, stop_xy_mm=[[None, None] for _ in range(3)])


def _number(value, name):
    if type(value) not in (int, float) or not isfinite(value):
        raise ValueError(f'Expected finite measured {name}')
    return value


def check_belt(data, survey):
    """Use the worst stop, including systematic bias. Do not recenter the pick on the data."""
    if not isinstance(data, dict) or set(data) != set(template()):
        raise ValueError('Expected a complete V3 belt.json')
    pulses = data['step_pulses']
    if (type(pulses) is not int or pulses <= 0 or pulses != CFG['conveyor']['step_pulses']):
        raise ValueError('Belt step_pulses must match the tested controller configuration')
    for key in data.keys() - {'step_pulses', 'stop_xy_mm'}:
        if _number(data[key], key) <= 0:
            raise ValueError(f'Expected positive {key}')
    target = survey['workspace_offsets_m']['conveyor_pick_zone']
    if (target != OFFSETS['conveyor_pick_zone'] or len(target) != 3
            or target[2] != survey['vision']['conveyor_surface_z_m']
            or target[2] != VISION['conveyor_surface_z_m']):
        raise ValueError('Measured belt height and pick point must match the site configuration')
    x, y, z = [1000*_number(v, 'conveyor_pick_zone') for v in target]
    travel = data['flat_length_mm']-data['entry_inset_mm']-data['pick_to_exit_mm']
    if travel <= 0 or 2*data['min_side_mm'] > data['usable_width_mm'] or not 0 < z < data['frame_top_mm']:
        raise ValueError('Inconsistent belt span, side clearance or frame height (mm)')
    uncertainty = 1000*_number(survey['measurement_uncertainty_m'], 'measurement_uncertainty_m')
    residual = _number(survey['checks']['belt']['max_mm'], 'belt calibration residual')
    if not (uncertainty > 0 and residual >= 0 and uncertainty+residual < 1000*VISION_LIMIT):
        raise ValueError('Recheck belt calibration and positive measurement uncertainty')
    samples = data['stop_xy_mm']
    if not isinstance(samples, list) or len(samples) < 3:
        raise ValueError('Record at least three independent stop_xy_mm measurements')
    errors = []
    for row in samples:
        if not isinstance(row, list) or len(row) != 2:
            raise ValueError('Expected stop_xy_mm rows of [x, y] in the worktable marker frame')
        errors.append(dist((x, y), [_number(v, 'stop_xy_mm') for v in row]))
    bound = max(errors)+uncertainty+residual
    limit = BENCH['pick_tolerance_m']*1000
    if bound >= limit:
        raise ValueError(f'Worst stop plus uncertainty {bound:.4f} mm reaches {limit:g} mm pick limit')
    # Reserve the entire accepted live window even if the observed spread was smaller.
    # The entered OD is an upper bound including dummy pieces and gauge uncertainty.
    if data['max_od_mm'] <= 1000*max(v[0] for v in BENCH['bearings'].values()):
        raise ValueError('max_od_mm must exceed the largest bearing bore, in mm')
    od = max(data['max_od_mm'], max(v[1] for v in BENCH['bearings'].values())*1000)
    clearances = {}
    for key in ('entry_inset_mm', 'pick_to_exit_mm', 'min_side_mm'):
        gap = data[key]-od/2-limit-uncertainty-residual
        if gap <= 0:
            raise ValueError(f'Insufficient {key} after OD and error allowances ({gap:.4f} mm)')
        clearances[key] = gap
    return dict(samples=len(errors), peak_mm=max(errors), stop_bound_mm=bound,
                uncertainty_mm=uncertainty+residual,
                travel_mm=travel, clearance_mm=clearances, frame_top_mm=data['frame_top_mm'],
                max_od_mm=data['max_od_mm'], reserved_od_mm=od)


def check_pick_budget(route, xyz, error_mm):
    """Offline, reserve worst repeatability too. Live, xyz already includes the observed drift."""
    from .hil_action import part_height
    x, y, z = OFFSETS['conveyor_pick_zone']
    nominal = (x, y, z + part_height(route.part))
    error = _number(error_mm, 'belt uncertainty')/1000
    if not (error > 0 and dist(nominal, xyz)+error < BENCH['pick_tolerance_m']
            and dist(route.pick_m, xyz)+error < route.pick_radius_m):
        raise ValueError('Belt stop plus uncertainty exceeds taught pick radius or pick limit')
