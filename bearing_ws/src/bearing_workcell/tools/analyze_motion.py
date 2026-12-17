"""Compare completed Gazebo PickPlace trials without starting ROS.

Feedback windows begin at the four feedback calls. Physical grasp starts at
the close command, before GRASP feedback. Both end after parking and settling.
Non-motion is the action duration outside those windows (including planning
and verification), not a measurement of network latency.
"""
import argparse
from collections import Counter
from itertools import pairwise
import json
from math import isfinite
from pathlib import Path
from statistics import fmean

from bearing_workcell.evidence import read_records


FEEDBACK = ['APPROACH_PICK', 'GRASP', 'MOVE_PLACE', 'RELEASE']
MARKS = ('approach above_pick close closed grasp lift transfer above_place release '
         'open withdraw return parked settled').split()
SEGMENTS = ('above_pick descend_pick close confirm_close attach lift above_place '
            'descend_place detach open withdraw return settle').split()
PHASES = ('route APPROACH_PICK joint_request joint_complete GRASP MOVE_PLACE '
          'joint_request joint_complete RELEASE RETRACT_CLEAR route_verified PickPlace').split()


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def valid_time(t):
    return type(t) in (int, float) and isfinite(t) and t >= 0


def windows(prefix, bounds):
    names = ('approach', 'grasp', 'transfer', 'release')
    return {prefix + '_' + name: b-a for name, (a, b) in zip(names, pairwise(bounds), strict=True)}


def durations(events):
    _, approach, attach, _, lifted, _, detach, _, release, _, _, result = events
    action = result['step_ms']
    require(valid_time(action) and valid_time(release['step_ms'])
            and 0 < release['step_ms'] <= action, 'Invalid action or move duration')
    ms = {'action': action}
    if 'motion_marks_ms' in release:
        marks = release['motion_marks_ms']
        require(isinstance(marks, dict) and set(marks) == set(MARKS), 'Incomplete motion marks')
        values = [marks[k] for k in MARKS]
        require(all(map(valid_time, values)) and all(a <= b for a, b in pairwise(values))
                and round(marks['settled']) == release['step_ms'], 'Invalid motion marks')
        bounds = [marks[k] for k in ('approach', 'grasp', 'transfer', 'release', 'settled')]
        ms.update(windows('physical', [bounds[0], marks['close'], *bounds[2:]]))
        ms.update({k: b-a for k, (a, b) in zip(SEGMENTS, pairwise(values), strict=True)})
    else:
        # Older GRASP was recorded after lifting. RELEASE already included
        # the return to park. No timestamp identifies the start of closing.
        bounds = [e['t_ms'] for e in (approach, attach, lifted, detach, release)]
    ms.update(windows('feedback', bounds))
    ms['motion'] = bounds[-1]-bounds[0]
    ms['non_motion'] = action-ms['motion']
    require(0 < ms['motion'] <= action, 'Motion outside action interval')
    return {k: round(v, 3) for k, v in ms.items()}


def summary(cycles):
    avg = {k: round(fmean(c['ms'][k] for c in cycles), 3) for k in cycles[0]['ms']}
    return dict(count=len(cycles), mean_ms=avg, max_action_ms=max(c['ms']['action'] for c in cycles))


def analyze(folder):
    hil = (folder/'mixed.json').is_file()
    require(hil != (folder/'routes.json').is_file(), 'Expected exactly one trial report')
    if hil:
        report = json.loads((folder/'mixed.json').read_text())
        require(report['passed'] is True and report['team_controller'] is True, 'Failed team trial')
        rows = report['cycles']
    else:
        rows = json.loads((folder/'routes.json').read_text())
    records = read_records(folder, 'telemetry')
    require(len(rows) == (18 if hil else 13) and records
            and records[-1]['phase'] == ('PASS' if hil else 'PickPlace'), 'Incomplete trial')
    require(all(e['phase'] != 'failed' and valid_time(e['t_ms']) for e in records)
            and all(a['t_ms'] <= b['t_ms'] for a, b in pairwise(records)), 'Failed or unordered telemetry')
    motion = [e for e in records if e['phase'] in PHASES]
    require([e['phase'] for e in motion] == PHASES*len(rows), 'Incomplete or reordered motion')
    cycles, seen = [], set()
    for i, row in enumerate(rows):
        events = motion[i*len(PHASES):(i+1)*len(PHASES)]
        route, verified, pick = events[0], events[-2], events[-1]
        result = row['action' if hil else 'result']
        part, slot, pocket = row['part'], row['slot'], row['pocket']
        body = f'ut_{part}_{i}'
        require((row['serial'] == i if hil else row['trial'] == i+1)
                and route['part'] == verified['part'] == body and route['part_type'] == part
                and route['slot'] == slot and route['verdict'] == ('NG' if slot == 'NG_ZONE' else 'OK')
                and all(e.get('idx', pocket) == pocket for e in events)
                and [events[j]['service'] for j in (2, 6)] == ['Attach', 'Detach'],
                f'Route or joint mismatch at cycle {i}')
        require(result['success'] is True and result['status'] == 4 and result['fail_code'] == 'NONE'
                and result['feedback'] == FEEDBACK and result['idx'] == pocket
                and result['goal_uuid'] and result['goal_uuid'] not in seen
                and all(pick[k] == v for k, v in result.items()), f'Failed or mismatched action at cycle {i}')
        seen.add(result['goal_uuid'])
        key = dict(part=part, slot=slot, pocket=pocket)
        if hil:
            require(row['response']['fail_code'] == 'NONE', f'Failed inspection at cycle {i}')
            key.update(target=row['target'], marked=row['marked'], batch=row['batch'])
        cycles.append(dict(input=key, ms=durations(events)))
    require(all(c['ms'].keys() == cycles[0]['ms'].keys() for c in cycles), 'Mixed timing formats')
    slots = ('SLOT_A', 'SLOT_B', 'NG_ZONE')
    expected = Counter((s, i) for s in slots[:2] for i in range(6))
    expected['NG_ZONE', -1] = 6 if hil else 1
    require(Counter((r['slot'], r['pocket']) for r in rows) == expected, 'Incomplete tray coverage')
    by_slot = {s: summary([c for c in cycles if c['input']['slot'] == s]) for s in slots}
    method = 'motion_marks' if 'close' in cycles[0]['ms'] else 'legacy_feedback_estimate'
    return dict(trial=folder.name, method=method, by_slot=by_slot, cycles=cycles, **summary(cycles))


def compare(folder, baseline=None):
    current = analyze(folder)
    if baseline is None:
        return dict(current=current)
    before = analyze(baseline)
    require([c['input'] for c in current['cycles']] == [c['input'] for c in before['cycles']],
            'Different ordered cycle inputs')
    # A measured feedback boundary and its legacy estimate are not comparable.
    keys = current['mean_ms'] if current['method'] == before['method'] else ['action']
    delta = {k: round(current['mean_ms'][k] - before['mean_ms'][k], 3) for k in keys}
    return dict(current=current, baseline=before, delta_ms=delta)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path)
    parser.add_argument('--baseline', type=Path, help='Matching trial for mean deltas (current minus baseline)')
    args = parser.parse_args()
    try:
        print(json.dumps(compare(args.trial, args.baseline), indent=2, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
        parser.error(str(exc))
