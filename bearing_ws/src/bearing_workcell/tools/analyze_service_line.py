"""Attribute time in a verified dev_test controller run without counting nested clocks twice."""
import argparse
import csv
from datetime import datetime
import json
from math import isfinite
from pathlib import Path
from statistics import fmean

import numpy as np

from analyze_motion import analyze
from audit_mixed_hil import audit
from audit_team_hil import central
from audit_trial import check
from bearing_workcell.evidence import dump, read_records


def stats(values):
    check(values and all(isfinite(v) and v >= 0 for v in values), 'Invalid interval')
    return dict(count=len(values), mean=fmean(values), median=float(np.median(values)),
                p95=float(np.percentile(values, 95)), maximum=max(values), total=sum(values))


def exposure_times(record):
    """Both exposures belong to one response. The empty-belt control is separate."""
    retry = record.get('recapture') == 'confirmed'
    check(retry == ('alternate' in record) and record.get('recapture') in (None, 'confirmed')
          and record['result']['fail_code'] == 'NONE', 'Incomplete inspection')
    frames = [record['alternate'], record] if retry else [record]
    times = {}
    for field in ('frame_wait_ms', 'inference_and_geometry_ms'):
        values = [frame[field] for frame in frames]
        check(all(type(t) in (int, float) and isfinite(t) and t >= 0 for t in values),
              'Invalid exposure time')
        times[field] = sum(values)
    # A server total and one or two vision durations round separately to milliseconds.
    check(sum(times.values()) <= record['result']['step_ms'] + 1.52, 'Exposure exceeds response')
    return dict(retry=retry, **times)


def split_cycle(total, feed, inspect, pick):
    # Use the server clock once. The residual includes controller work, transport
    # and scheduling. Neither ROS callback windows nor plan time are added here.
    components = dict(feed=feed, inspect=inspect, pick_place=pick)
    check(all(type(t) is int and t > 0 for t in (total, *components.values())), 'Invalid cycle clock')
    remaining = total - sum(components.values())
    check(remaining >= 0, 'Overlapping cycle clocks')
    return dict(**components, other=remaining)


def profile(trial, board, weights):
    report = audit(trial, board, weights)
    mixed = json.loads((trial/'mixed.json').read_text())
    report.update(central(trial, mixed))
    motion = analyze(trial)
    plans = [r for r in read_records(trial, 'telemetry') if r['phase'] == 'JetsonPlan']
    with (trial/'central/runs.csv').open(newline='') as stream:
        totals = [int(row['total_ms']) for row in csv.DictReader(stream)]
    events = [json.loads(line) for line in (trial/'central/events.jsonl').read_text().splitlines()]
    starts, ends = ([e for e in events if e['event'] == phase]
                    for phase in ('INSPECT_START', 'INSPECT_DONE'))
    paths = sorted(board.glob('*/inspection.json'), key=lambda p: int(p.parent.name))
    control, *records = [json.loads(path.read_text()) for path in paths]
    rows = []
    for cycle, total, plan, start, end, record in zip(
            mixed['cycles'], totals, plans, starts, ends, records, strict=True):
        window = datetime.fromisoformat(end['timestamp']) - datetime.fromisoformat(start['timestamp'])
        check(window.total_seconds() > 0, 'Reversed controller inspection timestamps')
        split = split_cycle(total, cycle['feed_ms'], cycle['response']['step_ms'],
                            cycle['action']['step_ms'])
        rows.append(dict(number=cycle['serial']+1, part=cycle['part'], target=cycle['target'],
                         slot=cycle['slot'], marked=cycle['marked'], pocket=cycle['pocket'],
                         total_ms=total, split_ms=split, **exposure_times(record),
                         controller_window_ms=window.total_seconds()*1000,
                         solve_ms=plan['solve_ms'], planner_roundtrip_ms=plan['roundtrip_ms']))
    stages = {k: stats([r['split_ms'][k] for r in rows]) for k in rows[0]['split_ms']}
    for s in stages.values():
        s['percent'] = 100*s['total']/sum(totals)
    optics = {}
    for retry in (True, False):
        group = [r for r in rows if r['retry'] == retry]
        if group:
            optics['retry' if retry else 'single'] = dict(
                inspect_ms=stats([r['split_ms']['inspect'] for r in group]),
                frame_wait_ms=stats([r['frame_wait_ms'] for r in group]),
                vision_ms=stats([r['inference_and_geometry_ms'] for r in group]))
    return dict(trial=trial.name, board_folder=board.name, report=report,
                empty_ms=control['result']['step_ms'], first_part_ms=rows[0]['split_ms']['inspect'],
                cycle_ms=stats(totals), stages_ms=stages, inspection=optics,
                controller_window_ms=stats([r['controller_window_ms'] for r in rows]),
                solve_ms=stats([r['solve_ms'] for r in rows]),
                planner_roundtrip_ms=stats([r['planner_roundtrip_ms'] for r in rows]),
                motion_method=motion['method'], motion_mean_ms=motion['mean_ms'],
                by_slot=motion['by_slot'], cycles=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path)
    parser.add_argument('board', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--weights', type=Path, default=Path('logs/dev/models/sim-mark-v1.pt'))
    args = parser.parse_args()
    result = profile(args.trial, args.board, args.weights)
    dump(args.output, result, exclusive=True)
    if not result['report']['passed']:
        raise SystemExit('Check inspection target violations in the report')
