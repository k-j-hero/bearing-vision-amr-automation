"""Compare eight fresh Jetson worker starts, separate from ROS service RTT and soak tests."""
import argparse
import json
from math import isfinite
from pathlib import Path
import re
from statistics import median

from audit_trial import check
from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.inspection import INSPECT_TARGET_MS
from bearing_workcell.settings import BENCH


ORDER = ('1a', '2b', '3b', '4a', '5b', '6a', '7a', '8b')
OUTCOME = ['608ZZ', 'OK', 'NONE']
MEDIANS = ('setup_ms', 'first_ms', 'first_wait_decode_ms', 'first_vision_ms')
COUNTERS = ('planned', 'sent', 'pairs', 'skipped_source', 'unpaired', 'pending',
            'socket_drop_delta', 'at_least_500_ms')


def positive(value):
    return type(value) in (int, float) and isfinite(value) and value > 0


def digest(value):
    return isinstance(value, str) and re.fullmatch('[0-9a-f]{64}', value) is not None


def read_run(path, previous_stamp):
    start, sample = map(json.loads, dev_path(path).read_text().splitlines())
    check(start['phase'] == 'startup' and start['stage'] == 'inspect'
          and start['minutes'] == sample['minute'] == 0 and 5.99 <= sample['elapsed_s'] < 7
          and positive(start['setup_ms']) and start['planned'] == 6*BENCH['camera_rate_hz'],
          'Expected one six-second worker startup')
    profile = start['profile']
    check(len(start['source']) == len(set(start['source'])) == 4
          and all(digest(h) for h in [start['model'], *start['source']])
          and profile['rmw'] == 'rmw_cyclonedds_cpp' and positive(profile['rmem_max'])
          and (profile['dds_sha256'] is None or digest(profile['dds_sha256'])),
          'Invalid workload identity')
    warm = start['warmup_sha256']
    check((warm is None if path.stem.endswith('a') else digest(warm) and warm not in start['source']),
          'Unexpected warmup digest')
    sent, pairs, pending = sample['sent'], sample['pairs'], sample['pending']
    drops = sample['socket_drops'] - start['socket_drops']
    check(all(type(n) is int for n in (sent, pairs, pending, drops))
          and 6 <= pairs <= sent <= start['planned'] and 0 <= pending <= min(5, sent-pairs)
          and drops >= 0, 'Invalid delivery counters')
    probes = sample['probes']
    check(len(probes) == 6 and sample['outcomes'] == {'/'.join(OUTCOME): 6}, 'Incomplete inspection')
    for index, p in enumerate(probes):
        check(p['index'] == index and p.get('outcome') == OUTCOME and type(p['stamp_ns']) is int
              and p['stamp_ns'] > previous_stamp, 'Missing, failed or stale inspection')
        previous_stamp = p['stamp_ns']
        # Worker wait is rounded to 0.01 ms, vision to 1 ms. Neither includes setup.
        check(all(positive(p[key]) for key in ('elapsed_ms', 'wait_decode_ms', 'vision_ms'))
              and p['elapsed_ms'] + .51 >= p['wait_decode_ms'] + p['vision_ms'],
              'Inconsistent request clocks')
    elapsed = [p['elapsed_ms'] for p in probes]
    slow = sum(t >= INSPECT_TARGET_MS for t in elapsed)
    check(slow == sample['at_least_500_ms'] and max(elapsed) == sample['inspection_ms']['max']
          and sum(t > INSPECT_TARGET_MS for t in elapsed) == sample['over_500_ms'],
          'Inconsistent latency summary')
    run = dict(name=path.stem, setup_ms=start['setup_ms'], first_ms=elapsed[0],
               first_wait_decode_ms=probes[0]['wait_decode_ms'], first_vision_ms=probes[0]['vision_ms'],
               later_ms=elapsed[1:], later_median_ms=median(elapsed[1:]), at_least_500_ms=slow,
               planned=start['planned'], sent=sent, pairs=pairs, skipped_source=start['planned']-sent,
               unpaired=sent-pairs, pending=pending, socket_drop_delta=drops)
    return {k: start[k] for k in ('model', 'source', 'profile')}, warm, run, previous_stamp


def audit(folder):
    check(sorted(p.name for p in dev_path(folder).glob('*.log')) == [k+'.log' for k in ORDER],
          'Expected exactly eight ABBA BAAB startup logs')
    runs, identity, roi, stamp = [], None, None, 0
    for key in ORDER:
        try:
            current, warm, run, stamp = read_run(folder/(key+'.log'), stamp)
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f'{key}.log: invalid startup record ({exc})') from exc
        check(identity is None or identity == current, 'Changed model, inputs or DDS profile')
        check(warm is None or roi is None or warm == roi, 'Changed warmup image')
        identity, roi = current, warm or roi
        runs.append(run)
    summary = {}
    for group in ('a', 'b'):
        rows = [r for r in runs if r['name'].endswith(group)]
        times = {k: median(r[k] for r in rows) for k in MEDIANS}
        times['later_ms'] = median(t for r in rows for t in r['later_ms'])
        summary[group] = dict(warmup_sha256=roi if group == 'b' else None, medians=times,
                              first_requests=len(rows), later_requests=sum(len(r['later_ms']) for r in rows),
                              totals={k: sum(r[k] for r in rows) for k in COUNTERS})
    a, b = (summary[g]['medians'] for g in ('a', 'b'))
    return dict(identity=identity, warmup_sha256=roi, runs=runs, summary=summary,
                median_b_minus_a={k: b[k]-a[k] for k in a})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logdir', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    dump(args.output, audit(args.logdir), exclusive=True)
