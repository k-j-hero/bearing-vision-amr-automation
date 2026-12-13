"""Summarize a completed soak without treating an early process exit as a pass."""
import argparse
from collections import Counter
from itertools import pairwise
import json
from pathlib import Path
from statistics import median

from bearing_workcell.evidence import dump


def summarize(rows):
    start, *samples = rows
    if start.get('phase') != 'start' or not samples or len(samples)!=start['minutes']:
        raise ValueError('Missing minute samples')
    if any(x['minute'] != i or x['elapsed_s'] < i*60-.01 or sum(x['outcomes'].values())!=60
           or not 0 <= x['pairs'] <= x['sent'] or not 0 <= x['pending'] <= 5
           for i,x in enumerate(samples,1)):
        raise ValueError('Invalid minute, count or camera backlog')
    if any(a[k]>b[k] for a,b in pairwise(samples) for k in ('sent','pairs','elapsed_s')):
        raise ValueError('Non-monotonic counter')
    if any(type(n) is not int or n < 0 for s in samples for n in s['outcomes'].values()):
        raise ValueError('Invalid request counters')
    outcomes = Counter()
    for row in samples:
        outcomes.update(row['outcomes'])
    last = samples[-1]
    seconds = last['elapsed_s']
    stage = start.get('stage','inspect')
    if stage not in ('publish','receive','decode','save','inspect'):
        raise ValueError('Unknown control')
    if stage == 'publish' and last['pairs']:
        raise ValueError('Unexpected receiver')
    planned = start.get('planned')
    if planned is not None and not 0 < last['sent'] <= planned:
        raise ValueError('Unexpected source count')
    result = dict(elapsed_s=seconds, stage=stage, requests=60*len(samples) if stage=='inspect' else 0,
                  outcomes=outcomes, planned=planned,
                  skipped_source_ticks=planned-last['sent'] if planned is not None else None,
                  profile=start.get('profile'),
                  at_least_500_ms=(sum(s['at_least_500_ms'] for s in samples)
                                   if all('at_least_500_ms' in s for s in samples) and stage=='inspect' else None),
                  over_500_ms=(sum(s['over_500_ms'] for s in samples)
                               if all('over_500_ms' in s for s in samples) else None),
                  minutes_over_500_ms=sum(s['inspection_ms']['max'] > 500 for s in samples),
                  published=last['sent'], paired=last['pairs'],
                  unpaired_at_snapshot=last['sent']-last['pairs'] if stage!='publish' else None,
                  publisher_hz=last['sent']/seconds,
                  socket_drop_delta=last['socket_drops']-start['socket_drops'],
                  max_pending=max(s['pending'] for s in samples),
                  max_inspection_ms=max(s['inspection_ms']['max'] for s in samples))
    # Ignore initial loading. Equal, non-overlapping leading and trailing windows.
    span = max(1,min(5,len(samples)//3))
    result['window_minutes'] = span
    optional = ('publisher_rss_kib','heap_used_kib','heap_free_kib','allocated_mmap_kib')
    for key in ('rss_kib','anon_kib','cuda_allocated','cuda_reserved','fd','threads',
                *(k for k in optional if k in samples[0])):
        values = [s[key] for s in samples]
        leading, trailing = median(values[:span]), median(values[-span:])
        result[key] = dict(min=min(values),max=max(values),first_median=leading,
                           last_median=trailing,change=trailing-leading,final=values[-1])
    if stage!='inspect':
        for key in ('max_inspection_ms','over_500_ms','minutes_over_500_ms'):
            result[key] = None
    return result


def compare_stages(folder):
    """Each control runs in a separate process. Trim is a post-run diagnostic only."""
    stages = {}
    identity = None
    for stage in ('publish','receive','decode','save','inspect'):
        rows = [json.loads(line) for line in (folder/(stage+'.log')).read_text().splitlines()]
        report = summarize(rows)
        start = rows[0]
        inputs = (start['model'],start['source'],start['profile'])
        if report['stage'] != stage or (identity and identity != inputs):
            raise ValueError('Mismatched stage, captures, model or DDS profile')
        identity = inputs
        if not start['profile']['dds_sha256'] or not report['planned']:
            raise ValueError('Missing source or DDS profile')
        if stage == 'inspect' and start['minutes'] < 30:
            raise ValueError('Short inspection run')
        end, = [json.loads(s) for s in (folder/(stage+'.stderr')).read_text().splitlines()
                if s.startswith('{"initial":')]
        report['rss_change_since_ready_kib'] = rows[-1]['rss_kib'] - start['rss_kib']
        report['publisher_change_kib'] = rows[-1]['publisher_rss_kib'] - start['publisher_rss_kib']
        report['gc_return_kib'] = end['before']['rss_kib'] - end['after_gc']['rss_kib']
        report['trim_return_kib'] = end['after_gc']['rss_kib'] - end['after_trim']['rss_kib']
        report['after_trim_kib'] = end['after_trim']['rss_kib']
        if stage == 'inspect':
            report['lossless_delivery'] = (report['planned']==report['published']==report['paired']
                                           and report['socket_drop_delta']==0)
            report['last_six_minutes_kib'] = rows[-1]['rss_kib']-rows[-7]['rss_kib']
            for key in ('fresh_ms','vision_ms'):
                values = [r[key]['max'] for r in rows[1:] if r[key]]
                report['max_'+key] = max(values,default=None)
        stages[stage] = report
    return stages


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('record', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    data = (compare_stages(args.record) if args.record.is_dir()
            else summarize([json.loads(line) for line in args.record.read_text().splitlines()]))
    dump(args.output,data,exclusive=True)
    print(json.dumps(data,indent=2))
