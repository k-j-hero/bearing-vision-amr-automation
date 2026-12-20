"""Historical no-hold 0.5 mm baselines only. Current jobs already include the hold."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
from pathlib import Path
import numpy as np

from audit_print_physics import audit_case, require, summarize
from bearing_workcell.evidence import dev_path, dump
from print_physics import DT, install, layouts, reference, run, world

from bearing_workcell.tray_policy import MAX_XY_ERROR_MM, release_steps

HOLD = release_steps(DT)


def extend(job, command):
    """Duplicate the last closed pose. Do not alter commanded positions."""
    require('hold' not in job['start'], 'Release hold already present')
    k = job['start']['open']
    require(0 < k < len(command) == job['length'], 'Invalid release step')
    result = np.concatenate([command[:k], np.repeat(command[k-1:k], HOLD, axis=0), command[k:]])
    stamps = {}
    for key, t in job['start'].items():
        if key == 'open':
            stamps['hold'] = k
        stamps[key] = t+HOLD if t >= k else t
    return dict(job, start=stamps, length=len(result), fk_sha256=sha256(result.tobytes()).hexdigest()), result


def compare(src, out, layout, spec):
    name, offsets, ticks, shift = layout
    before = src/(name+'-'+spec)
    folder = out/before.name
    folder.mkdir()
    if name.startswith('residual'):
        offsets = {axis:value*MAX_XY_ERROR_MM/.5 for axis,value in offsets.items()}
    revised = (name,offsets,ticks,shift)
    actual, taught = install(**offsets)
    text = world(actual,spec)
    if not name.startswith('residual'):
        require(text == (before/'cell.world').read_text(), 'Fixture changed')
    (folder/'cell.world').write_text(text)
    (folder/'links').write_bytes((before/'links').read_bytes())
    dump(folder/'layout.json',dict(installation=offsets, actual=actual, taught=taught))
    commands = []
    labels = list(reference())[:1 if name in ('miss','blocked') else 12]
    original = (before/'jobs').read_text().splitlines()
    require(len(original) == len(labels), 'Incomplete baseline')
    for idx,label in enumerate(labels):
        job = json.loads((before/f'{idx}.json').read_text())
        data = (before/f'{idx}.fk').read_bytes()
        require(sha256(data).hexdigest() == job['fk_sha256'], 'Changed input arm command')
        job, fk = extend(job,np.frombuffer(data).reshape(job['length'],-1))
        job['actual'] = actual['pockets'][label]
        fk.tofile(folder/f'{idx}.fk')
        dump(folder/f'{idx}.json',job)
        fields = original[idx].split()
        fields[2:5] = map(str,[len(fk),job['start']['lift'],job['start']['open']])
        commands.append(' '.join(fields)+'\n')
    (folder/'jobs').write_text(''.join(commands))
    run(src/'print_ode',folder)
    return [audit_case(folder,i,revised,spec,label) for i,label in enumerate(labels)]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--workers',type=int,default=3)
    args = p.parse_args()
    src, out = dev_path(args.folder.absolute()),dev_path(args.out.absolute())
    original = json.loads((src/'experiment.json').read_text())
    require('tray_control' not in original, 'Current release policy already installed')
    groups = original['groups']
    require(len(groups)==89 and all(tuple(layout) in list(layouts(residual=.5)) for layout,_ in groups),
            'Need a full baseline')
    out.mkdir(exist_ok=False)
    dump(out/'experiment.json',dict(comparison_only=True, hold_ms=HOLD*DT*1000, residual_mm=MAX_XY_ERROR_MM))
    result = {}
    with ThreadPoolExecutor(args.workers) as pool:
        futures = [pool.submit(compare,src,out,*group) for group in groups]
        for job in futures:
            for row in job.result():
                result.setdefault(row['layout'].rstrip('0123456789'),[]).append(row)
    summary = summarize(result)
    dump(out/'review.json',dict(summary=summary, results=result))
    require('pick' in result['miss'][0]['faults'] and
            {'arm_obstacle','rim'} <= set(result['blocked'][0]['faults']), 'Invalid controls')
    if any(data['faults'] for k,data in summary.items() if k not in ('miss','blocked')):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
