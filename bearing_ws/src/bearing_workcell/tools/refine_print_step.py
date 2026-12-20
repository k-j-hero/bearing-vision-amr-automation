"""Run the specified cases at a finer step with identical 1 ms arm commands."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
import argparse
import json
import numpy as np

from audit_print_physics import audit_case, require, summarize
from bearing_workcell.evidence import dev_path, dump
from print_physics import DT, run


def replay(src, out, layout, spec, subset, substeps):
    key = layout[0]+'-'+spec
    before = src/key
    folder = out/key
    folder.mkdir()
    text = (before/'cell.world').read_text()
    step = f'<max_step_size>{DT}</max_step_size>'
    require(text.count(step) == 1, 'Expected the 1 ms reference')
    (folder/'cell.world').write_text(text.replace(step, f'<max_step_size>{DT/substeps}</max_step_size>'))
    (folder/'links').write_bytes((before/'links').read_bytes())
    commands = (before/'jobs').read_text().splitlines()
    jobs, tests = [], []
    for row in subset:
        idx = int(Path(row['trace']).stem)
        fields = commands[idx].split()
        require(int(fields[0]) == idx, 'Wrong trajectory ID')
        fields[2:5] = [str(int(v)*substeps) for v in fields[2:5]]
        jobs.append(' '.join(fields)+'\n')
        job = json.loads((before/f'{idx}.json').read_text())
        raw = (before/f'{idx}.fk').read_bytes()
        require(sha256(raw).hexdigest() == job['fk_sha256'], 'Invalid original FK')
        fk = np.frombuffer(raw).reshape(job['length'],-1).repeat(substeps,axis=0)
        job.update(start={k:v*substeps for k,v in job['start'].items()},length=len(fk),
                   fk_sha256=sha256(fk.tobytes()).hexdigest())
        fk.tofile(folder/f'{idx}.fk')
        dump(folder/f'{idx}.json',job)
        tests.append((idx,row['pocket']))
    (folder/'jobs').write_text(''.join(jobs))
    run(src/'print_ode',folder)
    require(f'ode dt={DT/substeps} ' in (folder/'engine.log').read_text(), 'Incorrect Gazebo step')
    return [audit_case(folder,i,layout,spec,label,substeps=substeps) for i,label in tests]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder', type=Path)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--all',action='store_true')
    p.add_argument('--substeps',type=int, choices=(2,4), default=2)
    p.add_argument('--workers',type=int,default=3)
    args = p.parse_args()
    src, out = dev_path(args.folder.absolute()), dev_path(args.out.absolute())
    out.mkdir(exist_ok=False)
    report = json.loads((src/'review.json').read_text())['results']
    selected = [r for k,rows in report.items() for r in rows if args.all or (k not in ('miss','blocked') and r['faults'])]
    groups = json.loads((src/'experiment.json').read_text())['groups']
    with ThreadPoolExecutor(args.workers) as pool:
        jobs = []
        for layout, spec in groups:
            subset = [r for r in selected if r['layout'] == layout[0] and r['spec'] == spec]
            if subset:
                jobs.append(pool.submit(replay,src,out,layout,spec,subset,args.substeps))
        tested = [r for future in jobs for r in future.result()]
    require(len(tested) == len(selected), 'Missing replays')
    result = {}
    for row in tested:
        result.setdefault(row['layout'].rstrip('0123456789'),[]).append(row)
    summary = summarize(result)
    dump(out/'review.json',dict(summary=summary, results=result))
    if args.all and ('pick' not in result['miss'][0]['faults']
            or not {'arm_obstacle','rim'} <= set(result['blocked'][0]['faults'])):
        raise SystemExit('Invalid controls')
    if any(r['faults'] for r in tested if r['layout'] not in ('miss','blocked')):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
