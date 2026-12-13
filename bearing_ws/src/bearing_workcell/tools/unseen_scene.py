"""Prepare new rendered parts before any scoring. Never send the label table to the model."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from random import Random
import xml.etree.ElementTree as ET

from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.settings import CFG, local_only
from check_mixed_vision import dimensions, make


def plan(seed):
    rng = Random(seed)
    records = []
    for batch in range(3):
        cases = [(p, kind) for p in ('606ZZ', '607ZZ', '608ZZ')
                 for kind in ('clean', 'stripe', 'thin') for _ in range(2)]
        cases.extend([('DUMMY_608', 'clean'), ('DUMMY_608', 'stripe')])
        rng.shuffle(cases)
        for index, (part, kind) in enumerate(cases):
            records.append(dict(batch=batch, index=index, part=part, condition=kind,
                shift_m=[rng.uniform(-.0012, .0012) for _ in range(2)],
                camera_delta_m=[rng.uniform(-.003, .003), rng.uniform(-.003, .003),
                                rng.uniform(-.009, .009)],
                yaw_rad=rng.uniform(-3.14, 3.14),
                width_m={'stripe': .0016, 'thin': .00055, 'clean': 0.}[kind]))
    return records


def build(folder, seed):
    from bearing_workcell.geometry import shape, vec
    if CFG['system']['mode'] != 'sim':
        raise ValueError('Simulation only')
    folder = dev_path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    rows = plan(seed)
    dump(folder/'plan.json', rows, exclusive=True)
    for batch in range(3):
        chunk = [row for row in rows if row['batch'] == batch]
        dest = folder/f'b{batch}'
        make(dest, layout=((r['index'],r['part'],r['shift_m']) for r in chunk))
        path = dest/'mixed.world'
        tree = ET.parse(path)
        scene = tree.find('world')
        for row in chunk:
            idx = row['index']
            pose = scene.find(f"model[@name='station_{idx}']/link/sensor/pose")
            values = list(map(float, pose.text.split()))
            for i, delta in enumerate(row['camera_delta_m']):
                values[i] += delta
            pose.text = vec(values)
            ring = scene.find(f"model[@name='ring_{idx}']")
            pose = ring.find('pose')
            pose.text = vec([*pose.text.split()[:5], row['yaw_rad']])
            _, diameter, height, _ = dimensions(row['part'])
            if row['width_m']:
                shape(ring.find('link'), 'synthetic_stripe', (.33*diameter, 0., height/2),
                      (row['width_m'], .44*diameter, .0001), '0.91 0.91 0.91', solid=False)
        tree.write(path, encoding='unicode')


def score(folder, results):
    rows = json.loads((folder/'plan.json').read_text())
    predictions = json.loads(results.read_text())
    if len(rows) != 60 or len(predictions) != len(rows):
        raise ValueError('Incomplete experiment')
    summary = {}
    seen = set()
    for row in rows:
        f = folder/f"b{row['batch']}"/f"view-{row['index']}.png"
        key = sha256(f.read_bytes()).hexdigest()
        if key in seen:
            raise ValueError('Repeated source')
        seen.add(key)
        actual = predictions[key]
        target = 'OK' if row['condition']=='clean' else 'NG'
        group = row['condition'] if row['part']!='DUMMY_608' else 'dummy_'+row['condition']
        totals = summary.setdefault(group, dict(n=0, match=0, wrong_size=0, hold=0, false_ok=0, false_ng=0))
        totals['n'] += 1
        totals['wrong_size'] += actual['part_type'] != row['part']
        totals['match'] += (actual['part_type'],actual['verdict'],actual['fail_code']) == (row['part'],target,'NONE')
        totals['hold'] += actual['verdict'] == 'NONE'
        totals['false_ok'] += target == 'NG' and actual['verdict'] == 'OK'
        totals['false_ng'] += target == 'OK' and actual['verdict'] == 'NG'
        row.update(source_sha256=key, observed=actual, expected=target)
    return dict(summary=summary, samples=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--seed', type=int, default=813275)
    parser.add_argument('--predictions', type=Path)
    args = parser.parse_args()
    local_only()
    if args.predictions:
        report = score(args.folder, args.predictions)
        dump(args.folder/'scores.json', report, exclusive=True)
        print(json.dumps(report['summary'],indent=2))
    else:
        build(args.folder,args.seed)
