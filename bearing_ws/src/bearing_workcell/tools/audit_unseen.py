"""Compare the rendered holdout against local history without reading its predictions.

Hashes cover exact BGR pixels. Check the raw ROI, possible unfiltered 606
crop and blurred retry, even if unused. This does not detect similar scenes.
"""
import argparse
from collections import Counter, defaultdict
from hashlib import sha256
import json
from pathlib import Path
import re

import cv2

from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.inspection import P, estimate, model_crop, scaled_surface
from bearing_workcell.settings import BENCH
from check_mixed_vision import load_source, stimulus, trials


def digest(raw):
    return sha256(raw).hexdigest()


def model_pixels(crop):
    return digest(cv2.resize(crop, (P['model_pixels'],)*2).tobytes())


def scene(image, info):
    keys = {'bgr': digest(image.tobytes())}
    result, roi = estimate(image, info)
    if roi is not None:
        keys['roi'] = digest(roi.tobytes())
        if result.part_type in BENCH['bearings']:
            keys['model'] = model_pixels(roi)
            # Include both first-pass inputs across old and new detector versions.
            if result.part_type == '606ZZ':
                keys['crop_candidate'] = model_pixels(model_crop('606ZZ', roi)[0])
            keys['retry_candidate'] = model_pixels(scaled_surface(result.part_type, roi)[0])
    return keys


def history(root, exclude):
    old = defaultdict(dict)
    counts = Counter()
    skipped = []
    replay = {}
    indexed_rois = set()
    for path in sorted(root.rglob('*')):
        if exclude in path.parents or path.is_symlink() or not path.is_file():
            continue
        name = str(path.relative_to(root))
        ext = path.suffix.lower()
        if ext in ('.json', '.jsonl'):
            for kind, key in re.findall(rb'"(source|input)_sha256"\s*:\s*"([0-9a-f]{64})"', path.read_bytes()):
                old[kind.decode()+'_sha256'].setdefault(key.decode(), name)
        if ext not in ('.png', '.jpg', '.jpeg'):
            continue
        raw = digest(path.read_bytes())
        counts['images'] += 1
        # A plain frame and a saved ROI may have identical bytes. Seeing the
        # frame first must not suppress the ROI's scaled retry candidates.
        new_roi = 'roi' in path.stem.lower() and raw not in indexed_rois
        if raw not in old['files'] or new_roi:
            image = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if image is None:
                skipped.append(name)
                continue
            old['files'].setdefault(raw, name)
            old['pixels'].setdefault(digest(image.tobytes()), name)
            if new_roi:
                indexed_rois.add(raw)
            if image.shape[0] == image.shape[1] <= 2*P['model_pixels']:
                old['square_resized'].setdefault(model_pixels(image), name)
                if new_roi:
                    counts['saved_roi'] += 1
                    # Historical crops may have no part or preprocessing metadata.
                    old['cropped_roi'].setdefault(model_pixels(model_crop('606ZZ', image)[0]), name)
                    for part in BENCH['bearings']:
                        old['scaled_roi'].setdefault(model_pixels(scaled_surface(part, image)[0]), name)
        # Identical PNGs in the board archive can also seed a later study.
        if path.name in ('view-19.png', 'stop-11.png') and path.with_suffix('.json').is_file():
            replay[path.parent] = path.name.startswith('stop')
    # Historical synthetic variants may exist only as input hashes.
    for folder, thin in replay.items():
        for _, part, offset, info, source, _, case, angle in trials(folder, thin):
            frame = stimulus(source.copy(), info, part, offset, case, angle)
            key = digest(frame.tobytes())
            if key not in old['input_sha256'] or key in old['replayed']:
                continue
            old['replayed'][key] = old['input_sha256'][key]
            for value in scene(frame, info).values():
                old['replay_pixels'].setdefault(value, old['input_sha256'][key])
    for split, n in [('train', 240), ('val', 60)]:
        files = sorted((root/'marks-gpu/images'/split).glob('*.png'))
        if len(files) != n:
            raise ValueError('Incomplete synthetic '+split+' split')
        for path in files:
            old[split][model_pixels(cv2.imread(str(path)))] = str(path.relative_to(root))
    counts['train_val_overlap'] = len(old['train'].keys() & old['val'].keys())
    return old, counts, skipped


def compare(samples, old):
    seen = defaultdict(dict)
    repeats, matches = [], []
    for name, keys in samples.items():
        for key, value in keys.items():
            group = 'model' if key in ('crop_candidate', 'retry_candidate') else key
            first = seen[group].setdefault(value, name)
            if first != name:
                repeats.append([name, key, first])
            for kind, known in old.items():
                if value in known:
                    matches.append([name, key, kind, known[value]])
    return dict(unique={k: len(v) for k, v in seen.items()}, repeats=repeats, matches=matches)


def audit(folder):
    root = Path.cwd()/'logs/dev'
    folder = dev_path(folder).absolute()
    if folder.parent.parent != root:
        raise ValueError('Expected logs/dev/<experiment>/<holdout>')
    plan = dev_path(folder/'plan.json').read_bytes()
    rows = json.loads(plan)
    ids = {(r['batch'], r['index']) for r in rows}
    if len(rows) != 60 or ids != {(b, i) for b in range(3) for i in range(20)}:
        raise ValueError('Missing or duplicate station in plan')
    samples = {}
    for batch, index in sorted(ids):
        path = dev_path(folder/f'b{batch}'/f'view-{index}.png')
        dev_path(path.with_suffix('.json'))
        info, image, raw = load_source(path, recorded_hash=True)
        samples[str(path.relative_to(folder))] = dict(file=raw, **scene(image, info))
    old, counts, skipped = history(root, folder.parent)
    return dict(plan_sha256=digest(plan), samples=samples, counts=counts,
                historical_unique={k: len(v) for k, v in old.items()},
                unreadable=skipped, **compare(samples, old))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if dev_path(args.output).exists() or args.output.absolute().parent != args.folder.absolute().parent:
        parser.error('Use a fresh JSON file beside the holdout folder')
    report = audit(args.folder)
    dump(args.output, report, exclusive=True)
    print(json.dumps({k: v for k, v in report.items() if k not in ('samples', 'unreadable')}))
