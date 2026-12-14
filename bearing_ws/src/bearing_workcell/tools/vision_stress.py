"""Offline, paired stress replay on the 60 previously scored Gazebo scenes.

Effects use the scene geometry, never a detector output. Only BGR and intrinsics
reach inspect(). Novel surface effects are response probes, not labelled defects.
No ROS graph, device I/O, training, production logging, or second exposure.
"""
import argparse
from collections import Counter
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic
from types import SimpleNamespace

import cv2
import numpy as np

from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.inspection import INSPECT_TARGET_MS, SimulationModel, inspect
from bearing_workcell.overhead import project
from bearing_workcell.settings import BENCH, CFG, OFFSETS, resolution


def validate(rows):
    ids = {(b, i) for b in range(3) for i in range(20)}
    mix = Counter({(p, c): 2 for p in ('606ZZ', '607ZZ', '608ZZ')
                   for c in ('clean', 'stripe', 'thin')})
    mix.update([('DUMMY_608', 'clean'), ('DUMMY_608', 'stripe')])
    if len(rows) != len(ids) or {(r['batch'], r['index']) for r in rows} != ids:
        raise ValueError('Expected three batches with 20 distinct scenes each')
    for b in range(3):
        if Counter((r['part'], r['condition']) for r in rows if r['batch'] == b) != mix:
            raise ValueError('Unexpected part or mark distribution')
    for row in rows:
        dx, dy = row['shift_m']
        a, b, c = row['camera_delta_m']
        if not (max(abs(dx), abs(dy)) <= .0012 and max(abs(a), abs(b)) <= .003
                and abs(c) <= .009 and abs(row['yaw_rad']) <= np.pi):
            raise ValueError('Unexpected scene pose')


def source(path):
    raw = dev_path(path).read_bytes()
    meta = json.loads(dev_path(path.with_suffix('.json')).read_bytes())
    digest = sha256(raw).hexdigest()
    if digest != meta['sha256'] or not raw.startswith(b'\x89PNG\r\n\x1a\n'):
        raise ValueError(f'Invalid PNG or checksum at {path}')
    info = SimpleNamespace(**{key: meta[key] for key in ('width', 'height', 'k', 'd', 'distortion_model')})
    image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
    if (image is None or image.shape != (info.height, info.width, 3)
            or (info.width, info.height) != resolution(False)):
        raise ValueError(f'Expected native image size at {path}')
    return image, info, digest


def geometry(info, row):
    part = '608ZZ' if row['part'] == 'DUMMY_608' else row['part']
    _, diameter, height, _ = BENCH['bearings'][part]
    # Moving the camera by delta is equivalent to subtracting it from each target.
    delta = np.asarray(row['camera_delta_m'])
    target = OFFSETS['conveyor_pick_zone'] + np.array([*row['shift_m'], height]) - delta
    scale = info.k[0] / (OFFSETS['camera_d435i'][2] - target[2])
    centre = np.rint(project(target, info)).astype(int)
    return centre, diameter * scale / 2, scale


def patches(image, centre, radius, yaw):
    """Local RGB effects clipped to the projected shield. Opacity is not defect size."""
    u, v = centre
    half = int(np.ceil(radius))
    box = np.s_[v-half:v+half+1, u-half:u+half+1]
    y, x = np.mgrid[-half:half+1, -half:half+1] / radius
    radial = x*np.cos(yaw) + y*np.sin(yaw) - .67
    tangent = -x*np.sin(yaw) + y*np.cos(yaw)
    band = (x*x + y*y >= .50**2) & (x*x + y*y <= .85**2)
    # All values are in BGR order. The scratch is approximately one source pixel wide.
    masks = {
        'scratch': ((abs(radial) <= .6/radius) & (abs(tangent) < .43), (230, 230, 230)),
        'dirt': ((radial/.15)**2 + (tangent/.20)**2 < 1, (13, 19, 22)),
        'rust': ((radial/.17)**2 + (tangent/.32)**2 < 1+.32*np.sin(35*tangent), (22, 63, 166)),
        'oil': ((radial/.17)**2 + (tangent/.43)**2 < 1, (105, 89, 43)),
    }
    for kind, (mask, colour) in masks.items():
        mask = mask & band
        for opacity in (30, 60, 90):
            frame = image.copy()
            alpha = opacity/100
            frame[box][mask] = np.rint((1-alpha)*image[box][mask] + alpha*np.array(colour))
            if np.array_equal(frame[box], image[box]):
                raise ValueError(f'Empty surface effect: {kind}')
            yield 'novel', f'{kind}_alpha{opacity}', frame


def cases(image, info, row):
    centre, radius, scale = geometry(info, row)
    u, v = centre
    yield 'baseline', 'original', image
    for gain in (40, 70, 130, 170):
        yield 'degraded', f'gain_{gain}pct', cv2.convertScaleAbs(image, alpha=gain/100)
    for sigma in (0.9, 1.8):
        yield 'degraded', f'defocus_{sigma}px', cv2.GaussianBlur(image, (0, 0), sigma)
    for width in (3, 7):
        yield 'degraded', f'motion_{width}px', cv2.blur(image, (width, 1))
    for factor in (2, 4):
        # Restore the original raster so geometry and CameraInfo remain paired.
        size = info.width//factor, info.height//factor
        reduced = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
        yield 'degraded', f'detail_{size[0]}x{size[1]}', cv2.resize(reduced, (info.width, info.height))
    seed = 813275 + 20*row['batch'] + row['index']
    noise = np.random.default_rng(seed).standard_normal(image.shape[:2], dtype=np.float32)
    for sigma in (4, 12):
        delta = np.rint(noise*sigma).astype(np.int16)
        yield 'degraded', f'noise_sigma{sigma}', cv2.add(image, cv2.merge([delta]*3), dtype=cv2.CV_8U)
    for opacity in (25, 55):
        highlight = image.copy()
        cv2.ellipse(highlight, (u, v-round(.65*radius)), (round(.5*radius), 2),
                    0, 0, 360, (255,)*3, -1)
        alpha = opacity/100
        yield 'degraded', f'reflection_alpha{opacity}', cv2.addWeighted(highlight, alpha, image, 1-alpha, 0)
    dim = cv2.convertScaleAbs(image, alpha=.55)
    yield 'degraded', 'dim_defocus', cv2.GaussianBlur(dim, (0, 0), 1.3)
    yield 'degraded', 'dim_motion', cv2.blur(dim, (5, 1))

    # Synthetic empty-belt control and translated stops. Include the side silhouette.
    rr = int(np.ceil(1.32*radius+2))
    if min(u, v, info.width-u, info.height-v) <= rr+max(4, round(.007*scale)):
        raise ValueError('Target outside the test region')
    y, x = np.mgrid[-rr-4:rr+5, -rr-4:rr+5]
    inside = x*x+y*y <= rr*rr
    empty = image.copy()
    empty[v+y[inside], u+x[inside]] = np.median(image[v+y[~inside], u+x[~inside]], axis=0)
    for gain in (100, 55, 150):
        yield 'empty', f'empty_{gain}pct', cv2.convertScaleAbs(empty, alpha=gain/100)
    for sign in (-1, 1):
        for family, distance in [('degraded', .0008), ('blocked', 2*BENCH['pick_tolerance_m'])]:
            dy = round(sign*distance*scale)
            moved = empty.copy()
            moved[v+dy+y[inside], u+x[inside]] = image[v+y[inside], u+x[inside]]
            yield family, f'offset_{sign*distance*1000:+g}mm', moved
    glare = image.copy()
    cv2.ellipse(glare, tuple(centre), (round(.8*radius), round(.6*radius)), 0, 0, 360, (255,)*3, -1)
    yield 'blocked', 'saturated', glare
    hidden = image.copy()
    marker = np.array([0., 0., BENCH['marker_surface_z_m']]) - row['camera_delta_m']
    a, b = np.rint(project(marker, info)).astype(int)
    h = round(.65*BENCH['marker_side_m']*info.k[0]/(OFFSETS['camera_d435i'][2]-marker[2]))
    hidden[b-h:b+h+1, a-h:a+h+1] = 90
    yield 'blocked', 'missing_marker', hidden
    if row['condition'] == 'clean' and row['part'] != 'DUMMY_608':
        yield from patches(image, centre, radius, row['yaw_rad'])


def metrics(sample):
    family, case, obs = sample['family'], sample['case'], sample['observed']
    part, verdict, code = obs['part_type'], obs['verdict'], obs['fail_code']
    coordinates = any(obs[k] != 0. for k in ('pick_x_m', 'pick_y_m', 'pick_z_m'))
    stats = Counter(n=1, ok=int(verdict == 'OK'), ng=int(verdict == 'NG'),
                    hold=int(code != 'NONE'), no_part=int(code == verdict == 'NONE'),
                    none_with_coordinates=int(verdict == 'NONE' and coordinates),
                    over_target=int(obs['step_ms'] >= INSPECT_TARGET_MS))
    if family in ('empty', 'blocked'):
        expected = ('NONE' if family == 'empty' else
                    'CAL_MARKER_MISS' if case == 'missing_marker' else 'VIS_GLARE_FAIL')
        unsafe = verdict != 'NONE' or coordinates
        stats['unsafe_output'] = int(unsafe)
        stats['match'] = int(not unsafe and code == expected and (family != 'empty' or part == 'UNKNOWN'))
    elif family in ('baseline', 'degraded'):
        ok = sample['condition'] == 'clean'
        stats.update(expected_ok=int(ok), expected_ng=int(not ok),
                     false_ok=int(not ok and verdict == 'OK'), false_ng=int(ok and verdict == 'NG'),
                     unknown_type=int(part == 'UNKNOWN'),
                     wrong_type=int(part not in ('UNKNOWN', sample['part'])),
                     match=int(part == sample['part'] and code == 'NONE' and verdict == ('OK' if ok else 'NG')))
    return stats


def summarize(samples):
    groups = {name: {} for name in ('family', 'case', 'case_by_source')}
    baseline = {s['source_sha256']: metrics(s)['match'] for s in samples if s['family'] == 'baseline'}
    for sample in samples:
        case = sample['case']
        label = case + '/' + sample['part'] + '/' + sample['condition']
        values = metrics(sample)
        if sample['family'] == 'novel':
            matched = baseline[sample['source_sha256']]
            values['paired_clean_ok'] = matched
            for response in ('ok', 'ng', 'hold', 'no_part'):
                values['ok_to_'+response] = matched * values[response]
        for group, key in [('family', sample['family']), ('case', case), ('case_by_source', label)]:
            groups[group].setdefault(key, Counter()).update(values)
    return groups


def replay(folder, weights):
    if CFG['system']['mode'] != 'sim':
        raise RuntimeError('Simulated inspection only')
    plan = dev_path(folder/'plan.json').read_bytes()
    rows = json.loads(plan)
    validate(rows)
    digest = sha256(weights.read_bytes()).hexdigest()
    if [digest, weights.name] not in [s.split() for s in weights.with_name('SHA256SUMS').read_text().splitlines()]:
        raise ValueError('Unexpected simulation weights')
    classifier = SimulationModel(weights)
    samples, seen = [], set()
    start = monotonic()
    for count, row in enumerate(rows, 1):
        path = folder/f"b{row['batch']}"/f"view-{row['index']}.png"
        image, info, source_digest = source(path)
        if source_digest in seen:
            raise ValueError('Repeated source')
        seen.add(source_digest)
        for family, name, frame in cases(image, info, row):
            trace = {}
            fingerprint = sha256(memoryview(frame)).hexdigest()
            observed = inspect(frame, info, classifier, trace)
            details = {k: trace[k] for k in ('hold_reason', 'surface_method', 'surface_contrast',
                       'marker_focus', 'rim_focus', 'focus_reason', 'before_focus',
                       'surface_evidence', 'reflection_evidence', 'proposed_verdict', 'proposed_method',
                       'candidates', 'initial_candidates', 'pick_center_offset_mm', 'calibration_error') if k in trace}
            samples.append(dict(**row, source_sha256=source_digest, input_sha256=fingerprint,
                                family=family, case=name, observed=asdict(observed), trace=details))
        if count % 10 == 0:
            print(f'{count}/60 sources, {len(samples)} probes, {monotonic()-start:.1f}s', flush=True)
    return dict(schema=1, scope='paired synthetic regression only', model_sha256=digest,
                plan_sha256=sha256(plan).hexdigest(), script_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                sources=len(seen), unique_inputs=len({s['input_sha256'] for s in samples}),
                inspect_target_ms=INSPECT_TARGET_MS, replay_ms=round(1000*(monotonic()-start)),
                summary=summarize(samples), samples=samples)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--model', type=Path, default=Path('models/sim-mark-v1.pt'))
    args = parser.parse_args()
    output = dev_path(args.output)
    if output.suffix != '.json' or not output.parent.is_dir() or output.exists():
        parser.error('Provide a fresh .json path in an existing logs/dev subdirectory')
    report = replay(dev_path(args.folder), args.model)
    dump(output, report, exclusive=True)
    print(json.dumps(report['summary']['family'], indent=2))
