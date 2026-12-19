"""Build a self-contained read-only diagnostic report. No robot connections or cloud requests."""
import argparse
import base64
import csv
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import cv2

from .inspection import marker_center

from .review import advice
from .evidence import dev_path, has_records, read_records, source_filename
from .settings import SHARE


def picture(path):
    if not path.is_file():
        return None
    mime = {'.jpg': 'jpeg', '.png': 'png'}[path.suffix]
    if path.read_bytes()[:2] != (b'\xff\xd8' if mime == 'jpeg' else b'\x89P'):
        raise ValueError('Invalid image header')
    return 'data:image/'+mime+';base64,'+base64.b64encode(path.read_bytes()).decode('ascii')


def first_controller_fault(folder):
    """Keep the first error in B's log distinct from a later observer timeout."""
    path = folder/'central/events.jsonl'
    if not path.is_file():
        return None
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            # A process interrupted during the last write may leave a partial row.
            if not line.endswith('\n'):
                break
            row = json.loads(line)
            if row['state'] == 'ERROR':
                return {key: row[key] for key in ('timestamp', 'run_id', 'event', 'fail_code')}
    return None


def trial(folder):
    rows = read_records(folder, 'telemetry')
    if not rows:
        raise ValueError('No completed diagnostic records')
    samples, steps = [], {}
    released = None
    for row in rows:
        p = row['phase']
        if p == 'feed':
            released = None
            i = row['idx']
            steps = dict(name=f'포켓 {i}', feed=None, before=picture(folder/f'inspect-{i}.png'),
                         after=picture(folder/f'seated-{i}.png'))
            if 'batch' in row:
                steps.update(name=f"{row['batch']+1}차 · 공급 {i+1}", target=row['target'],
                             batch=row['batch']+1, serial=i+1)
            samples.append(steps)
        if p == 'route' and 'batch' in steps:
            dest = 'NG' if row['slot'] == 'NG_ZONE' else f"{row['slot'][-1]}{row['idx']+1}"
            steps['name'] = f"{steps['batch']}차 · {dest}"
            steps['route'] = row['slot']
        if 'serial' in steps and p == f"inspect-{steps['serial']-1}":
            # The external controller triggers vision as soon as the belt stops.
            # This local frame can precede the feed and is not the classifier input.
            steps['before_feed'] = steps['feed'] is None
        if p == 'route_verified':
            steps['retracted_mm'] = row['place_err_mm']
        if p == 'DONE':
            # After reconnecting to a completed feed, the original start time is unknown.
            steps.update(feed=row.get('step_ms'), recovered=row.get('recovered', False))
        if p == 'Jetson':
            steps['result'] = row['response']
        if p == 'RELEASE':
            steps.update(arm=row['step_ms'], physical=row['centre_err_mm'])
            released = row
        if (p == 'TrayDatum' and row.get('stage') == 'after_retract' and released
                and row['idx'] == released.get('idx') and 0 <= row['idx'] < len(released.get('parts_world_m', []))):
            # A moving tray can shift. Compare XY in the same world frame after retraction.
            part = released['parts_world_m'][row['idx']]
            steps['pocket_xy_mm'] = 1000 * float(np.linalg.norm(
                np.array(part[:2]) - row['datum_world_m'][:2]))
        if p == 'verify' and len(samples) > row['idx']:
            samples[row['idx']].setdefault('optical', row['optical_mm'])
        if p == 'joint_request':
            steps['joint'] = row['joint']
        if p == 'joint_complete':
            steps.pop('joint', None)
        if p == 'PickPlace':
            steps['action'] = row
        if p == 'failed':
            steps['error'] = row['reason']
            steps['stage'] = row['during']
            steps['after'] = picture(folder/'failure.png')
    feed_times = [s['feed'] for s in samples if s['feed'] is not None]
    feed_missing = len(samples) - len(feed_times)
    if not samples:
        samples.append(dict(name='초기화', error=rows[-1].get('reason', '기록 부족')))
    total = rows[-1]['t_ms']
    return dict(label=folder.name, samples=samples, total=total, passed=rows[-1]['phase']=='PASS',
                virtual_grip=any(r['phase']=='handoff' and r.get('virtual_grip') is True for r in rows),
                controller_fault=first_controller_fault(folder),
                feed=sum(feed_times) if feed_times else None,
                feed_measured=len(feed_times), feed_missing=feed_missing,
                arm=sum(s.get('arm',0) for s in samples),
                jetson=sum(s.get('result',{}).get('step_ms',0) for s in samples),
                transfer=picture(folder/'transferred.png'))


def inspection(file, debug_images=None):
    data = json.loads(file.read_text())
    frame = file.with_name(source_filename(data))
    if data.get('sha256') and sha256(frame.read_bytes()).hexdigest() != data['sha256']:
        raise ValueError('Source checksum mismatch')
    discarded = data.get('discarded') is True
    stamp = data.get('camera', {}).get('stamp_ns')
    debug = None
    if not discarded and debug_images and isinstance(stamp, int):
        debug = picture(debug_images/f'{stamp}.jpg')
    other = data.get('alternate')
    alternate = None
    if other:
        second = file.with_name('alternate.png')
        if sha256(second.read_bytes()).hexdigest() != other['sha256']:
            raise ValueError('Alternate source checksum mismatch')
        alternate = dict(before=picture(second), after=picture(file.with_name('alternate-roi.png')),
                         stamp=other['camera']['stamp_ns'], result=None if discarded else other['result'],
                         focus=other.get('marker_focus'), stamp_text=str(other['camera']['stamp_ns']),
                         scores=[] if discarded else other.get('candidates', []), wait=other.get('frame_wait_ms'),
                         inference=other.get('inference_and_geometry_ms'))
    if discarded:
        # Preserve verified source frames and timing without suggesting a usable pick.
        data = {k: v for k, v in data.items() if k in (
            'result', 'camera', 'error', 'marker_focus', 'frame_wait_ms', 'inference_and_geometry_ms')}
    initial = other if data.get('recapture') == 'confirmed' else data
    return dict(name=file.parent.name, result=data['result'], before=picture(frame), discarded=discarded,
                recapture=data.get('recapture'), alternate=alternate,
                initial_reason=initial.get('hold_reason'), block=data.get('recapture_block'),
                focus=data.get('marker_focus'), stamp_text=str(stamp) if stamp is not None else None,
                confirm=initial.get('confirm_candidates', []), confirm_ms=initial.get('confirm_ms'),
                debug=debug, method=data.get('surface_method'), offset=data.get('pick_center_offset_mm'),
                after=picture(file.with_name('roi.png')), advice=advice(data),
                scores=data.get('candidates', []), timing=[data.get('frame_wait_ms'),
                data.get('inference_and_geometry_ms')], camera=data.get('camera'))


def incident(folder):
    data = json.loads((folder/'incident.json').read_text())
    events = data['timeline']
    joints = [x for x in events if x['kind']=='joints']
    trigger = next((x for x in events if x['kind']=='trigger'), None)
    frames = []
    reference = None
    seen = 0
    previous_stamp = None
    reversals = 0
    for x in data['frames']:
        file = folder/x['file']
        if file.resolve().parent != folder.resolve():
            raise ValueError('Image outside incident')
        pose = min(joints, key=lambda r: abs(r['t_ms']-x['t_ms']), default=None)
        image = cv2.imread(str(file))
        marker = marker_center(image) if image is not None else None
        drift = None
        if marker is not None:
            seen += 1
            if reference is None:
                reference = marker
            drift = round(float(np.linalg.norm(marker-reference)),2)
        stamp = x['camera']['stamp_ns']
        if previous_stamp is not None and stamp <= previous_stamp:
            reversals += 1
        previous_stamp = stamp
        frames.append(dict(t=x['t_ms'], before=picture(file), joints=pose, marker_drift_px=drift))
    return dict(label=folder.name, mode=data['mode'], run=data['run_id'], trigger=trigger,
                samples=frames, marker_count=seen, nonincreasing=reversals, poses=len(joints), errors=[e for e in events if e['kind']!='joints'][-10:])


def paired_rows(folder):
    latest = folder/'paired.json'
    if latest.is_file():
        return json.loads(latest.read_bytes())
    with (folder/'paired.csv').open() as stream:
        return list(csv.DictReader(stream))


def render(paths, output, debug_images=None):
    dev_path(output)
    if output.suffix != '.html':
        raise ValueError('Use an HTML report under logs/dev')
    if debug_images and (not debug_images.is_dir()
                         or sum(bool(list(f.glob('*/inspection.json'))) for f in paths) != 1):
        raise ValueError('Specify one board inspection run and its matching debug directory')
    content = dict(trials=[], inspections=[], incidents=[], latency=[], matrix=[], pairs=[])
    for folder in paths:
        if has_records(folder, 'observations'):
            from .vision_score import score
            for sample in score(folder):
                sample['before'] = picture(folder/sample['input'])
                sample['roi'] = picture(folder/'rois'/(sample['input']+'.png'))
                content['matrix'].append(sample)
        elif (folder/'paired.json').is_file() or (folder/'paired.csv').is_file():
            groups = {}
            for row in paired_rows(folder):
                k = (row['source'], int(row['angle']))
                file = folder/row['file']
                if file.resolve().parent != folder.resolve():
                    raise ValueError('Image outside paired experiment')
                group = groups.setdefault(k, dict(source=k[0],angle=k[1],truth=row['expected']))
                group[row['channel']] = dict(image=picture(file),result=row['verdict'])
            content['pairs'].extend(groups.values())
        elif has_records(folder, 'telemetry'):
            content['trials'].append(trial(folder))
        elif (folder/'incident.json').exists():
            content['incidents'].append(incident(folder))
        elif (folder/'timing.json').exists():
            items = json.loads((folder/'timing.json').read_text())['calls']
            if items:
                p = np.percentile([s['rtt_ms'] for s in items], [50,95,100])
                content['latency'].append([len(items), *p.round(2)])
        elif list(folder.glob('*/inspection.json')):
            content['inspections'].extend(inspection(f, debug_images) for f in sorted(folder.glob('*/inspection.json')))
        else:
            raise ValueError(f'Unknown evidence directory {folder}')
    content['trials'].sort(key=lambda r:r['label'], reverse=True)
    content['incidents'].sort(key=lambda r:r['label'], reverse=True)
    html = (SHARE/'config/diagnosis.html').read_text()
    output.write_text(html.replace('<!--DATA-->', json.dumps(content, ensure_ascii=False,
                      allow_nan=False).replace('<', r'\u003c')))
    print(output.resolve())


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folders', nargs='+', type=Path)
    parser.add_argument('--debug-images', type=Path, help='Stamped debug JPEGs from one matching run')
    parser.add_argument('--out', type=Path, default=Path('logs/dev/part-a.html'))
    a = parser.parse_args()
    render(a.folders, a.out, a.debug_images)
