"""Check measured Gazebo state and contacts. Do not infer transfer from FK alone."""
from collections import Counter, defaultdict
from hashlib import sha256
from pathlib import Path
import argparse
import json

import numpy as np

from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.settings import BENCH
from bearing_workcell.team_tray import SLOT_W
from print_physics import DT, POST, PRE, install, layouts, reference
from bearing_workcell.tray_policy import HOLD_MS, MAX_XY_ERROR_MM, release_steps


def require(condition, msg):
    if not condition:
        raise ValueError(msg)


def contacts(path, job):
    starts = job['start']
    seat = 'tray_'+job['prior'][6]+'::body::seat_'+job['prior'][-1]
    body = 'payload::body::part'
    events = {}
    last = -1
    with path.open() as fp:
        for line in fp:
            step, a, b, depth = line.split()
            step, depth = int(step), float(depth)*1000
            require(last <= step < job['length'] and step >= 0 and np.isfinite(depth), 'Bad contact')
            last = step
            arm = any(v.startswith('arm_') for v in (a, b))
            if body in (a, b):
                other = a if b == body else b
                if other == 'belt::body::tread' and step < starts['carry']:
                    tag = 'belt'
                elif other == seat and step >= starts['open']:
                    tag = 'seat'
                elif other.startswith(('arm_fixed::', 'arm_moving::')):
                    if step < starts['close']:
                        tag = 'early_finger'
                    elif step < starts['open']:
                        tag = 'grip'
                    elif step < starts['withdraw']:
                        tag = 'opening'
                    else:
                        tag = 'finger_return'
                elif '::rim_' in other:
                    tag = 'rim'
                else:
                    tag = 'other_part_contact'
            elif arm:
                tag = 'arm_obstacle'
            else:
                tag = 'unexpected'
            row = events.setdefault(tag, dict(first=step, last=step, pairs=0, max_depth_mm=-1.))
            row['last'] = step
            row['pairs'] += 1
            if row['max_depth_mm'] < depth:
                row.update(max_depth_mm=round(depth, 8), at=step, objects=[a,b])
    return events


def insertion_envelope(xyz, axis, site, od, height):
    """Conservative radial clearance while the lowest point is below the lip.

    Use measured positions and tilt across descent and hold, including the
    relief cutouts where a part could exceed the radius without hitting ODE.
    The print uses 48 chords per retained arc, as in print_world.
    """
    radius, half = od*500, height*500
    sine = np.sqrt(np.maximum(0., 1.-axis**2))
    near = xyz[:, 2]-half*np.abs(axis)-radius*sine <= site['rim_z_mm']
    if not near.any():
        return None, None
    bore = site['bore_mm']
    span = np.pi-2*np.arcsin(1000*SLOT_W/bore)
    limit = bore/2*np.cos(span/96)-radius
    center = np.array([site['x_mm'], site['y_mm']])
    offsets = np.linalg.norm(xyz[near, :2]-center, axis=1)
    return float(offsets.max()), float(limit-np.max(offsets+half*sine[near]))


def audit_case(folder, idx, layout, spec, label, *, substeps=1):
    stem = folder/str(idx)
    job = json.loads(stem.with_suffix('.json').read_text())
    s = job['start']
    n = job['length']
    window = 100*substeps
    require(list(s) == ['ready', 'descend', 'close', 'lift', 'carry', 'approach', 'insert',
                        'hold', 'open', 'withdraw', 'raise', 'settle']
            and s['ready'] == 0 and s['descend'] == PRE*substeps and n-s['settle'] == POST*substeps
            and min(np.diff(list(s.values()))) > 0, 'Unexpected phase schedule')
    name, offsets, ticks, shift = layout
    site = install(**offsets)[0]['pockets'][label]
    require(job['spec'] == spec and job['pocket'] == label and job['ticks'] == ticks
            and job['actual'] == site and job['prior'] == 'prior_'+label[5].lower()+'_'+label[-1],
            'Incorrect physical target')
    raw = stem.with_suffix('.fk').read_bytes()
    require(sha256(raw).hexdigest() == job['fk_sha256'], 'Changed arm trajectory')
    links = (folder/'links').read_text().split()
    fk = np.frombuffer(raw).reshape(n, len(links)+1, 7)
    data = np.fromfile(stem.with_suffix('.traj')).reshape(n, 16)
    require(np.isfinite(data).all() and np.isfinite(fk).all()
            and np.allclose(np.diff(data[:,0]), DT/substeps, atol=1e-10, rtol=0)
            and np.allclose(np.linalg.norm(data[:,4:8],axis=1), 1., atol=1e-6)
            and np.allclose(data[:,15], fk[:,links.index('arm_fixed')+1,2], atol=1e-7),
            'Missing physics steps or incorrect link playback')
    start, end = s['hold'], s['open']
    require(end-start == release_steps(DT)*substeps
            and np.all(fk[start:end] == fk[start-1]), 'Missing or moving pre-release hold')
    held_ms = (data[end,0]-data[start,0])*1000
    require(abs(held_ms-HOLD_MS) < 1e-6, 'Wrong pre-release duration in Gazebo')
    events = contacts(stem.with_suffix('.contacts'), job)
    fail = [k for k in events if k not in ('belt', 'seat', 'grip', 'opening')]
    lift, release, withdraw = (s[k] for k in ('lift', 'open', 'withdraw'))
    attached = (np.arange(n) >= lift) & (np.arange(n) < release)
    _, od, h, _ = BENCH['bearings'][spec]
    radial_limit = (site['bore_mm'] - od*1000)/2
    z_limit = BENCH['handoff']['seat_z_tolerance_m']*1000
    xyz = data[:,1:4]*1000
    origin = np.array([site['x_mm'], site['y_mm'], site['seat_z_mm']+h*500])
    delta = xyz-origin
    xy = np.linalg.norm(delta[:,:2], axis=1)
    tracking = np.linalg.norm(xyz-fk[:,0,:3]*1000,axis=1)
    before = release-1
    drop = delta[before,2]
    axis = 1-2*(data[:,5]**2+data[:,6]**2)
    tilt = np.degrees(np.arccos(np.clip(axis, -1, 1)))
    drift = np.linalg.norm(np.ptp(xyz[-window:],axis=0))
    z_err = np.max(abs(delta[-window:,2]))
    if 'belt' not in events or events['belt']['first'] >= s['close']:
        fail.append('belt_missing')
    if 'grip' not in events or events['grip']['first'] >= lift:
        fail.append('no_finger_contact')
    if not np.array_equal(data[:,14], attached) or tracking[lift-1] >= 1000*BENCH['pick_tolerance_m']:
        fail.append('pick')
    if (tracking[attached].max() >= 1000*BENCH['pick_tolerance_m']
            or xyz[s['carry']-1,2] < BENCH['handoff']['lift_pose_m']*1000-z_limit):
        fail.append('transport')
    descent = slice(s['insert'], release)
    max_insert, insert_gap = insertion_envelope(xyz[descent], axis[descent], site, od, h)
    if insert_gap is None or insert_gap <= 0:
        fail.append('insertion_envelope')
    if not xy[before] < radial_limit or abs(drop-job['drop_mm']) > z_limit:
        fail.append('entry')
    if ('seat' not in events or events['seat']['first'] <= release
            or events['seat']['last'] < n-10*substeps or drop < 1. or z_err > z_limit):
        fail.append('seat')
    if max(xy[-window:]) > radial_limit:
        fail.append('fit')
    if drift > .05 or max(tilt[-window:]) > 1.:
        fail.append('unstable')
    if (xyz[withdraw,2] > origin[2]+z_limit
            or data[-1,15]-data[withdraw,15] < .030):
        fail.append('withdrawal')
    after_seat = events.get('opening',{}).get('last',-1) > events.get('seat',{}).get('first',n)
    return dict(layout=name, spec=spec, pocket=label, steps=n, faults=fail, contacts=events,
                fk_sha256=job['fk_sha256'], hold_ms=round(held_ms,6), opening_contact_after_seat=after_seat, substeps=substeps,
                max_insert_mm=max_insert, insertion_clearance_mm=insert_gap,
                entry_mm=float(xy[before]), drop_mm=float(drop), fit_limit_mm=radial_limit,
                max_track_mm=float(tracking[attached].max()), pick_error_mm=float(tracking[lift-1]),
                final_mm=float(xy[-1]), max_final_mm=float(max(xy[-window:])), z_mm=float(z_err),
                final_tilt_deg=float(max(tilt[-window:])), drift_mm=float(drift),
                shift_mm=float(np.linalg.norm(xyz[-1,:2]-xyz[before,:2])),
                during_withdraw_mm=float(np.linalg.norm(np.ptp(xyz[withdraw:],axis=0))),
                clearance_mm=float(radial_limit-max(xy[-window:])),
                trace=str(stem.relative_to(folder.parent))+'.traj')


def collect(root, partial=False):
    manifest = json.loads((root/'experiment.json').read_text())
    require(manifest.get('tray_control') == dict(hold_ms=HOLD_MS, max_xy_error_mm=MAX_XY_ERROR_MM,
                                                 residual_accepted=True), 'Wrong tray policy')
    results = defaultdict(list)
    seen = set()
    for layout, spec in manifest['groups']:
        name = layout[0]
        require((name, spec) not in seen and tuple(layout) in list(layouts(with_boundary=True)),
                'Unknown or duplicate layout')
        seen.add((name,spec))
        directory = root/(name+'-'+spec)
        labels = list(reference())
        if name in ('miss','blocked'):
            labels = labels[:1]
        engine = directory/'engine.log'
        if partial and (not engine.exists() or engine.read_text().count(' steps=') != len(labels)):
            continue
        text = engine.read_text()
        require('ode dt=0.001' in text and text.endswith('exit 0\n') and text.count(' steps=') == len(labels), 'Incomplete '+str(engine))
        for idx, label in enumerate(labels):
            result = audit_case(directory, idx, layout, spec, label)
            require(f"{idx} steps={result['steps']} " in text, 'Wrong step count')
            results[name.rstrip('0123456789')].append(result)
    return results


def check_matrix(results):
    """Require every route and both controls, with blind mixed/boundary pairs."""
    expected = {(name, spec, pocket)
                for name, *_ in layouts(with_boundary=True)
                for spec in BENCH['bearings'] for pocket in reference()
                if name not in ('miss', 'blocked')
                or (spec == '608ZZ' and pocket == next(iter(reference())))}
    commands = {}
    for group in results.values():
        for row in group:
            key = row['layout'], row['spec'], row['pocket']
            require(key not in commands, 'Duplicate trial '+str(key))
            commands[key] = row['fk_sha256']
    require(commands.keys() == expected, 'Incomplete printed-tray stress matrix')
    for (name, spec, pocket), digest in commands.items():
        if name.startswith('boundary'):
            other = 'mixed'+name[len('boundary'):]
            require(commands[other, spec, pocket] == digest,
                    'Physical residual changed the commanded trajectory')


def summarize(results):
    summary = {}
    for key, group in results.items():
        issues = Counter(f for r in group for f in r['faults'])
        worst = max(group,key=lambda r:r['max_final_mm'])
        summary[key] = dict(total=len(group),passed=sum(not r['faults'] for r in group),
                            faults=dict(issues), worst=worst['trace'],
                            max_final_mm=worst['max_final_mm'],
                            max_z_mm=max(r['z_mm'] for r in group),
                            steps=sum(r['steps'] for r in group))
        print(key, summary[key])
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--require-boundary', action='store_true',
                        help='Require the complete matrix and identical paired commands')
    args = parser.parse_args()
    root = dev_path(args.folder.absolute())
    results = collect(root)
    if args.require_boundary:
        check_matrix(results)
    summary = summarize(results)
    dump(root/'review.json', dict(summary=summary, results=results))
    if ('miss' not in results or 'pick' not in results['miss'][0]['faults']
            or 'blocked' not in results or not {'arm_obstacle','rim'} <= set(results['blocked'][0]['faults'])):
        raise SystemExit('Missing collision or grasp control')
    if any(x['faults'] for k,x in summary.items() if k not in ('miss','blocked')):
        raise SystemExit(1)
