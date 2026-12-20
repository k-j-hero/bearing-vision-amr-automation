"""Isolated Gazebo Classic ODE experiment for the printed tray. No real motion."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from itertools import product
import json
from math import cos, sin, radians, hypot, nextafter
import os
from pathlib import Path
import socket
import subprocess
import time

import numpy as np

from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.tray_policy import HOLD_MS, MAX_XY_ERROR_MM, check_xy_error_mm
from field_tray import reference
from print_arm import arm_models, generate
from print_world import fixtures
import print_routes as pr

DT = .001
PRE, POST = 120, 350


def world(layout, spec):
    bore, od, h, mass = BENCH['bearings'][spec]
    iz = mass*(od**2+bore**2)/8
    ix = iz/2+mass*h*h/12
    return f"""<sdf version="1.6"><world name="default">
      <gravity>0 0 -9.81</gravity>
      <physics name="ode" type="ode"><max_step_size>{DT}</max_step_size>
      <real_time_update_rate>0</real_time_update_rate>
      <ode><solver><type>quick</type><iters>100</iters></solver>
      <constraints><contact_max_correcting_vel>0.02</contact_max_correcting_vel>
      <contact_surface_layer>0.00002</contact_surface_layer></constraints></ode></physics>
      {fixtures(layout, spec, None)}
      {arm_models(kinematic=True)}
      <model name="payload"><link name="body">
        <inertial><mass>{mass}</mass><inertia><ixx>{ix}</ixx><iyy>{ix}</iyy><izz>{iz}</izz></inertia></inertial>
        <collision name="part"><geometry><cylinder><radius>{od/2}</radius>
          <length>{h}</length></cylinder></geometry></collision>
      </link></model>
    </world></sdf>"""


def write_job(folder, idx, case, true_layout, ticks=False, pick_shift=0.):
    phases, poses = generate(case, DT, ticks)
    links = [k for k in poses if k != 'payload']
    (folder/'links').write_text(' '.join(links))
    fk = np.hstack([poses[k] for k in ['payload', *links]])
    fk = np.pad(fk, ((PRE, POST), (0, 0)), mode='edge')
    if not np.isfinite(fk).all():
        raise ValueError('Non-finite arm trajectory')
    phases = ['ready']*PRE + phases + ['settle']*POST
    starts = {s: phases.index(s) for s in dict.fromkeys(phases)}
    fk.tofile(folder/f'{idx}.fk')
    spec = case['spec']
    x, y, z = OFFSETS['conveyor_pick_zone']
    pick = [x, y+pick_shift/1000, z+BENCH['bearings'][spec][2]/2+.00002]
    slot, pocket = case['pocket'].split('/')
    prior = f'prior_{slot[-1].lower()}_{pocket}'
    cmd = [idx, prior, len(fk), starts['lift'], starts['open'], *pick, BENCH['pick_tolerance_m']]
    job = dict(spec=spec, pocket=case['pocket'], ticks=ticks, start=starts, length=len(fk),
               pick_m=pick, nominal_target_mm=case['target_mm'], actual=true_layout['pockets'][case['pocket']],
               drop_mm=pr.DROP, prior=prior, fk_sha256=sha256(fk.tobytes()).hexdigest())
    dump(folder/f'{idx}.json', job)
    return ' '.join(map(str, cmd))+'\n'


def run(binary, folder):
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    env = dict(os.environ, GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',
               GAZEBO_IP='127.0.0.1', GAZEBO_MODEL_DATABASE_URI='', GAZEBO_PLUGIN_PATH='')
    # A server which wrote the last state can still hang at shutdown. Never
    # count a hung process as a clean exit. Preserve the evidence and replay.
    log_path = folder/'engine.log'
    count = len((folder/'jobs').read_text().splitlines())
    for attempt in range(2):
        with log_path.open('w') as log:
            with subprocess.Popen([binary, folder], env=env, stdout=log, stderr=log) as proc:
                deadline = time.monotonic()+240
                try:
                    while proc.poll() is None:
                        if log_path.read_text().count(' steps=') == count:
                            deadline = min(deadline, time.monotonic()+10)
                        if time.monotonic() >= deadline:
                            raise subprocess.TimeoutExpired(proc.args, 240)
                        time.sleep(.25)
                except BaseException as exc:
                    proc.kill()
                    proc.wait()
                    if (not isinstance(exc, subprocess.TimeoutExpired) or attempt
                            or log_path.read_text().count(' steps=') != count):
                        raise
                    archive = folder/'stalled_shutdown'
                    archive.mkdir()
                    for file in [log_path,*folder.glob('*.traj'),*folder.glob('*.contacts')]:
                        file.rename(archive/file.name)
                    continue
                if proc.returncode:
                    raise subprocess.CalledProcessError(proc.returncode,proc.args)
                log.write('exit 0\n')
                return


def layouts(*, residual=MAX_XY_ERROR_MM, with_boundary=False):
    # The actual fixture and the calibration used by IK are separate inputs.
    yield 'nominal', {}, False, 0.
    for kind in ('axes', 'yaw'):
        for n, (dx, dy, third) in enumerate(product((-.5, .5), repeat=3)):
            install = dict(dx=dx, dy=dy)
            if kind == 'axes':
                install.update(dz=third)
            else:
                install.update(yaw=third, bore=22.95)
            yield f'{kind}{n}', install, kind == 'axes', 0.
    for n, (x, y) in enumerate(((residual, 0.), (-residual, 0.), (0., residual), (0., -residual))):
        yield f'residual{n}', dict(ex=x, ey=y), False, 0.
    # Simultaneous stress, with residual radial error sampled in eight directions.
    for n, (dx, dy, dz) in enumerate(product((-.5, .5), repeat=3)):
        a = radians(n*45)
        fixture = dict(dx=dx, dy=dy, dz=dz, yaw=dx, bore=22.95)
        yield f'mixed{n}', dict(fixture, ex=.15*cos(a), ey=.15*sin(a)), True, 0.
        if with_boundary:
            # Match the original mixed stress. Avoid exceeding the radial bound
            # by a floating-point ulp when projecting onto the diagonal.
            r = check_xy_error_mm(residual)
            while hypot(r*cos(a), r*sin(a)) > residual:
                r = nextafter(r, 0.)
            yield f'boundary{n}', dict(fixture, ex=r*cos(a), ey=r*sin(a)), True, 0.
    yield 'miss', {}, False, 5.
    yield 'blocked', dict(ey=6.), False, 0.


def install(dx=0., dy=0., dz=0., yaw=0., bore=23., ex=0., ey=0.):
    actual, taught = reference(), reference()
    angles = {}
    for label, row in taught.items():
        slot = label.split('/')[0]
        sign = 1 if slot == 'SLOT_A' else -1
        a = angles[slot] = radians(sign*yaw)
        ux, uy, _ = OFFSETS[slot.lower()+'_origin']
        x = row['x_mm'] - ux*1000
        y = row['y_mm'] - uy*1000
        row['x_mm'] += sign*dx + x*(cos(a)-1) - y*sin(a)
        row['y_mm'] += sign*dy + y*(cos(a)-1) + x*sin(a)
        for key in ('rim_z_mm', 'seat_z_mm'):
            row[key] += sign*dz
        row['bore_mm'] = bore
        actual[label] = dict(row, x_mm=row['x_mm']+ex, y_mm=row['y_mm']+ey)
    return dict(pockets=actual, yaw_rad=angles), taught


def retarget(case, taught):
    site = taught[case['pocket']]
    xyz = [site[k] for k in ('x_mm', 'y_mm', 'seat_z_mm')]
    if xyz == case['target_mm']:
        return case
    spec = case['spec']
    phases = pr._plan(*xyz, pr.NOMINAL[spec], BENCH['bearings'][spec][2]*1000, False)
    return dict(case, target_mm=xyz, path=[data for _, data in phases])


def batch(root, binary, cases, layout, spec):
    name, offsets, ticks, shift = layout
    folder = root/(name+'-'+spec)
    folder.mkdir(exist_ok=False)
    residual = hypot(offsets.get('ex', 0.), offsets.get('ey', 0.))
    if residual and name != 'blocked':  # deliberate obstacle fault after calibration
        check_xy_error_mm(residual)
    real, taught = install(**offsets)
    (folder/'cell.world').write_text(world(real, spec))
    dump(folder/'layout.json', dict(installation=offsets, actual=real, taught=taught))
    chosen = [case for case in cases if case['spec'] == spec]
    if name in ('blocked', 'miss'):
        chosen = chosen[:1]
    jobs = [write_job(folder, i, retarget(case, taught), real, ticks, shift)
            for i, case in enumerate(chosen)]
    (folder/'jobs').write_text(''.join(jobs))
    run(binary, folder)
    print(name, spec, len(jobs), 'replayed', flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--preflight', type=Path, required=True)
    p.add_argument('--workers', type=int, default=3)
    p.add_argument('--include', nargs='+', help='Optional layout name prefixes (default: all)')
    p.add_argument('--with-boundary', action='store_true',
                   help='Add eight mixed installations at the radial calibration limit')
    args = p.parse_args()
    root = dev_path(args.out.absolute())
    root.mkdir(exist_ok=False)
    profile = json.loads(dev_path(args.preflight).read_text())
    report = profile['corrected']
    check_xy_error_mm(report['inputs']['xy_error_mm'])
    if profile.get('tray_control') != dict(hold_ms=HOLD_MS, max_xy_error_mm=MAX_XY_ERROR_MM,
                                           residual_accepted=True):
        raise ValueError('Regenerate the preflight with the active tray policy')
    cases = report['cases']
    if (report['rejected'] or report['tick_sampling'] or report['inputs']['pockets'] != reference()
            or report['max_od_mm'] != pr.NOMINAL or report['drop_mm'] != pr.DROP
            or len(cases) != 36 or {(r['pocket'], r['spec']) for r in cases}
            != set(product(reference(), pr.NOMINAL))):
        raise ValueError('Expected the complete nominal print preflight')
    binary = root/'print_ode'
    source = Path(__file__).with_name('print_ode.cc')
    flags = subprocess.check_output(['pkg-config', '--cflags', '--libs', 'gazebo'], text=True)
    subprocess.run(['g++', '-O2', source, *flags.split(), '-std=c++17', '-o', binary], check=True)
    groups = [(layout, spec) for layout in layouts(with_boundary=args.with_boundary)
              if not args.include or layout[0].startswith(tuple(args.include))
              for spec in pr.NOMINAL if layout[0] not in ('miss', 'blocked') or spec == '608ZZ']
    if not groups:
        raise ValueError('No matching scenarios')
    dump(root/'experiment.json', dict(step=DT, pre=PRE, post=POST, groups=groups,
                                     tray_control=profile['tray_control'],
                                     preflight_sha256=sha256(args.preflight.read_bytes()).hexdigest()))
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs = [pool.submit(batch, root, binary, cases, *group) for group in groups]
        for job in jobs:
            job.result()


if __name__ == '__main__':
    main()
