"""Read-only geometry screen of the team print with the supplied SO-101 jaw meshes."""
import argparse
from pathlib import Path

import numpy as np

from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.kinematics import _rotation, TCP, solve
from bearing_workcell.settings import BENCH, OFFSETS, SHARE, model
from bearing_workcell.team_tray import (BEVEL, INNER, LIP, SEAT, SLOT_H, SLOT_W,
                                        STEM_D, STEM_H, STEM_W, TOP, T, export, pockets)


def transformed(points, origin):
    angles = np.fromstring(origin.get('rpy'), sep=' ')
    shift = np.fromstring(origin.get('xyz'), sep=' ')
    return points @ _rotation(*angles).T + shift


def meshes():
    robot = model()
    files = {}
    for name in ('gripper_link', 'moving_jaw_so101_v1_link'):
        faces = []
        for shape in robot.findall(f'link[@name="{name}"]/collision'):
            mesh = shape.find('geometry/mesh')
            path = SHARE/'models/so101'/mesh.get('filename')
            data = np.fromfile(path, offset=84, dtype=[
                ('n', '<f4', 3), ('xyz', '<f4', (3, 3)), ('tag', '<u2')])
            scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
            faces.append(transformed(data['xyz']*scale, shape.find('origin')))
        files[name] = np.concatenate(faces)
    hinge = robot.find('joint[@name="gripper"]')
    if hinge.find('axis').get('xyz') != '0 0 1':
        raise ValueError('Expected SO-101 Z hinge')
    return files['gripper_link'], files['moving_jaw_so101_v1_link'], hinge.find('origin')


def under(tris, z):
    """Vertices of each triangle clipped at z. Include crossings on long edges."""
    tri = tris[tris[:, :, 2].min(axis=1) <= z]
    low = tri[:, :, 2] <= z
    face, index = np.where(low != np.roll(low, -1, axis=1))
    a = tri[face, index]
    v = tri[face, (index+1) % 3] - a
    return np.vstack((tri[low], a + v*((z-a[:, 2])/v[:, 2])[:, None]))


def check_jaws():
    """Check a straight vertical approach at nominal TCP, without actuating a joint.

    Test the normal and a narrower opening. The outer rim of the neighboring
    pocket is included as a worst-case envelope for a displaced prior bearing.
    """
    hand = BENCH['handoff']
    fixed, moving, hinge = meshes()
    assert BENCH['base_yaw_rad'] == np.pi
    axes = np.array([-1., -1., 1.])
    fixed = (fixed-TCP)*axes
    radius = np.linalg.norm(moving[:, :, :2], axis=2).max()
    row_y = min(abs(y) for _, y in pockets())
    pitch = BENCH['pocket_pitch_m']
    tallest = max(parts[2] for parts in BENCH['bearings'].values())
    # Sample every 0.001 rad. Inflate each halfspace by the maximum distance
    # the moving finger can travel between a sample and its nearest pose.
    q0, q1 = hand['hold_rad'], hand['open_rad']
    samples = np.linspace(q0, q1, 36)
    pad = radius*(samples[1]-samples[0])/2
    rows = []
    for q in samples:
        moving_body = (transformed(moving@_rotation(0, 0, q).T, hinge)-TCP)*axes
        for name, body in [('fixed', fixed), ('moving', moving_body)]:
            if name == 'fixed' and q != q0:
                continue
            for spec, (_, od, height, _) in BENCH['bearings'].items():
                drop = SEAT + height/2 + hand['drop_clearance_m']
                at_rim = under(body, TOP-drop+pad)
                at_handle = under(body, TOP+STEM_H-drop+pad)
                at_part = under(body, SEAT+tallest-drop+pad)
                at_own = under(body, height/2)
                rows.append(dict(spec=spec, jaw=name, q_rad=q,
                    rim_y_mm=(SLOT_W/2-np.abs(at_rim[:, 1]).max()-pad)*1000,
                    floor_mm=(drop+body[:, :, 2].min()-SEAT-pad)*1000,
                    handle_y_mm=(row_y-STEM_D/2-np.abs(at_handle[:, 1]).max()-pad)*1000,
                    neighbour_x_mm=(pitch-INNER-np.abs(at_part[:, 0]).max()-pad)*1000,
                    part_gap_x_mm=(np.abs(at_own[:, 0]).min()-od/2)*1000))
    def summary(limit):
        return {k: round(min(r[k] for r in rows if r['q_rad'] <= limit+1e-12), 4)
                for k in ['rim_y_mm', 'floor_mm', 'handle_y_mm', 'neighbour_x_mm']}
    gaps = {spec: {r['jaw']: round(r['part_gap_x_mm'], 4) for r in rows
                   if r['spec'] == spec and r['q_rad'] == q0} for spec in BENCH['bearings']}
    return dict(hold_rad=q0, configured_open_rad=q1, candidate_open_rad=.105,
                jaw_step_rad=round(samples[1]-samples[0], 6), interpolation_pad_mm=pad*1000,
                configured=summary(q1), candidate=summary(.105),
                positive_separation_at_hold_mm=gaps)


def check_motion():
    """Replay the fixed-fixture transfer with a payload envelope and the new Z."""
    from check_route_transfer import interpolate, path
    from bearing_workcell.arm import joint_limits
    from bearing_workcell.route_motion import RouteArm
    arm = RouteArm.__new__(RouteArm)
    arm.limits = joint_limits()
    h = BENCH['handoff']
    x, y, _ = OFFSETS['conveyor_pick_zone']
    arm.position = solve(x, y, h['lift_pose_m'], h['hold_rad'])
    slots = [np.array(OFFSETS['slot_'+s+'_origin']) for s in ('a', 'b')]
    # The handle projects by 2 mm on each side only at the top. Use its
    # entire footprint over the full height for a conservative screen.
    handle = np.array([STEM_W/2+LIP, STEM_D/2])
    results = []
    for safe in [h['pre_place_m'], .048]:
        for index, (dx, dy) in enumerate(pockets()):
            for i, slot in enumerate(slots):
                x, y = slot[:2]+[dx, dy]
                target = solve(x, y, safe, h['hold_rad'])
                command, _ = arm.planned_transfer(target)
                points, axes = path(interpolate(command, 501))
                for spec, (_, od, height, _) in BENCH['bearings'].items():
                    release = SEAT+height/2+h['drop_clearance_m']
                    solve(x, y, release, h['hold_rad'])
                    solve(x, y, release, h['open_rad'])
                    tilt = np.linalg.norm(axes[:, :2], axis=1)
                    reach = od/2+height/2*tilt
                    low = points[:, 2]-height/2*np.abs(axes[:, 2])-od/2*tilt
                    gap = float('inf')
                    for other in slots:
                        side = np.maximum(np.abs(points[:, :2]-other[:2])-handle, 0.)
                        xy = np.linalg.norm(side, axis=1)-reach
                        z = low-other[2]-TOP-STEM_H
                        gap = min(gap, float(np.maximum(xy, z).min()))
                    results.append(dict(slot=i, idx=index, spec=spec, approach_mm=safe*1000,
                                        handle_mm=round(gap*1000, 4)))
    return results


def measure(volume):
    jaws = check_jaws()
    motion = check_motion()
    density = 1.24
    body = [T['width_m']*1000, T['depth_m']*1000, TOP*1000]
    return dict(body_mm=body, total_height_mm=(TOP+STEM_H)*1000,
                 seat_z_mm=round(SEAT*1000, 5), delta_open_bench_z_mm=round((SEAT-T['floor_m'])*1000, 5),
                 pocket_mm=[INNER*2000, T['collar_height_m']*1000],
                 relief_mm=[SLOT_W*1000, SLOT_H*1000], bevel_mm=BEVEL*1000,
                 volume_cm3=volume*1e6, assumed_density_g_cm3=density,
                 estimated_solid_mass_g=volume*1e6*density,
                 contact_z_mm=T['handle_contact_m']*1000, simulated_fixture_unchanged=True,
                 jaws=jaws, payload_paths=motion, physical_grasp_validated=False)


def review(folder):
    folder = dev_path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    stats = measure(export(folder))
    dump(folder/'interference.json', stats, exclusive=True)
    return stats


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    stats = review(args.out)
    print(stats['jaws'])
    for z in sorted({p['approach_mm'] for p in stats['payload_paths']}):
        gaps = [p['handle_mm'] for p in stats['payload_paths'] if p['approach_mm'] == z]
        print(f'{z:g} mm approach, {sum(g <= 0 for g in gaps)}/{len(gaps)} overlaps, '
              f'min. margin {min(gaps)} mm')
    print('Geometry only. No physical grip, seal or transfer tested.')
