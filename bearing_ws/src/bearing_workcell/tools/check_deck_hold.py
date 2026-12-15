"""Check a released tray on the isolated Gazebo deck without sending motion commands."""
import argparse
import math
from pathlib import Path
from time import monotonic, sleep

from gazebo_msgs.srv import GetEntityState
import numpy as np
import rclpy

from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.settings import BENCH, CFG, OFFSETS, local_only, timeout
from bearing_workcell.trial import name


SECONDS = (0, 5, 15, 30, 60)
SAMPLE_PERIOD_S = .08
TARGET = np.array(OFFSETS['tb3_dock_deck']) + [0, 0, OFFSETS['table_height_abs']]


def read_pose(node, client, entity, reference='world'):
    future = client.call_async(GetEntityState.Request(name=entity, reference_frame=reference))
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout('modbus_io'))
    if not future.done():
        future.cancel()
        raise TimeoutError('COM_TIMEOUT')
    result = future.result()
    if not result.success:
        raise RuntimeError('Missing Gazebo entity or frame: '+entity+' / '+reference)
    pos = result.state.pose.position
    rot = result.state.pose.orientation
    xyz = np.array([pos.x, pos.y, pos.z])
    q = np.array([rot.x, rot.y, rot.z, rot.w])
    if not np.isfinite(xyz).all() or not np.isclose(np.linalg.norm(q), 1.):
        raise ValueError('Invalid simulation pose')
    stamp = result.header.stamp
    return xyz, q, stamp.sec + stamp.nanosec / 1e9


def observe(node, client):
    if not client.wait_for_service(timeout_sec=timeout('inspect_service')):
        raise TimeoutError('COM_TIMEOUT')
    deck, _, _ = read_pose(node, client, 'part_a_tb3_deck_hil')
    if np.linalg.norm(deck - TARGET) > 1e-6:
        raise ValueError('Unexpected independent deck pose')
    samples, checkpoints = [], []
    start = monotonic()
    next_idx = 0
    while next_idx < len(SECONDS):
        if monotonic()-start > SECONDS[-1]*2 + timeout('inspect_service'):
            raise TimeoutError('Simulation clock stalled')
        xyz, (x, y, z, w), sim_time = read_pose(node, client, 'trial_slot_a')
        if not samples:
            epoch = sim_time
        elapsed = sim_time - epoch
        if samples and elapsed < samples[-1]['elapsed_s']:
            raise ValueError('Simulation restarted')
        row = dict(elapsed_s=elapsed, delta_mm=((xyz-TARGET)*1000).tolist(),
                   error_mm=float(np.linalg.norm(xyz-TARGET)*1000),
                   yaw_deg=math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))))
        samples.append(row)
        if elapsed >= SECONDS[next_idx]:
            # Ask Gazebo for both bodies in one query per pocket. This keeps
            # tray translation and yaw out of the part's in-pocket offset.
            offsets = []
            for i in range(CFG['system']['tray_capacity']):
                part, _, _ = read_pose(node, client, name(i), f'trial_slot_a::pocket_{i}')
                offsets.append((1000*part).tolist())
            check = dict(row, requested_s=SECONDS[next_idx], parts_in_pocket_mm=offsets,
                         max_radial_mm=max(math.hypot(*p[:2]) for p in offsets))
            checkpoints.append(check)
            print(f"{elapsed:.2f} s  tray {row['error_mm']:.3f} mm  max radial {check['max_radial_mm']:.3f} mm",
                  flush=True)
            next_idx += 1
        sleep(SAMPLE_PERIOD_S)
    return assess(samples, checkpoints)


def assess(samples, checkpoints):
    """A missed interval is inconclusive, even if both endpoints look stable."""
    # A scheduling delay of one extra polling period is allowed. Use simulation
    # time here, so pausing a world does not silently consume a checkpoint.
    gap = max(b['elapsed_s'] - a['elapsed_s'] for a, b in zip(samples, samples[1:]))
    complete = (gap <= 2*SAMPLE_PERIOD_S + 1e-9
                and tuple(r['requested_s'] for r in checkpoints) == SECONDS
                and all(0 <= r['elapsed_s'] - r['requested_s'] <= 2*SAMPLE_PERIOD_S + 1e-9
                        for r in checkpoints))
    limit = BENCH['handoff']['pad_tolerance_m']*1000
    part_limit = BENCH['handoff']['part_tolerance_m']*1000
    stable = max(r['error_mm'] for r in samples) <= limit
    # The moving fixture only carries six 608ZZs. The gross action tolerance
    # alone cannot establish continued seating inside a 23 mm pocket.
    radius = (BENCH['tray']['pocket_diameter_m']-BENCH['bearings']['608ZZ'][1])*500
    z_limit = BENCH['handoff']['seat_z_tolerance_m']*1000
    retained = all(len(r['parts_in_pocket_mm']) == CFG['system']['tray_capacity']
                   and all(len(v) == 3 and np.linalg.norm(v) <= part_limit
                           and math.hypot(*v[:2]) <= radius + 1e-9 and abs(v[2]) <= z_limit
                           for v in r['parts_in_pocket_mm']) for r in checkpoints)
    return dict(scope='Independent stationary deck, post-action Gazebo time only',
                samples=samples, checkpoints=checkpoints, limit_mm=limit,
                part_limit_mm=part_limit, radial_limit_mm=radius, z_limit_mm=z_limit,
                tray_position_passed=stable,
                max_sample_gap_s=gap, sampling_complete=complete,
                parts_retained=retained, passed=complete and stable and retained)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    local_only()
    if CFG['system']['mode'] != 'sim':
        parser.error('Independent simulation only')
    dest = dev_path(args.out)
    rclpy.init()
    node = rclpy.create_node('part_a_deck_hold')
    try:
        result = observe(node, node.create_client(GetEntityState, '/gazebo/get_entity_state'))
        dump(dest, result, exclusive=True)
        return 0 if result['passed'] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
