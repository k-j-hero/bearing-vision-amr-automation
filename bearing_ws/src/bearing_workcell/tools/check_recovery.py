"""Read-only preflight of a *new*, empty route bench after an idle E-stop.

Run before starting a new PickPlace server. Never clears a latch, releases a
register, drives hardware or certifies an interrupted batch for resumption.
"""
import argparse
import json
from pathlib import Path
from time import monotonic, time

import numpy as np

from bearing_workcell.evidence import dev_path
from bearing_workcell.settings import (
    ARM, BENCH, CFG, LOCAL, PORT, STATES, TRAJECTORY, UNIT, local_only, timeout,
)
from controller_log import KEYS, check_counts, idle_abort, timestamp

SEQUENCE = [
    ('GLOBAL_ESTOP', 'ERROR', 'COM_TIMEOUT'),
    ('ESTOP_CLEARED', 'ERROR', 'NONE'),
    ('RECOVERY_START', 'RECOVERING', 'NONE'),
    ('RECOVERY_DONE', 'IDLE', 'NONE'),
]
MODELS = {'test_cell', 'tread', 'so101', 'route_slot_a_origin', 'route_slot_b_origin'}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def stamp(row):
    return timestamp(row).timestamp()


def recovery(log, run_id, now, *, live=False):
    """A dedicated run may have one stop. Do not skip evidence of a late goal."""
    require(run_id and log.endswith(b'\n'), 'Missing run or incomplete log')
    rows = [json.loads(line) for line in log.splitlines()]
    require(all(isinstance(r, dict) and KEYS <= r.keys() and isinstance(r['meta'], dict)
                and r['run_id'] == run_id and r['mode'] == 'sim' and r['exp_tag'] == 'dev_test'
                and r['jig_ver'] == CFG['system']['jig_ver']
                and type(r['step_ms']) is int and r['step_ms'] >= 0 for r in rows),
            'Expected a dedicated sim/dev_test run')
    times = [stamp(r) for r in rows]
    require(times == sorted(times) and times[-1] <= now, 'Inconsistent event clock')
    require(sum(r['event'] == 'GLOBAL_ESTOP' for r in rows) == 1 and
            [(r['event'], r['state'], r['fail_code']) for r in rows[-4:]] == SEQUENCE,
            'Stop repeated, late action or incomplete recovery')
    prior = rows[:-4]
    # The current controller also wakes the batch FSM immediately before ESTOP.
    # Only pair an idle abort with that same stop. Older logs omit this event.
    paired = bool(prior) and prior[-1]['event'] == 'BATCH_ABORT'
    require(paired or not live, 'Missing idle batch abort from live controller')
    if paired:
        abort = prior.pop()
        reason = rows[-4]['meta'].get('reason')
        require(isinstance(reason, str) and reason.strip()
                and reason not in ('NODE_SHUTDOWN', 'BATCH_ABORTED')
                and idle_abort(abort, reason),
                'Expected an idle batch abort paired with the same E-stop')
    require(all(r['event'] in ('WORK_ORDER_APPLIED', 'OPERATOR_PAUSE')
                and r['state'] == 'IDLE' and r['fail_code'] == 'NONE' for r in prior),
            'Nonempty or interrupted work requires manual reconciliation')
    return times[-1]


def check_state(state, run_id, started, now):
    require(started < stamp(state) <= now and now-stamp(state) <= timeout('operator_cmd_service'),
            'Stale or future controller heartbeat')
    require(state['run_id'] == run_id and state['mode'] == 'sim' and state['exp_tag'] == 'dev_test'
            and state['cell_state'] == 'IDLE' and state['amr_state'] == 'WAIT_TRAY'
            and state['corridor_locked_by'] is None and state['last_fail_code'] == 'NONE'
            and state['fail_event_seq'] == 1, 'Controller is not recovered and idle')
    expected = dict(fsm='READY_EMPTY', count=0, capacity=CFG['system']['tray_capacity'])
    check_counts(state['counters'])
    require(state['slots'] == {'SLOT_A': expected, 'SLOT_B': expected}
            and all(state['counters'][k] == 0 for k in ('ok_total', 'ng_total', 'batches_done')),
            'Slot or count mismatch')


def check_fixture(models, registers, joints, prior, now):
    require(set(models) == MODELS and len(models) == len(MODELS), 'Expected an empty route fixture')
    require(registers == [0, 0], 'Conveyor not idle or request pending')
    require(len(joints) >= 2 and 0 <= now-joints[-1][0] < timeout('modbus_io'),
            'Missing or stale joint feedback')
    stamps = [r[1] for r in joints]
    require(prior < stamps[0] and all(a < b for a, b in zip(stamps, stamps[1:])),
            'Joint clock stopped or restarted')
    q = np.asarray([r[2] for r in joints])
    tol = BENCH['joint_tolerance_rad']
    require(q.shape == (len(joints), len(ARM)) and np.all(np.isfinite(q))
            and np.all(np.abs(q - BENCH['park_rad']) <= tol)
            and np.ptp(q, axis=0).max() <= tol, 'Arm not stationary in startup park')
    return stamps[-1]


def world_epoch(recovered, proc=Path('/proc')):
    """bench.launch.py writes a unique world per launch. A clock reset is insufficient."""
    worlds = []
    for path in proc.glob('[0-9]*/cmdline'):
        try:
            argv = path.read_bytes().split(b'\x00')
        except (PermissionError, FileNotFoundError, ProcessLookupError):
            continue
        if argv and argv[0].split(b'/')[-1] == b'gzserver':
            worlds.extend(Path(a.decode()) for a in argv if a.endswith(b'/bench.world'))
    require(len(worlds) == 1 and worlds[0].parent.name.startswith('bearing-bench-'),
            'Expected a single local bench.launch.py world')
    info = worlds[0].stat()
    require(recovered < info.st_mtime <= time(), 'Restart the empty bench after recovery')
    return worlds[0], info.st_ino, info.st_mtime_ns


def check_bench(node, recovered, *, separate=False):
    from gazebo_msgs.srv import GetModelList
    from pymodbus.client import ModbusTcpClient
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool

    joints, stops = [], []

    def joint(msg):
        sec = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
        joints.append((monotonic(), sec, [msg.position[msg.name.index(k)] for k in ARM]))

    node.create_subscription(JointState, STATES, joint, 10)
    node.create_subscription(Bool, '/cell/emergency_stop', lambda msg: stops.append(msg.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    models = node.create_client(GetModelList, '/get_model_list')
    require(models.wait_for_service(timeout_sec=timeout('inspect_service')), 'Missing Gazebo model list')
    prior = 0.
    client = ModbusTcpClient(host=LOCAL, port=PORT, timeout=timeout('modbus_io'), retries=0)
    try:
        require(client.connect(), 'Missing loopback conveyor')
        for _ in range(2):
            joints.clear()
            deadline = monotonic()+timeout('modbus_io')
            while len(joints) < 3 and monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=BENCH['poll_ms']/1000)
            future = models.call_async(GetModelList.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout('modbus_io'))
            require(future.done() and future.result().success, 'Gazebo read failed')
            response = client.read_holding_registers(address=0, count=2, slave=UNIT)
            require(not response.isError(), 'Modbus read failed')
            if separate:
                require(node.count_publishers('/cell/emergency_stop') == 0,
                        'Unexpected local stop publisher alongside USB controller')
            require(not any(stops) and node.count_publishers(TRAJECTORY) == 0
                    and [p.node_name for p in node.get_publishers_info_by_topic(STATES)]
                    == ['joint_state_broadcaster'], 'Stop or ambiguous arm graph')
            prior = check_fixture(future.result().model_names, response.registers, joints, prior, monotonic())
            require(prior < time()-recovered, 'Expected a fresh simulator clock after recovery')
    finally:
        client.close()


def check_controller(node, run_id):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool, String

    states, stops = [], []
    started = time()
    # Volatile state requires a new 1 Hz heartbeat. E-stop clear is retained.
    node.create_subscription(String, '/cell/state', lambda msg: states.append(json.loads(msg.data)), 10)
    node.create_subscription(Bool, '/cell/emergency_stop', lambda msg: stops.append(msg.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline = monotonic()+timeout('inspect_service')
    while monotonic() < deadline and (not stops or len(states) < 2):
        rclpy.spin_once(node, timeout_sec=BENCH['poll_ms']/1000)
    for topic in ('/cell/state', '/cell/emergency_stop'):
        require([p.node_name for p in node.get_publishers_info_by_topic(topic)]
                == ['bearing_orchestrator'], 'Missing or conflicting controller')
    require(not node.count_publishers('/cell/pick_place/_action/feedback'),
            'Stop the previous action server first')
    check_signals(stops, states, run_id, started, time())


def check_signals(stops, states, run_id, started, now):
    require(stops and all(stop is False for stop in stops) and len(states) >= 2,
            'Stop uncleared or missing controller signals')
    require(all(stamp(a) < stamp(b) for a, b in zip(states, states[1:])), 'Repeated state')
    for state in states:
        check_state(state, run_id, started, now)


def main():
    import rclpy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('events', type=Path)
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--usb-master', action='store_true', help='Read B heartbeat on the USB graph')
    args = parser.parse_args()
    local_only()
    require(CFG['system']['mode'] == 'sim' and CFG['system']['exp_tag'] == 'dev_test',
            'Simulation development profile only')
    path = dev_path(args.events)
    require(path.name == 'events.jsonl', 'Expected central events.jsonl')
    log = path.read_bytes()
    recovered = recovery(log, args.run_id, time(), live=True)
    world = world_epoch(recovered)
    # Never bridge the isolated ROS graphs or instantiate an actuator adapter.
    for controller in (False, True):
        if controller and args.usb_master:
            import os
            from bearing_workcell.hil import usb_environment
            os.environ.update(usb_environment('pc', discover_local=True))
        rclpy.init(args=[])
        node = rclpy.create_node('part_a_recovery_observer', enable_rosout=False)
        try:
            if controller:
                check_controller(node, args.run_id)
            else:
                check_bench(node, recovered, separate=args.usb_master)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    require(world_epoch(recovered) == world, 'Simulator restarted during observation')
    require(path.read_bytes() == log, 'Controller log changed during observation')
    print('Observed idle recovery only. No reset or motion requested.')


if __name__ == '__main__':
    main()
