"""One offline batch tick per case. No ROS initialization, transport, or real devices."""
import argparse
from datetime import datetime, timezone
import importlib.util
import inspect
import json
from pathlib import Path
from queue import Queue
from threading import Event, Thread
from types import SimpleNamespace

from bearing_workcell.evidence import dev_path, dump


# In the stopped cases HANDOVER_LOAD fails only if the controller incorrectly starts a transfer.
STOPPED = {'PAUSE_5': 'PAUSE', 'ESTOP_6': 'ESTOP', 'PAUSE_6': 'PAUSE'}
FAULTS = {'RUN_6': ('HANDOVER_LOAD', 'FAULT_LOAD_ERROR'),
          'HANDOVER_RETURN': ('HANDOVER_RETURN', 'FAULT_RETURN_DOCK_ERROR'),
          'RETURN_TO_SLOT': ('RETURN_TO_SLOT', 'FAULT_RETURN_HANDOVER_ERROR')}
INTERRUPTED = {'RUN_6': 'HANDOVER_LOCKED', 'HANDOVER_RETURN': 'ON_AMR',
               'RETURN_TO_SLOT': 'RETURNING_LOCKED'}
CASES = (*STOPPED, *FAULTS, 'RETURN_SUCCESS')


def installed_controller():
    # Keep the optional B package out of Part A imports and the package test suite.
    from ament_index_python.packages import get_package_prefix

    script = Path(get_package_prefix('bearing_logistics'))/'lib/bearing_logistics/orchestrator_node.py'
    spec = importlib.util.spec_from_file_location('offline_controller', script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if module.rclpy.ok():
        raise RuntimeError('Run the offline probe in a fresh Python process')
    source = Path(__file__).resolve().parents[2]/'bearing_logistics'
    for path in (script, *(Path(inspect.getsourcefile(cls)) for cls in
                           (module.CycleOrchestrator, module.BatchTransferFSM, module.SlotManager))):
        original = source/('scripts' if path == script else 'bearing_logistics_py')/path.name
        if original.read_bytes() != path.read_bytes():
            raise RuntimeError(f'Rebuild bearing_logistics before testing {path.name}')
    return module


class Probe:
    """In-memory observer and fake gateway for the real controller methods."""
    mode = 'mock'
    last_retries_used = 0

    def __init__(self, module, failure):
        self.module = module
        self.failure = failure
        self.calls = []
        self.events = []
        self.batches = []
        self.signals = Queue()

    def verify_ntp_clock(self):
        return datetime.now(timezone.utc)

    def log_cycle(self, **entry):
        pass

    def log_batch(self, **entry):
        self.batches.append(entry)

    def log_event(self, **entry):
        event = entry['event']
        self.events.append(event)
        if event.startswith('FAULT_'):
            self.signals.put('fault')

    def precision_dock(self, station_id):
        self.calls.append(station_id)
        if station_id == self.failure:
            return self.module.DockResult(False, 15., 4., 3, 500, 'DOCK_TOL_EXCEED')
        return self.module.DockResult(True, 1., .1, 0, 200)

    def handover_tray(self, command, target_slot):
        self.calls.append(command)
        failed = command == self.failure
        return self.module.HandoverResult(not failed, 200, 'COM_TIMEOUT' if failed else 'NONE')

    def navigate_to(self, waypoint_name):
        self.calls.append(waypoint_name)
        return self.module.NavResult(True, 300)


def passed(row):
    case, events, calls = row['case'], row['events'], row['fake_gateway']
    expected = int(case == 'RETURN_SUCCESS')
    if (row['batches_done'] != expected or row['completed_batch_rows'] != expected
            or events.count('BATCH_COMPLETE') != expected
            or any(n != expected for n in row['published_batch_counts'])):
        return False
    if case in STOPPED:
        return (not calls and 'SLOT_CLAIMED_FULL' not in events
                and row['slot_before'] == row['slot_after'])
    if case in FAULTS:
        target, fault = FAULTS[case]
        return (calls[-1:] == [target] and fault in events and 'BATCH_ABORT' in events
                and 'GLOBAL_ESTOP' in events
                and events.index(fault) < events.index('BATCH_ABORT') < events.index('GLOBAL_ESTOP')
                and row['slot_after'] == dict(row['slot_before'], fsm=INTERRUPTED[case]))
    return (case == 'RETURN_SUCCESS' and calls[-1:] == ['RETURN_TO_SLOT']
            and row['slot_after']['fsm'] == 'READY_EMPTY' and row['slot_after']['count'] == 0
            and 1 in row['published_batch_counts'] and 'GLOBAL_ESTOP' not in events)


def run_case(module, case):
    config = module.load_config()
    capacity = config['system']['tray_capacity']
    if capacity != 6:
        raise ValueError('Expected the six-pocket team fixture')
    failure = 'HANDOVER_LOAD' if case in STOPPED else FAULTS.get(case, (None,))[0]
    probe = Probe(module, failure)
    slots = module.SlotManager(tray_capacity=capacity)
    corridor = module.CorridorMutex()
    cycle = module.CycleOrchestrator(config, probe, slots, corridor, module.MockConveyorClient(step_delay_ms=0),
                                     module.MockWorkcellAdapter(), module.WorkOrder(run_id='dev_test_'+case))
    batch = module.BatchTransferFSM(slots, corridor, probe, probe, dropoff_dwell_ms=0)
    node = SimpleNamespace(_orchestrator=cycle, _batch_fsm=batch, _batch_gateway=probe,
                           _stop_event=Event(), _batches_done=0)
    controller = module.OrchestratorNode
    published = []

    def publish(snapshot):
        published.append(controller._merge_snapshot(node, snapshot)['counters']['batches_done'])

    def command(name):
        request = SimpleNamespace(command=name, target_fsm='ALL', operator_note='offline dev_test')
        if not controller._handle_operator_cmd(node, request, SimpleNamespace()).accepted:
            raise RuntimeError(f'{case}: {name} rejected')

    node._publish_state = publish
    command('START')
    for i in range(5 if case == 'PAUSE_5' else capacity):
        if cycle.run_one_cycle() != ('TRAY_FULL:SLOT_A' if i+1 == capacity else 'CYCLE_OK'):
            raise RuntimeError(f'{case}: could not prepare SLOT_A')
    if case in STOPPED:
        command(STOPPED[case])
    before = slots.snapshot()['SLOT_A']
    start = len(probe.events)

    def tick():
        # Replace only the private import's loop predicate, never rclpy itself.
        ticks = iter((True, False))
        ros = module.rclpy
        module.rclpy = SimpleNamespace(ok=lambda: next(ticks))
        try:
            controller._batch_loop(node)
        except Exception as exc:
            probe.signals.put(exc)
        else:
            probe.signals.put('done')
        finally:
            module.rclpy = ros

    worker = Thread(target=tick, daemon=True)
    worker.start()
    limit = config['timeouts_ms']['operator_cmd_service']/1000
    signal = probe.signals.get(timeout=limit)
    if signal == 'fault':
        command('ESTOP')
        signal = probe.signals.get(timeout=limit)
    worker.join(limit)
    if isinstance(signal, Exception):
        raise signal
    if signal != 'done' or worker.is_alive():
        raise RuntimeError(f'{case}: batch loop did not finish')
    row = dict(case=case, slot_before=before, slot_after=slots.snapshot()['SLOT_A'],
               events=probe.events[start:], fake_gateway=probe.calls, batches_done=node._batches_done,
               published_batch_counts=published, completed_batch_rows=len(probe.batches))
    return dict(row, passed=passed(row))


def main(folder):
    module = installed_controller()
    dev_path(folder).mkdir()
    rows = [run_case(module, case) for case in CASES]
    dump(folder/'checks.json', rows, exclusive=True)
    for row in rows:
        print(json.dumps(row))
    return int(not all(row['passed'] for row in rows))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    raise SystemExit(main(parser.parse_args().folder))
