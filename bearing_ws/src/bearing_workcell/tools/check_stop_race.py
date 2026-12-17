"""Probe delayed replies in an installed controller. In-process mocks only, no ROS or I/O."""
from pathlib import Path
import argparse
import csv
import json

from bearing_logistics_py.config_loader import load_config
from bearing_logistics_py.cycle_fsm import CycleOrchestrator, MockWorkcellAdapter, WorkOrder
from bearing_logistics_py.edge_logger import EdgeLogger
from bearing_logistics_py.modbus_client import MockConveyorClient
from bearing_logistics_py.slot_mutex import CorridorMutex, SlotManager

from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.settings import CFG


def delayed_reply(folder, stage, verdict, *, last=False, clear=False):
    alerts = []

    class Delayed(MockWorkcellAdapter):
        def inspect(self, timeout_ms):
            reply = super().inspect(timeout_ms)
            if armed:
                reply.verdict = verdict
            if armed and stage == 'inspect':
                stop()
            return reply

        def pick_place(self, *args, **kwargs):
            reply = super().pick_place(*args, **kwargs)
            if armed and stage == 'pick':
                stop()
            return reply

    def stop():
        master.handle_operator_cmd('ESTOP')
        if not master.estop_latched or master.cell_state != 'ERROR' or alerts != [True]:
            raise RuntimeError('Emergency stop did not latch')
        if clear:
            master.handle_operator_cmd('CLEAR_ESTOP')

    key = stage+'_'+verdict+('_last' if last else '')+('_clear' if clear else '')
    folder = dev_path(folder/key)
    folder.mkdir()
    workcell = Delayed()
    order = WorkOrder(run_id='dev_test_'+key, tray_capacity=CFG['system']['tray_capacity'])
    logger = EdgeLogger(log_dir=folder, run_id=order.run_id, mode='mock')
    master = CycleOrchestrator(config=load_config(), logger=logger, work_order=order,
                  slot_manager=SlotManager(tray_capacity=order.tray_capacity),
                  corridor_mutex=CorridorMutex(), conveyor=MockConveyorClient(step_delay_ms=0),
                  workcell=workcell, on_global_estop=alerts.append)
    master.handle_operator_cmd('START')
    armed = False
    if last:
        for _ in range(order.tray_capacity-1):
            if master.run_one_cycle() != 'CYCLE_OK':
                raise RuntimeError('Could not prepare last pocket')
    before = master.state_snapshot()
    prior = len(workcell.pick_place_goals)
    armed = True
    result = master.run_one_cycle()
    snapshot = master.state_snapshot()
    late = len(workcell.pick_place_goals) - prior - int(stage == 'pick')
    events = [json.loads(s)['event'] for s in (folder/'events.jsonl').read_text().splitlines()]
    after_stop = events[events.index('GLOBAL_ESTOP')+1:]
    with (folder/'runs.csv').open(newline='') as stream:
        completed = sum(row['fail_code']=='NONE' for row in csv.DictReader(stream)) - prior
    safe = (alerts == ([True, False] if clear else [True]) and master.estop_latched != clear
            and snapshot['cell_state'] == 'ERROR' and not late and not completed
            and snapshot['counters']==before['counters']
            and all(v['count']==before['slots'][s]['count'] for s,v in snapshot['slots'].items())
            and not any(e.startswith(('PICK_PLACE_START','TRAY_FULL','CYCLE_COMPLETE')) for e in after_stop)
            and snapshot['corridor_locked_by'] is None)
    return dict(stage=stage, verdict=verdict, outcome=result, latched=master.estop_latched,
                last=last, cleared=clear, completed_after_stop=completed, after_stop=after_stop,
                late_goals=late, passed=safe, snapshot=snapshot)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    dev_path(args.folder).mkdir()
    cases = [delayed_reply(args.folder, stage, verdict, last=last, clear=clear)
             for stage in ('inspect', 'pick') for verdict in ('OK','NG')
             for last in (False,True) for clear in (False,True)]
    dump(args.folder/'checks.json',cases,exclusive=True)
    for case in cases:
        print(json.dumps(case))
    raise SystemExit(int(not all(c['passed'] for c in cases)))
