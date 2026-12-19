"""Checks for the optional controller trial. No B packages or devices required."""
from copy import deepcopy
import csv
import json
from pathlib import Path
from queue import Queue
from threading import Event, Thread
from types import SimpleNamespace
from unittest.mock import Mock
from uuid import uuid4

import pytest
import yaml

from bearing_workcell.settings import CFG, timeout


@pytest.fixture(scope='module')
def tools():
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
        import verify_team_hil
        import team_test_operator
        import audit_team_hil
        yield SimpleNamespace(trial=verify_team_hil, operator=team_test_operator, audit=audit_team_hil)


@pytest.mark.parametrize('case', [
    'legacy', 'current', 'sim_workcell_mock', 'sim_nav_bypass', 'gateway_bypass', 'mock_conveyor',
    'host', 'port', 'unit_id', 'running', 'auto_start', 'real', 'wrong_tag',
])
def test_trial_checks_actual_controller_endpoints(tools, case):
    cfg = deepcopy(CFG)
    cfg['network']['conveyor_modbus_host'] = 'localhost'
    if case == 'wrong_tag':
        cfg['system']['exp_tag'] = 'baseline_real'
    params = dict(mode='real' if case == 'real' else 'sim', auto_start=case == 'auto_start')
    gateway = SimpleNamespace(_mode='sim')
    if case != 'legacy':
        params.update(sim_workcell_mock=case == 'sim_workcell_mock', sim_nav_bypass=case == 'sim_nav_bypass')
        gateway._sim_nav_bypass = case == 'gateway_bypass'
    endpoint = {k: cfg['network']['conveyor_modbus_'+k] for k in ('host', 'port', 'unit_id')}
    if case in endpoint:
        endpoint[case] = None
    conveyor = SimpleNamespace(**({} if case == 'mock_conveyor' else endpoint))
    master = SimpleNamespace(
        _cfg=cfg, _batch_gateway=gateway, has_parameter=params.__contains__,
        get_parameter=lambda key: SimpleNamespace(value=params[key]),
        _orchestrator=SimpleNamespace(running=case == 'running', _conveyor=conveyor))
    if case in ('legacy', 'current'):
        tools.operator.require_local_controller(master)
    else:
        with pytest.raises(RuntimeError, match='without bypass'):
            tools.operator.require_local_controller(master)


@pytest.mark.parametrize('topic', ['/cell/state', '/cell/emergency_stop'])
def test_only_expected_controller_publishes_during_trial(tools, topic):
    pub = SimpleNamespace(node_name='bearing_orchestrator', node_namespace='/')
    other = SimpleNamespace(node_name=pub.node_name, node_namespace='/other')
    owners = {}
    node = SimpleNamespace(get_publishers_info_by_topic=lambda name: owners.get(name, []))
    check = tools.operator.check_master_publishers
    check(node, False)
    owners.update({'/cell/state': [pub], '/cell/emergency_stop': [pub]})
    check(node, True)
    with pytest.raises(ValueError):
        check(node, False)
    for invalid in ([], [other], [pub, pub]):
        owners[topic] = invalid
        with pytest.raises(ValueError, match=topic):
            check(node, True)


def test_resume_never_releases_separate_batch_pause(tools):
    target = tools.operator.operator_target
    assert target('PAUSE') == target('RESUME') == 'CYCLE'
    assert target('START') == target('ESTOP') == 'ALL'
    with pytest.raises(KeyError):
        target('CLEAR_ESTOP')


@pytest.mark.parametrize('case', [
    'initial', 'switch', 'partial', 'claimed', 'on_amr', 'returning', 'both_full', 'unpaused',
    'estop', 'locked', 'batch_paused', 'busy', 'old_controller', 'not_parked',
])
def test_only_safe_fixed_tray_orders_reach_service(tools, fixed_graph, case):
    from concurrent.futures import Future
    node, master, _, _ = fixed_graph
    capacity = CFG['system']['tray_capacity']
    empty = dict(fsm='READY_EMPTY', count=0, capacity=capacity)
    full = dict(fsm='FULL_WAIT', count=capacity, capacity=capacity)
    first = {'initial': empty, 'partial': dict(full, fsm='LOADING', count=1),
             'claimed': dict(full, fsm='HANDOVER_LOCKED'), 'on_amr': dict(full, fsm='ON_AMR'),
             'returning': dict(full, fsm='RETURNING_LOCKED')}.get(case, full)
    state = dict(slots=dict(SLOT_A=first, SLOT_B=full if case=='both_full' else empty),
                 cell_state='INSPECT' if case=='busy' else 'IDLE',
                 corridor_locked_by='DOBOT' if case=='locked' else None)
    master._orchestrator = SimpleNamespace(
        state_snapshot=lambda: state, running=case!='initial', paused=case not in ('initial', 'unpaused'),
        estop_latched=case=='estop', batch_paused=case=='batch_paused')
    if case == 'old_controller':
        del master._orchestrator.batch_paused
    master.transport_parked = Event()
    if case != 'not_parked':
        master.transport_parked.set()
    master._batch_worker = SimpleNamespace(is_alive=lambda: True)
    master._stop_event = Event()
    master._batch_fsm = SimpleNamespace(active_slot=None, state=SimpleNamespace(value='WAIT_TRAY'))
    master._batches_done = 0
    sent = []

    def send(request):
        sent.append(request)
        reply = Future()
        reply.set_result('sent')
        return reply

    client = SimpleNamespace(wait_for_service=lambda timeout_sec: True, call_async=send)
    request = tools.operator.SetWorkOrder.Request()
    if case in ('initial', 'switch'):
        assert tools.operator.call(client, request, 'work_order_service', node, master) == 'sent'
        assert sent == [request]
    else:
        with pytest.raises(RuntimeError, match='order boundary|not isolated'):
            tools.operator.call(client, request, 'work_order_service', node, master)
        assert not sent


def test_controller_profile_is_private_and_does_not_change_frozen_values(tools, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    folder = tmp_path/'logs/dev/test'
    folder.mkdir(parents=True)
    original = deepcopy(CFG)
    private = yaml.safe_load(tools.operator.profile(folder).read_text())
    assert private['network']['conveyor_modbus_host'] == 'localhost'
    assert private['system']['log_dir'] == str(folder/'central')
    assert CFG == original
    with pytest.raises(FileExistsError):
        tools.operator.profile(folder)
    with pytest.raises(ValueError):
        tools.operator.profile(tmp_path/'logs/exp/unsafe')
    monkeypatch.setitem(CFG['system'], 'mode', 'real')
    with pytest.raises(ValueError):
        tools.operator.profile(folder)


@pytest.mark.parametrize('bad', ['repeat', 'expired', 'interrupt', 'invalid'])
def test_first_goal_binds_controller_id_then_refuses_stale_execution(tools, bad):
    actions = SimpleNamespace(events=Queue(), ticket=None)
    ticket = uuid4().hex
    msg = dict(event='execute', ticket=ticket, remaining_s=timeout('pick_place_action'))
    actions.events.put(msg)
    assert tools.trial.next_request(actions, [], None, 0) == msg and actions.ticket == ticket
    again = dict(msg, ticket=uuid4().hex)
    again.update({'repeat':dict(ticket=ticket), 'expired':dict(remaining_s=0.),
                  'interrupt':dict(event='interrupt'), 'invalid':dict(ticket='bad')}[bad])
    actions.events.put(again)
    with pytest.raises((RuntimeError, ValueError)):
        tools.trial.next_request(actions, [dict(action=dict(goal_uuid=ticket))], None, 0)
    assert actions.ticket == ticket


@pytest.mark.parametrize('wrong', ['quality', 'pocket', 'order', 'summary', 'position', 'time', 'repeat', 'total'])
def test_wrong_size_routes_to_ng_without_relabeling_the_inspection(tools, wrong):
    from bearing_interfaces.action import PickPlace
    from bearing_workcell.hil_action import part_height
    x,y,z = CFG['workspace_offsets_m']['conveyor_pick_zone']
    goal = PickPlace.Goal(part_type='607ZZ', verdict='NG', target_slot='NG_ZONE', pocket_idx=-1,
                          pick_mode='DETERMINISTIC', pick_x_m=x, pick_y_m=y, pick_z_m=z+part_height('607ZZ'))
    spec = ('608ZZ','SLOT_A',-1,'607ZZ',False)
    def row(event, ms=0, **meta):
        return dict(event=event, run_id='r', fail_code='NONE', meta=meta, step_ms=ms)

    events = [
        row('CONVEYOR_STEP_DONE', 2500, target_slot='SLOT_A', pocket_idx=1),
        row('INSPECT_START'),
        row('INSPECT_DONE', 185, part_type='607ZZ', verdict='OK', glare_pixel_ratio=0.,
            pick_xyz=[goal.pick_x_m, goal.pick_y_m, goal.pick_z_m]),
        row('PICK_PLACE_START', target_slot='NG_ZONE', pocket_idx=-1),
        dict(row('ACTION_MOVE_PLACE'), state='PLACE_NG'), row('CYCLE_COMPLETE', 11000)]
    elapsed, response = tools.trial.inspection(events, 'r', goal, spec)
    assert response['verdict']=='OK' and elapsed==2500
    cycle = dict(response=response, part='607ZZ', slot='NG_ZONE', pocket=-1, feed_ms=elapsed, serial=3,
                 run_id='r', action=dict(step_ms=11000,place_err_mm=.0041))
    logged = dict(record_type='CYCLE', run_id='r', part_type='607ZZ', verdict='NG', fail_code='NONE',
                  place_err_mm='0.004', total_ms='14000')
    tools.audit.compare_cycle(cycle,logged,events)
    if wrong=='quality':
        events[2]['meta']['verdict']='NG'
    elif wrong=='pocket':
        events[3]['meta']['pocket_idx']=0
    elif wrong=='order':
        events[2]['run_id']='unexpected'
    elif wrong=='summary':
        logged['verdict']='OK'
    elif wrong=='position':
        events[2]['meta']['pick_xyz'][0] += .01
    elif wrong=='time':
        events[-1]['step_ms']+=1
    elif wrong=='total':
        logged['total_ms']='13684'  # one millisecond shorter than the three sequential stages
    else:
        events.append(events[-1])
    with pytest.raises(ValueError):
        tools.audit.compare_cycle(cycle,logged,events)


def test_inspection_hold_is_reported_before_transport_timeout(tools, monkeypatch):
    failure = dict(state='ERROR', event='INSPECT_FAILED', fail_code='VIS_GLARE_FAIL')
    monkeypatch.setattr(tools.trial, 'events', lambda _: [failure])
    actions = SimpleNamespace(events=Queue(), ticket=None)
    with pytest.raises(RuntimeError, match='VIS_GLARE_FAIL: INSPECT_FAILED'):
        tools.trial.next_request(actions, [], None, 0)
    assert actions.ticket is None


@pytest.mark.parametrize('fault', ['estop', 'interrupted', 'active', 'queued', 'exited', 'reader'])
def test_missing_or_interrupted_action_cannot_pass_at_the_boundary(tools, fault):
    arm = SimpleNamespace(estop=False, interrupted=False)
    trial = SimpleNamespace(arm=arm, require_retracted=lambda: None)
    actions = SimpleNamespace(active=False, events=Queue(), process=SimpleNamespace(poll=lambda: None),
                              reader=SimpleNamespace(is_alive=lambda: True))
    tools.trial.check_idle_action(trial, actions)
    if fault == 'exited':
        actions.process.poll = lambda: 1
    elif fault == 'reader':
        actions.reader.is_alive = lambda: False
    elif fault == 'queued':
        actions.events.put(dict(event='disconnect'))
    elif fault == 'active':
        actions.active = True
    else:
        setattr(arm, fault, True)
    with pytest.raises(RuntimeError, match='Jetson'):
        tools.trial.check_idle_action(trial, actions)


@pytest.fixture
def cleanup(tools, monkeypatch):
    events, budgets = [], []
    limit = timeout('operator_cmd_service')
    monkeypatch.setattr(tools.operator, 'monotonic', lambda: len(budgets)*limit/4)

    def wait(name, seconds):
        events.append(name)
        budgets.append(seconds)
        return True

    def thread(name):
        return SimpleNamespace(join=lambda timeout: wait(name, timeout), is_alive=lambda: False)

    # Humble yields its live waitable list. Destroying a client removes it
    # immediately, so iterating that list in place skips the next client.
    def client(name):
        action = Mock(spec=tools.operator.ActionClient)

        def destroy():
            events.append(name)
            waitables.remove(action)

        action.destroy.side_effect = destroy
        return action

    other = Mock()
    waitables = [client('pick'), client('handover'), other]
    master = SimpleNamespace(_stop_event=SimpleNamespace(set=lambda: events.append('stop')),
                             _worker=thread('cycle'), _batch_worker=thread('batch'),
                             waitables=iter(waitables), destroy_node=lambda: events.append('node'))
    pool = SimpleNamespace(shutdown=lambda *, timeout_sec: wait('executor', timeout_sec))
    return SimpleNamespace(master=master, pool=pool, spin=thread('spin'), events=events,
                           budgets=budgets, waitables=waitables, other=other)


def test_controller_drains_threads_before_action_clients_and_node(tools, cleanup):
    tools.operator.close_controller(cleanup.master, cleanup.pool, cleanup.spin)
    assert cleanup.events == ['stop', 'cycle', 'batch', 'executor', 'spin', 'pick', 'handover', 'node']
    assert cleanup.budgets == pytest.approx([timeout('operator_cmd_service')*f for f in (1., .75, .5, .25)])
    assert cleanup.waitables == [cleanup.other]
    cleanup.other.destroy.assert_not_called()


@pytest.mark.parametrize('created', [True, False])
def test_controller_cleanup_before_spin_starts(tools, cleanup, created):
    tools.operator.close_controller(cleanup.master if created else None, cleanup.pool, None)
    assert cleanup.events == (['stop', 'cycle', 'batch', 'executor', 'pick', 'handover', 'node']
                              if created else ['executor'])


@pytest.mark.parametrize('stuck', ['cycle', 'batch', 'executor', 'spin'])
def test_controller_timeout_keeps_live_handles_intact(tools, cleanup, stuck):
    if stuck == 'executor':
        cleanup.pool.shutdown = lambda *, timeout_sec: False
    else:
        threads = dict(cycle=cleanup.master._worker, batch=cleanup.master._batch_worker, spin=cleanup.spin)
        threads[stuck].is_alive = lambda: True
    with pytest.raises(TimeoutError, match='COM_TIMEOUT'):
        tools.operator.close_controller(cleanup.master, cleanup.pool, cleanup.spin)
    assert 'node' not in cleanup.events
    for handle in cleanup.waitables:
        handle.destroy.assert_not_called()
    assert len(cleanup.waitables) == 3


def test_fixed_trays_only_park_automatic_worker(tools):
    class Controller:
        def __init__(self):
            self._batch_fsm = SimpleNamespace(state=SimpleNamespace(value='WAIT_TRAY'), active_slot=None)
            self._batches_done = 0
            self._stop_event = Event()
            self._batch_worker = Thread(target=self._batch_loop, daemon=True)
            self._batch_worker.start()

        def _batch_loop(self):
            self._batches_done += 1

        def _cycle_loop(self):
            pass

    master = tools.operator.fixed_tray_class(Controller)()
    try:
        assert master.transport_parked.wait(1)
        assert type(master)._cycle_loop is Controller._cycle_loop
        tools.operator.require_parked(master)
        master._batch_fsm.active_slot = 'SLOT_A'
        with pytest.raises(RuntimeError):
            tools.operator.require_parked(master)
    finally:
        master._stop_event.set()
        master._batch_worker.join(1)
    assert not master._batch_worker.is_alive() and master._batches_done == 0
    with pytest.raises(RuntimeError):
        tools.operator.fixed_tray_class(object)


@pytest.mark.parametrize('action', ['/amr/precision_dock', '/cell/handover_tray', '/navigate_to_pose'])
def test_refuse_transport_server_before_start(tools, action):
    graph = SimpleNamespace(get_node_names_and_namespaces=lambda: [('server', '/')],
                            get_service_names_and_types_by_node=lambda *_: [(action+'/_action/send_goal', [])])
    with pytest.raises(RuntimeError, match='logistics'):
        tools.operator.check_graph(graph)


@pytest.fixture
def fixed_graph(tools):
    arm = (tools.operator.SERVER, '/')
    vision = ('jetson_sim_vision', '/')
    master = ('bearing_orchestrator', '/')
    services = {vision: ['/cell/inspect'], arm: [tools.operator.ENDPOINT+'/_action/'+s
                                                for s in ('send_goal', 'get_result', 'cancel_goal')]}
    pubs = {tools.operator.ENDPOINT+'/_action/feedback': [arm]}
    node = SimpleNamespace(
        get_node_names_and_namespaces=lambda: list(services),
        get_service_names_and_types_by_node=lambda *key: [(t, []) for t in services[key]],
        get_publishers_info_by_topic=lambda t: [SimpleNamespace(node_name=n, node_namespace=ns)
                                               for n, ns in pubs.get(t, [])])
    assert tools.operator.check_graph(node)
    services[master] = ['/mes/set_work_order', '/cell/operator_cmd']
    pubs.update({'/cell/state': [master], '/cell/emergency_stop': [master]})
    controller = SimpleNamespace(get_name=lambda: master[0], get_namespace=lambda: master[1])
    with pytest.raises(RuntimeError, match='controller'):
        tools.operator.check_graph(node)
    assert tools.operator.check_graph(node, controller)
    return node, controller, services, pubs


@pytest.mark.parametrize('op', ['order', 'START', 'RESUME', 'PAUSE', 'ESTOP'])
def test_controller_appearing_during_discovery_blocks_dispatch_except_estop(tools, fixed_graph, op):
    from concurrent.futures import Future
    node, master, services, _ = fixed_graph
    sent = []

    def discover(timeout_sec):
        services[('bearing_orchestrator', '/other')] = ['/cell/operator_cmd']
        return True

    def send(request):
        sent.append(request)
        future = Future()
        future.set_result('sent')
        return future

    client = SimpleNamespace(wait_for_service=discover, call_async=send)
    request = SimpleNamespace() if op == 'order' else SimpleNamespace(command=op)
    limit = 'work_order_service' if op == 'order' else 'operator_cmd_service'
    if op == 'ESTOP':
        assert tools.operator.call(client, request, limit, node, master) == 'sent'
        assert sent == [request]
    else:
        with pytest.raises(RuntimeError, match='controller'):
            tools.operator.call(client, request, limit, node, master)
        assert not sent


@pytest.mark.parametrize('conflict', [
    '/cell/inspect', '/cell/pick_place/_action/get_result', '/cell/pick_place/_action/cancel_goal',
    '/cell/pick_place/_action/feedback', '/cell/state', '/cell/emergency_stop',
    '/mes/set_work_order', '/cell/handover_tray/_action/send_goal',
])
def test_conflict_after_startup_is_rejected(tools, fixed_graph, conflict):
    node, master, services, pubs = fixed_graph
    if conflict in pubs:
        pubs[conflict].append(pubs[conflict][0])  # Even if both ROS nodes have the same name.
    else:
        services[('late_server', '/')] = [conflict]
    with pytest.raises(RuntimeError):
        tools.operator.check_graph(node, master)


def test_disconnected_action_server_cannot_pass(tools, fixed_graph):
    node, master, services, _ = fixed_graph
    del services[(tools.operator.SERVER, '/')]
    assert not tools.operator.check_graph(node, master)


@pytest.fixture
def line(tools, tmp_path):
    folder = tmp_path/'central'
    folder.mkdir()
    capacity = CFG['system']['tray_capacity']
    cycles, events, retained = [], [], {}
    note = 'dev_test Gazebo'

    def emit(name, state='IDLE', ms=0, code='NONE', **meta):
        events.append(dict(common, event=name, state=state, step_ms=ms, fail_code=code, meta=meta))

    with (folder/'runs.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=tools.audit.COLUMNS)
        writer.writeheader()
        for batch in range(2):
            run = str(batch)
            common = dict(run_id=run, timestamp='2026-12-15T01:00:00+09:00', mode='sim',
                          exp_tag='dev_test', jig_ver=CFG['system']['jig_ver'])
            for target, slot, pocket, part, marked in tools.trial.order_inputs(batch, interleaved_ng=True):
                i = len(cycles)
                if not i or cycles[-1]['batch'] != batch:
                    emit('WORK_ORDER_APPLIED', target_part_type=target, tray_capacity=capacity)
                emit('OPERATOR_RESUME' if i else 'OPERATOR_START', target_fsm='CYCLE' if i else 'ALL', note=note)
                verdict = 'NG' if pocket < 0 else 'OK'
                if pocket < 0:
                    slot = 'NG_ZONE'
                else:
                    retained[f'ut_{part}_{i}'] = 0.
                vision = dict(part_type=part, verdict='NG' if marked else 'OK', glare_pixel_ratio=0.)
                emit('CONVEYOR_STEP_DONE', ms=10)
                emit('INSPECT_START', 'INSPECT')
                emit('INSPECT_DONE', 'INSPECT', 2, pick_xyz=[0., 0., 0.], **vision)
                emit('PICK_PLACE_START', 'PICK', target_slot=slot, pocket_idx=pocket)
                if (batch, pocket) != (1, capacity-1):
                    emit('OPERATOR_PAUSE', 'PICK', target_fsm='CYCLE', note=note)
                emit('ACTION_MOVE_PLACE', 'PLACE_'+verdict)
                if pocket == capacity-1:
                    emit('TRAY_FULL', 'TRAY_FULL_EVENT', 20, count=capacity, slot=slot)
                    emit('CYCLE_COMPLETE_SWITCH_SLOT')
                else:
                    emit('CYCLE_COMPLETE', ms=20)
                cycles.append(dict(serial=i, batch=batch, run_id=run, target=target, slot=slot, pocket=pocket,
                                   part=part, feed_ms=10, action=dict(step_ms=20, place_err_mm=0.),
                                   response=dict(vision, step_ms=2, pick_x_m=0., pick_y_m=0., pick_z_m=0.)))
                writer.writerow(dict(common, record_type='CYCLE', part_type=part, verdict=verdict, total_ms=34,
                                     recovery_ms=0, handover_wait_ms=0, place_err_mm='0.000', fail_code='NONE'))
    emit('WAIT_SLOT_ENTER', 'WAIT_AVAILABLE_SLOT')
    emit('OPERATOR_PAUSE', 'WAIT_AVAILABLE_SLOT', target_fsm='CYCLE', note=note)
    emit('BATCH_ABORT', 'WAIT_TRAY', code='COM_TIMEOUT', slot=None, reason='NODE_SHUTDOWN')
    slots = {name: dict(fsm='FULL_WAIT', count=capacity, capacity=capacity) for name in ('SLOT_A', 'SLOT_B')}
    state = dict(common, slots=slots, cell_state='WAIT_AVAILABLE_SLOT', amr_state='WAIT_TRAY',
                 corridor_locked_by=None, fail_event_seq=0, last_fail_code='NONE',
                 counters=dict(ok_total=12, ng_total=6, batches_done=0,
                               by_part_type={'606ZZ': 6, '607ZZ': 1, '608ZZ': 11, 'DUMMY_608': 0}))
    data = dict(team_controller=True, controller_scope=tools.operator.SCOPE, controller_snapshot=state,
                resume_target='CYCLE',
                cycles=cycles, final_retention_mm=retained)

    def audit(*, live=False):
        (folder/'events.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in events))
        return tools.audit.central(tmp_path, data, live=live)

    return events, data, audit


def test_live_and_shutdown_are_separate_checks(line):
    events, data, audit = line
    assert audit()['shutdown_observed']
    with pytest.raises(ValueError):
        audit(live=True)
    events.pop()
    assert not audit(live=True)['shutdown_observed']
    with pytest.raises(ValueError):
        audit()
    del data['controller_scope'], data['controller_snapshot'], data['resume_target']
    for e in events:
        if e['event'] == 'OPERATOR_RESUME':
            e['meta']['target_fsm'] = 'ALL'
    assert audit()['controller_scope'] == 'legacy'


@pytest.mark.parametrize('event', ['CYCLE_COMPLETE', 'TRAY_FULL'])
def test_current_controller_cannot_drop_a_single_completion_payload(line, event):
    events, data, audit = line
    ends = [e for e in events if e['event'] in ('CYCLE_COMPLETE', 'TRAY_FULL')]
    for end, cycle in zip(ends, data['cycles'], strict=True):
        end['meta'].update(target_slot=cycle['slot'], pocket_idx=cycle['pocket'],
                           place_err_mm=cycle['action']['place_err_mm'])
    assert audit()['controller_cycles'] == 18
    meta = next(e['meta'] for e in ends if e['event'] == event)
    for key in ('target_slot', 'pocket_idx', 'place_err_mm'):
        del meta[key]
    with pytest.raises(ValueError, match='completion metadata'):
        audit()


def test_legacy_resume_all_is_replay_only_and_cannot_mix_with_cycle(line):
    events, data, audit = line
    resumes = [e for e in events if e['event'] == 'OPERATOR_RESUME']
    assert len(resumes) == 17
    resumes[0]['meta']['target_fsm'] = 'ALL'
    with pytest.raises(ValueError):
        audit()
    for e in resumes:
        e['meta']['target_fsm'] = 'ALL'
    data['resume_target'] = 'ALL'
    with pytest.raises(ValueError):
        audit()
    del data['resume_target']
    assert audit()['shutdown_observed']
    events.pop()
    with pytest.raises(ValueError, match='Missing live'):
        audit(live=True)


@pytest.mark.parametrize('bad', ['duplicate', 'fault', 'active', 'order', 'pause', 'extra', 'profile',
                                 'missing', 'time', 'slot', 'counter', 'types', 'lock', 'scope'])
def test_false_completion_rejected(line, bad):
    events, data, audit = line
    state = data['controller_snapshot']
    if bad == 'duplicate':
        events.append(events[-1])
    elif bad == 'fault':
        events[-1]['meta']['reason'] = 'OPERATOR_ESTOP'
    elif bad == 'active':
        events[-1]['meta']['slot'] = 'SLOT_A'
    elif bad == 'order':
        events[-1]['run_id'] = 'wrong'
    elif bad == 'pause':
        events[6]['meta']['target_fsm'] = 'ALL'
    elif bad == 'extra':
        events.insert(7, events[6])
    elif bad == 'profile':
        events[-1]['exp_tag'] = 'baseline_sim'
    elif bad == 'missing':
        events.pop(-2)
    elif bad == 'time':
        events[-1]['timestamp'] = '2026-12-15T00:59:59+09:00'
    elif bad == 'slot':
        state['slots']['SLOT_A']['fsm'] = 'HANDOVER_LOCKED'
    elif bad == 'counter':
        state['counters']['batches_done'] = 1
    elif bad == 'types':
        state['counters']['by_part_type'].update({'608ZZ': 10, '607ZZ': 2})
    elif bad == 'lock':
        state['corridor_locked_by'] = 'DOBOT'
    else:
        data['controller_scope'] = 'all'
    with pytest.raises(ValueError):
        audit()
