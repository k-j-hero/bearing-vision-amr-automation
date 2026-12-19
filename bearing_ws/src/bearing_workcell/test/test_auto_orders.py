"""Synthetic input to the offline transport audit. No running ROS graph."""
import csv
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from bearing_workcell.settings import BENCH, CFG


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import audit_auto_orders
    return audit_auto_orders


def example(tool, folder, fault=None):
    capacity = CFG['system']['tray_capacity']
    empty = dict(fsm='READY_EMPTY', count=0, capacity=capacity)
    state = dict(run_id='next', mode='sim', exp_tag='dev_test', fail_event_seq=0,
                 batch_active=False, interrupted_slots=[], running=True, paused=True,
                 batch_paused=False, estop_latched=False,
                 amr_dock=dict(dock_pos_err_mm=2.0004, dock_yaw_err_deg=.2, retries_used=0),
                 counters=dict(batches_done=2, ok_total=2*capacity, ng_total=0, by_part_type={
                     '608ZZ': 2*capacity, '607ZZ': 0, '606ZZ': 0, 'DUMMY_608': 0}), cell_state='IDLE',
                 amr_state='WAIT_TRAY', last_fail_code='NONE', corridor_locked_by=None,
                 slots=dict(SLOT_A=empty, SLOT_B=empty))
    cycle = SimpleNamespace(running=True, paused=True, batch_paused=False, estop_latched=False,
                            state_snapshot=lambda: state)
    master = SimpleNamespace(_orchestrator=cycle, _merge_snapshot=lambda row: row,
                             _batch_fsm=SimpleNamespace(active_slot=None))
    common = dict(mode='sim', exp_tag='dev_test', fail_code='NONE', jig_ver=CFG['system']['jig_ver'])
    rows, events = [], []

    def event(name, run, **meta):
        state = dict(INSPECT_DONE='INSPECT', PICK_PLACE_START='PICK', TRAY_FULL='TRAY_FULL_EVENT')
        events.append(dict.fromkeys(tool.KEYS, '') | common |
                      dict(run_id=run, event=name, state=tool.TRANSFER.get(name, state.get(name, 'IDLE')),
                           meta=meta, step_ms=0))
        if name in ('DOCKED_FOR_LOAD', 'RETURN_DOCKED_READY'):
            events[-1]['step_ms'] = CFG['docking']['settle_ms']
        if name == 'DOCKED_FOR_LOAD':
            meta.update(dock_pos_err_mm=1., dock_yaw_err_deg=.1)
        if name == 'MOVING_TO_DROPOFF':
            meta['dropoff_mode'] = 'timer'

    def success(kind, run):
        rows.append(dict(common, run_id=run, record_type=kind, verdict='OK', part_type='608ZZ', total_ms=25))
        if kind == 'BATCH':
            rows[-1].update(dock_pos_err_mm='2.000', dock_yaw_err_deg='0.200')
        else:
            rows[-1]['place_err_mm'] = '0.000'

    for run in ('first', 'next'):
        event('WORK_ORDER_APPLIED', run, target_part_type='608ZZ', tray_capacity=capacity)
        for idx in range(capacity):
            event('INSPECT_DONE', run, part_type='608ZZ', verdict='OK')
            event('PICK_PLACE_START', run, target_slot='SLOT_A', pocket_idx=idx)
            if idx < capacity-1:
                event('CYCLE_COMPLETE', run)
            success('CYCLE', run)
            if fault == 'partial' and idx == 0 and run == 'first':
                event('WORK_ORDER_APPLIED', 'other', target_part_type='607ZZ', tray_capacity=capacity)
                event('PICK_PLACE_START', 'other', target_slot='SLOT_A', pocket_idx=1)
        event('SLOT_CLAIMED_FULL', run, slot='SLOT_A')
        event('TRAY_FULL', run, slot='SLOT_A', count=capacity)
        event('CYCLE_COMPLETE_SWITCH_SLOT', run)
        for phase in ('DOCKED_FOR_LOAD', 'TRAY_LOADED_ON_AMR', 'MOVING_TO_DROPOFF', 'RETURN_DOCKED_READY'):
            event(phase, run, slot='SLOT_A')
        if fault == 'stop':
            event('GLOBAL_ESTOP', run)
            event('ESTOP_CLEARED', run)
        event('BATCH_COMPLETE', 'next' if fault == 'early_id' else run, slot='SLOT_A', total_ms=25)
        success('BATCH', 'next' if fault == 'row' else run)
    if fault == 'part':
        rows[0]['part_type'] = '607ZZ'
    with (folder/'runs.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=tool.COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    (folder/'events.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in events))
    return master, state


def test_empty_return_before_new_order_with_same_type(tool, tmp_path):
    master, _ = example(tool, tmp_path)
    report = tool.require_order_boundary(master, tmp_path)
    assert report == dict(orders=2, batches=2, loaded=2*CFG['system']['tray_capacity'])


@pytest.mark.parametrize('bad', ['none', 'partial', 'missing', 'wrong_slot', 'wrong_err', 'bool_err',
                                 'wrong_state', 'bool_pos', 'bool_yaw', 'missing_pos'])
def test_live_order_boundary_checks_complete_controller_evidence(tool, tmp_path, bad):
    master, _ = example(tool, tmp_path)
    path = tmp_path/'events.jsonl'
    events = [json.loads(line) for line in path.read_text().splitlines()]
    ends = [e for e in events if e['event'] in ('CYCLE_COMPLETE', 'TRAY_FULL')]
    goals = [e['meta'] for e in events if e['event'] == 'PICK_PLACE_START']
    for end, goal in zip(ends, goals, strict=True):
        end['meta'].update(goal, place_err_mm=0.)
    meta = ends[0]['meta']
    dock = next(e['meta'] for e in events if e['event'] == 'DOCKED_FOR_LOAD')
    if bad == 'partial':
        del meta['pocket_idx']
    elif bad == 'missing':
        meta.clear()
    elif bad == 'wrong_slot':
        meta['target_slot'] = 'SLOT_B'
    elif bad == 'wrong_err':
        meta['place_err_mm'] = 1.
    elif bad == 'bool_err':
        meta['place_err_mm'] = False
    elif bad == 'wrong_state':
        ends[0]['state'] = 'ERROR'
    elif bad == 'bool_pos':
        dock['dock_pos_err_mm'] = True
    elif bad == 'bool_yaw':
        dock['dock_yaw_err_deg'] = False
    elif bad == 'missing_pos':
        del dock['dock_pos_err_mm']
    path.write_text(''.join(json.dumps(e)+'\n' for e in events))
    if bad == 'none':
        assert tool.require_order_boundary(master, tmp_path)['batches'] == 2
    else:
        with pytest.raises(ValueError):
            tool.require_order_boundary(master, tmp_path)


@pytest.mark.parametrize('fault', ['partial', 'early_id', 'row', 'part', 'stop', 'count', 'stale'])
def test_order_or_return_mismatch(tool, tmp_path, fault):
    master, state = example(tool, tmp_path, fault)
    if fault == 'count':
        state['counters']['batches_done'] = 1
    if fault == 'stale':
        state['run_id'] = 'first'
    with pytest.raises(ValueError):
        tool.require_order_boundary(master, tmp_path)


@pytest.mark.parametrize('case', ['LOADING', 'FULL_WAIT', 'HANDOVER_LOCKED', 'ON_AMR',
                                  'RETURNING_LOCKED', 'busy', 'stop', 'paused_batch', 'parked'])
def test_b_state_blocks_new_order_before_reading_log(tool, tmp_path, case):
    master, state = example(tool, tmp_path)
    if case == 'busy':
        master._orchestrator.paused = False
    elif case == 'stop':
        master._orchestrator.estop_latched = True
    elif case == 'paused_batch':
        master._orchestrator.batch_paused = True
    elif case == 'parked':
        master.transport_parked = object()
    else:
        state['slots']['SLOT_B'] = dict(state['slots']['SLOT_B'], fsm=case)
    with pytest.raises(ValueError, match='paused CYCLE'):
        tool.require_order_boundary(master, tmp_path/'no-log-access')


@pytest.mark.parametrize('case', [
    'startup', 'returned', 'partial', 'same_id', 'stale_logs', 'live_transfer', 'interrupted',
    'different_controller', 'wrong_profile', 'changed_during_audit', 'duplicate_provider',
    'pending_return', 'interrupted_slot', 'stale_dock', 'invalid_retries', 'late_resume',
])
def test_only_clean_trial_can_send_an_order(tool, tmp_path, monkeypatch, case):
    from concurrent.futures import Future
    from unittest.mock import Mock
    from bearing_interfaces.srv import SetWorkOrder
    from auto_test_operator import send_order
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(CFG['network']['ros_domain_id']))
    folder = tmp_path/'logs/dev/isolated'
    folder.mkdir(parents=True)
    master, state = example(tool, folder)
    master._cfg = {'network': {'conveyor_modbus_host': 'localhost'}}
    master._edge_logger = SimpleNamespace(log_dir=tmp_path if case=='different_controller' else folder)
    master.get_name = lambda: 'test_controller'
    master.get_namespace = lambda: '/'
    owners = [('test_controller', '/')]
    if case == 'duplicate_provider':
        owners.append(('other', '/'))
    master.get_node_names_and_namespaces = lambda: owners
    client = Mock(srv_name='/mes/set_work_order')
    master.get_service_names_and_types_by_node = lambda *args: [(client.srv_name, [])]
    initial = case in ('startup', 'stale_logs')
    if initial:
        master._orchestrator.running = master._orchestrator.paused = False
        state['counters'].update(ok_total=0, batches_done=0)
        state['counters']['by_part_type']['608ZZ'] = 0
        if case == 'startup':
            (folder/'events.jsonl').unlink()
            (folder/'runs.csv').write_text(','.join(tool.COLUMNS)+'\n')
    if case == 'live_transfer':
        master._batch_fsm.active_slot = 'SLOT_A'
    if case == 'partial':
        state['slots']['SLOT_A'] = dict(state['slots']['SLOT_A'], count=1, fsm='LOADING')
    if case == 'interrupted':
        state['fail_event_seq'] = 1
    if case == 'pending_return':
        state['batch_active'] = True
    if case == 'interrupted_slot':
        state['interrupted_slots'] = [dict(slot='SLOT_A', fsm='ON_AMR')]
    if case == 'stale_dock':
        state['amr_dock']['dock_pos_err_mm'] = 3.
    if case == 'invalid_retries':
        state['amr_dock']['retries_used'] = CFG['docking']['dock_max_retries']+1
    if case == 'late_resume':
        master._orchestrator.state_snapshot = Mock(side_effect=[state, dict(state, batch_active=True)])
    if case == 'changed_during_audit':
        master._orchestrator.state_snapshot = Mock(side_effect=[state, dict(state, run_id='other')])
    request = SetWorkOrder.Request(run_id='first' if case=='same_id' else 'new', target_part_type='608ZZ',
                                   exp_tag='dev_test', tray_capacity=CFG['system']['tray_capacity'],
                                   jig_ver=CFG['system']['jig_ver'])
    if case == 'wrong_profile':
        request.exp_tag = 'baseline_sim'
    done = Future()
    done.set_result(SetWorkOrder.Response(accepted=True))
    client.call_async.return_value = done
    if case in ('startup', 'returned'):
        assert send_order(master, folder, client, request, initial=initial).accepted
        client.call_async.assert_called_once_with(request)
    else:
        with pytest.raises(ValueError):
            send_order(master, folder, client, request, initial=initial)
        client.call_async.assert_not_called()


@pytest.mark.parametrize('overlap_transfers', [False, True])
def test_same_order_overlaps_slot_a_transfer_and_slot_b_loading(tool, tmp_path, overlap_transfers):
    master, state = example(tool, tmp_path)
    path = tmp_path/'events.jsonl'
    events = [json.loads(line) for line in path.read_text().splitlines()]
    later = next(i for i, e in enumerate(events) if e['run_id'] == 'next')
    second = events[later+1:]
    for e in second:
        e['run_id'] = 'first'
        for k in ('slot', 'target_slot'):
            if k in e['meta']:
                e['meta'][k] = 'SLOT_B'
    # Slot A still travels during the first pick in B.
    split = second.index(next(e for e in second if e['event']=='SLOT_CLAIMED_FULL'))+1 if overlap_transfers else 3
    events = events[:later-2]+second[:split]+events[later-2:later]+second[split:]
    path.write_text(''.join(json.dumps(e)+'\n' for e in events))
    rows = tmp_path/'runs.csv'
    rows.write_text(rows.read_text().replace('next,', 'first,'))
    state['run_id'] = 'first'
    if overlap_transfers:
        with pytest.raises(ValueError, match='Overlapping AMR'):
            tool.require_order_boundary(master, tmp_path)
        return
    assert tool.require_order_boundary(master, tmp_path)['batches'] == 2


@pytest.mark.parametrize('problem', [
    'duplicate', 'misrouted', 'missing_pick', 'missing_inspect', 'missing_dock', 'duplicate_return',
    'stop_during_return', 'extra_good', 'stale_counter', 'bad_type_count', 'batch_time', 'action',
    'truncated', 'stale_shipment', 'wrong_state', 'manual', 'resume', 'reset', 'bad_dock',
])
def test_controller_and_observer_disagreements(tool, tmp_path, problem):
    _, state = example(tool, tmp_path)
    path = tmp_path/'events.jsonl'
    events = [json.loads(line) for line in path.read_text().splitlines()]

    def select(name):
        return next(e for e in events if e['event']==name)

    observed = None
    if problem == 'duplicate':
        select('PICK_PLACE_START')['meta']['pocket_idx'] = 1
    elif problem == 'misrouted':
        select('INSPECT_DONE')['meta']['part_type'] = '607ZZ'
    elif problem.startswith('missing_'):
        events.remove(select(dict(missing_pick='PICK_PLACE_START', missing_inspect='INSPECT_DONE',
                                  missing_dock='RETURN_DOCKED_READY')[problem]))
    elif problem == 'duplicate_return':
        events.append(events[-1])
    elif problem == 'stop_during_return':
        events.insert(-1, dict(events[-1], event='GLOBAL_ESTOP'))
    elif problem == 'extra_good':
        state['counters']['ok_total'] += 1
    elif problem == 'stale_counter':
        state['counters']['ng_total'] = 1
    elif problem == 'bad_type_count':
        state['counters']['by_part_type']['606ZZ'] += 1
    elif problem == 'batch_time':
        select('BATCH_COMPLETE')['meta']['total_ms'] += 10
    elif problem == 'action':
        observed = [dict(run_id=e['run_id'], part='608ZZ', target='608ZZ', slot='SLOT_A',
                         pocket=e['meta']['pocket_idx'], action=dict(success=True, fail_code='NONE'))
                    for e in events if e['event']=='PICK_PLACE_START']
        observed[-1]['action']['success'] = False
    elif problem == 'stale_shipment':
        state['slots']['SLOT_B'] = dict(state['slots']['SLOT_B'], fsm='ON_AMR')
    elif problem == 'wrong_state':
        select('RETURN_DOCKED_READY')['state'] = 'LOAD_ERROR'
    elif problem == 'manual':
        select('MOVING_TO_DROPOFF')['meta']['dropoff_mode'] = 'manual'
    elif problem in ('resume', 'reset'):
        events.append(dict(events[-1], event='RESUME_ON_AMR_RETURN' if problem == 'resume' else 'SLOT_MANUAL_RESET'))
    elif problem == 'bad_dock':
        select('DOCKED_FOR_LOAD')['step_ms'] = CFG['docking']['settle_ms']-1
    raw = ''.join(json.dumps(e)+'\n' for e in events)
    path.write_text(raw.rstrip() if problem=='truncated' else raw)
    with pytest.raises(ValueError):
        tool.audit(tmp_path, snapshot=state, cycles=observed)


@pytest.mark.parametrize('change', ['none', 'overhead', 'discarded', 'hash', 'coordinate', 'time', 'verdict',
                                    'missing_nav', 'missing_summary'])
def test_independent_worker_result_vs_inspectpart_wire(tool, tmp_path, change):
    from ctypes import c_float
    from hashlib import sha256
    image = b'camera'
    fields = dict(glare_pixel_ratio=.017, pick_x_m=.19498, pick_y_m=-.00942, pick_z_m=.0669)
    empty = dict(part_type='UNKNOWN', verdict='NONE', fail_code='NONE')
    good = dict(fields, part_type='608ZZ', verdict='OK', fail_code='NONE', step_ms=71)
    for i, result in enumerate((empty, good)):
        folder = tmp_path/str(i)
        folder.mkdir()
        (folder/'source.png').write_bytes(image)
        trace = dict(received_ns=i, result=result, source_file='source.png', model_sha256='checkpoint',
                     sha256=sha256(image).hexdigest(), discarded=change=='discarded' and i==1)
        (folder/'inspection.json').write_text(json.dumps(trace))
    response = good | {k: c_float(v).value for k, v in fields.items()}
    nav = [CFG['amr_waypoints'][k][:2] for k in ('drop_off', 'handover_pre_dock')]*2
    trial = dict(model_sha256='checkpoint', cycles=[dict(response=response)], nav=nav, retention_version=1,
                 controller_scope='automatic_ros_mock_transport',
                 audit=dict(orders=2, loaded=2*CFG['system']['tray_capacity'], batches=2))
    if change == 'none':
        return tool.check_images(tmp_path, trial)
    if change == 'overhead':
        return tool.check_images(tmp_path, dict(trial, inspection_camera='overhead'))
    if change == 'missing_nav':
        nav.pop()
    elif change == 'missing_summary':
        trial.pop('audit')
    elif change == 'hash':
        (folder/'source.png').write_bytes(b'other')
    elif change == 'coordinate':
        response['pick_x_m'] += .001
    elif change == 'time':
        response['step_ms'] += 1
    elif change == 'verdict':
        response['verdict'] = 'NG'
    with pytest.raises(ValueError):
        tool.check_images(tmp_path, trial)


@pytest.mark.parametrize('change', [
    'none', 'confirmed', 'unknown_source', 'empty_frame', 'pick_frame', 'resolution',
    'duplicated_stamp', 'missing_stamp', 'wrong_png_size', 'truncated_png', 'retry_frame',
    'retry_before_empty', 'retry_after_final', 'retry_checksum', 'missing_original', 'unconfirmed',
])
def test_d435i_inspection_provenance(tool, tmp_path, change):
    from hashlib import sha256

    import cv2
    import numpy as np

    width, height = BENCH['belt_camera']['image_px']
    raw = cv2.imencode('.png', np.zeros((height, width, 3), np.uint8))[1].tobytes()
    frame = dict(frame_id='belt_camera_optical_frame', width=width, height=height)
    empty = dict(part_type='UNKNOWN', verdict='NONE', fail_code='NONE')
    good = dict(part_type='608ZZ', verdict='OK', fail_code='NONE',
                glare_pixel_ratio=0., pick_x_m=.25, pick_y_m=0., pick_z_m=.0625)
    trial = dict(inspection_camera='d435i', cycles=[dict(response=good)])
    if change == 'unknown_source':
        trial['inspection_camera'] = 'd4351'
    for i, result in enumerate((empty, good)):
        folder = tmp_path/str(i)
        folder.mkdir()
        camera = dict(frame, stamp_ns=10+20*i)
        image = raw
        if change == ('pick_frame' if i else 'empty_frame'):
            camera['frame_id'] = 'camera_d435i_optical_frame'
        if i:
            if change == 'resolution':
                camera['width'] -= 1
            elif change == 'duplicated_stamp':
                camera['stamp_ns'] = 10
            elif change == 'missing_stamp':
                camera.pop('stamp_ns')
            elif change == 'wrong_png_size':
                image = cv2.imencode('.png', np.zeros((8, 8, 3), np.uint8))[1].tobytes()
            elif change == 'truncated_png':
                image = raw[:33]
        (folder/'source.png').write_bytes(image)
        trace = dict(received_ns=i, result=result, source_file='source.png', model_sha256='checkpoint',
                     sha256=sha256(image).hexdigest(), camera=camera)
        if i and (change.startswith('retry_') or change in ('confirmed', 'unconfirmed', 'missing_original')):
            first = dict(frame, stamp_ns=20)
            if change == 'retry_frame':
                first['frame_id'] = 'camera_d435i_optical_frame'
            elif change == 'retry_before_empty':
                first['stamp_ns'] = 9
            elif change == 'retry_after_final':
                first['stamp_ns'] = 31
            if change != 'missing_original':
                (folder/'alternate.png').write_bytes(raw)
            trace['recapture'] = 'unconfirmed' if change == 'unconfirmed' else 'confirmed'
            trace['alternate'] = dict(camera=first, source_file='alternate.png',
                                      sha256='bad' if change == 'retry_checksum' else sha256(raw).hexdigest())
        (folder/'inspection.json').write_text(json.dumps(trace))
    if change in ('none', 'confirmed'):
        return tool.check_images(tmp_path, trial)
    with pytest.raises(ValueError, match='D435i|Unknown inspection camera'):
        tool.check_images(tmp_path, trial)


@pytest.mark.parametrize('problem', [
    'none', 'resume_all', 'missing_pause', 'foreign_command', 'missing_shutdown', 'foreign_shutdown',
    'approach', 'return', 'batch', 'marked', 'missing_xyz', 'displaced', 'duplicate_id', 'truncated',
    'new_controller', 'completion_target', 'completion_error', 'partial_completion', 'missing_completion',
    'completion_state', 'wrong_place', 'boolean_dock',
])
def test_full_automatic_evidence(tool, tmp_path, problem):
    from verify_mixed_hil import order_inputs

    capacity = CFG['system']['tray_capacity']
    rows, events, cycles = [], [], []

    def emit(name, state='IDLE', ms=0, code='NONE', **meta):
        events.append(dict(common, event=name, state=state, step_ms=ms, fail_code=code, meta=meta))

    for batch in range(2):
        common = dict(mode='sim', exp_tag='dev_test', jig_ver=CFG['system']['jig_ver'],
                      run_id=str(batch), timestamp='2026-12-17T12:00:00+09:00')
        seated = {}
        for target, _, pocket, part, marked in order_inputs(batch, interleaved_ng=True):
            i = len(cycles)
            if not i or cycles[-1]['batch'] != batch:
                emit('WORK_ORDER_APPLIED', target_part_type=target, tray_capacity=capacity)
            emit('OPERATOR_RESUME' if i else 'OPERATOR_START', target_fsm='CYCLE' if i else 'ALL',
                 note='dev_test Gazebo')
            # After the return B may reuse SLOT_A, irrespective of the fixed-tray plan.
            slot = 'NG_ZONE' if pocket < 0 else 'SLOT_A'
            verdict = 'NG' if pocket < 0 else 'OK'
            name = f'ut_{part}_{i}'
            if pocket >= 0:
                seated[name] = [0., 0., 0.]
            vision = dict(part_type=part, verdict='NG' if marked else 'OK', glare_pixel_ratio=0.)
            emit('CONVEYOR_STEP_DONE', ms=10)
            emit('INSPECT_START', 'INSPECT')
            emit('INSPECT_DONE', 'INSPECT', 2, pick_xyz=[0., 0., 0.], **vision)
            emit('PICK_PLACE_START', 'PICK', target_slot=slot, pocket_idx=pocket)
            emit('OPERATOR_PAUSE', 'PICK', target_fsm='CYCLE', note='dev_test Gazebo')
            emit('ACTION_MOVE_PLACE', 'PLACE_'+verdict)
            if pocket == capacity-1:
                emit('SLOT_CLAIMED_FULL', 'TRAY_FULL', slot=slot)
                emit('TRAY_FULL', 'TRAY_FULL_EVENT', 20, count=capacity, slot=slot)
                emit('CYCLE_COMPLETE_SWITCH_SLOT')
            else:
                emit('CYCLE_COMPLETE', ms=20)
            action = dict(success=True, fail_code='NONE', goal_uuid=f'{i+1:032x}', step_ms=20, place_err_mm=0.)
            response = dict(vision, fail_code='NONE', step_ms=2, pick_x_m=0., pick_y_m=0., pick_z_m=0.)
            cycles.append(dict(serial=i, batch=batch, run_id=str(batch), target=target, part=part,
                               marked=marked, slot=slot, pocket=pocket, feed_ms=10, action=action,
                               response=response, retention_mm=dict.fromkeys([*seated, name], 0.),
                               seated_delta_mm=seated.copy()))
            rows.append(dict(common, record_type='CYCLE', part_type=part, verdict=verdict,
                             total_ms=34, place_err_mm='0.000', fail_code='NONE'))
        settle = CFG['docking']['settle_ms']
        emit('DOCKED_FOR_LOAD', 'DOCKED', settle, slot=slot, dock_pos_err_mm=1., dock_yaw_err_deg=.1)
        emit('TRAY_LOADED_ON_AMR', 'TRAY_LOADED', slot=slot)
        emit('MOVING_TO_DROPOFF', 'MOVING_NEXT', slot=slot, dropoff_mode='timer')
        emit('RETURN_DOCKED_READY', 'RETURN_DOCKED', settle, slot=slot)
        emit('BATCH_COMPLETE', 'WAIT_TRAY', slot=slot, total_ms=8000)
        rows.append(dict(common, record_type='BATCH', part_type=target, verdict='OK', total_ms=8000,
                         dock_pos_err_mm='2.000', dock_yaw_err_deg='0.200', fail_code='NONE'))
    emit('BATCH_ABORT', 'WAIT_TRAY', code='COM_TIMEOUT', slot=None, reason='NODE_SHUTDOWN')

    def first(name):
        return next(e for e in events if e['event'] == name)

    if problem == 'new_controller' or 'completion' in problem:
        ends = [e for e in events if e['event'] in ('CYCLE_COMPLETE', 'TRAY_FULL')]
        for end, item in zip(ends, cycles, strict=True):
            end['meta'].update(target_slot=item['slot'], pocket_idx=item['pocket'],
                               place_err_mm=item['action']['place_err_mm'])
        meta = first('TRAY_FULL')['meta']
        if problem == 'completion_target':
            meta['target_slot'] = 'SLOT_B'
        elif problem == 'completion_error':
            meta['place_err_mm'] = 1.
        elif problem == 'partial_completion':
            del meta['pocket_idx']
        elif problem == 'missing_completion':
            first('CYCLE_COMPLETE')['meta'].clear()
        elif problem == 'completion_state':
            first('CYCLE_COMPLETE')['state'] = 'ERROR'
    elif problem == 'wrong_place':
        first('ACTION_MOVE_PLACE')['state'] = 'PLACE_OK'
    elif problem == 'boolean_dock':
        first('DOCKED_FOR_LOAD')['meta']['dock_pos_err_mm'] = True
    elif problem == 'resume_all':
        first('OPERATOR_RESUME')['meta']['target_fsm'] = 'ALL'
    elif problem == 'missing_pause':
        events.remove(first('OPERATOR_PAUSE'))
    elif problem == 'foreign_command':
        events.insert(1, dict(first('OPERATOR_START'), run_id='another'))
    elif problem == 'missing_shutdown':
        events.pop()
    elif problem == 'foreign_shutdown':
        events[-1]['run_id'] = 'another'
    elif problem == 'approach':
        first('DOCKED_FOR_LOAD')['meta']['dock_pos_err_mm'] = CFG['docking']['dock_pos_tol_mm']+1
    elif problem == 'return':
        rows[-1]['dock_yaw_err_deg'] = 'nan'
    elif problem == 'batch':
        cycles[-1]['batch'] = 0
    elif problem == 'marked':
        cycles[-1]['marked'] = True
    elif problem == 'missing_xyz':
        cycles[-1]['seated_delta_mm'].clear()
    elif problem == 'displaced':
        key = next(iter(cycles[-1]['seated_delta_mm']))
        cycles[-1]['retention_mm'][key] = 1.
        cycles[-1]['seated_delta_mm'][key] = [0., 0., 1.]
    elif problem == 'duplicate_id':
        cycles[-1]['action']['goal_uuid'] = cycles[0]['action']['goal_uuid']
    elif problem == 'truncated':
        cycles.pop()
    with (tmp_path/'runs.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=tool.COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    (tmp_path/'events.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in events))
    if problem in ('none', 'new_controller'):
        assert tool.audit(tmp_path, cycles=cycles) == dict(orders=2, loaded=2*capacity, batches=2)
    else:
        with pytest.raises(ValueError):
            tool.audit(tmp_path, cycles=cycles)


def test_first_return_fault_is_not_masked_by_shutdown(tool, tmp_path):
    example(tool, tmp_path)
    log = tmp_path/'events.jsonl'
    events = [json.loads(line) for line in log.read_text().splitlines()]
    final = events.pop()
    events.extend([
        dict(final, event='FAULT_RETURN_DOCK_ERROR', state='RETURN_DOCK_ERROR',
             fail_code='DOCK_TOL_EXCEED', meta=dict(phase='HANDOVER_RETURN_DOCK', slot='SLOT_A')),
        dict(final, event='BATCH_ABORT', state='RETURN_DOCK_ERROR', fail_code='COM_TIMEOUT',
             meta=dict(reason='NODE_SHUTDOWN', slot='SLOT_A')),
    ])
    log.write_text(''.join(json.dumps(event)+'\n' for event in events))
    with pytest.raises(ValueError, match='next FAULT_RETURN_DOCK_ERROR DOCK_TOL_EXCEED'):
        tool.audit(tmp_path)
