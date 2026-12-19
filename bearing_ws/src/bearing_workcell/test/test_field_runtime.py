"""Freshness and review checks without starting a real executor or opening a device."""
from datetime import datetime, timezone
import json
from types import SimpleNamespace

import pytest

from bearing_workcell import field_runtime as runtime
from bearing_workcell.field_vision import digest


def sample(seconds, **changes):
    row = dict(mode='real', estop_latched=False, running=True, paused=False, exp_tag='dev_test', run_id='one', cell_state='INSPECT',
               batch_active=False, interrupted_slots=[], corridor_locked_by=None,
               slots={name: dict(fsm='READY_EMPTY', count=0, capacity=6)
                      for name in ('SLOT_A', 'SLOT_B')},
               timestamp=datetime.fromtimestamp(seconds, timezone.utc).isoformat())
    row.update(changes)
    return SimpleNamespace(data=json.dumps(row))


def test_live_state_expiration_and_replay(monkeypatch):
    state = runtime.MasterState()
    clock = [100.]
    monkeypatch.setattr(runtime, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(runtime, 'time', lambda: clock[0])
    assert not state.live()
    state.receive(sample(99.5))
    assert state.live() and state.run_id == 'one'
    state.receive(sample(99.4))
    assert not state.live()
    state.receive(sample(100.))
    assert state.live()
    clock[0] += runtime.timeout('workcell_verify_place')
    assert not state.live()
    state.receive(sample(100.))
    assert not state.live()


@pytest.mark.parametrize('data', [None, {'run_id': ''}, {'mode': 'sim'}, {'timestamp': 'bad'},
                                  {'cell_state': 'ERROR'}, {'cell_state': 'IDLE'}])
def test_malformed_or_inactive_revokes(data):
    state = runtime.MasterState()
    state.receive(sample(runtime.time()))
    assert state.live()
    state.receive(SimpleNamespace(data='invalid') if data is None else sample(runtime.time(), **data))
    assert not state.live()


def test_no_motor_on_sim_or_incomplete_profile(tmp_path):
    path = tmp_path/'candidate.json'
    path.write_text('{"status":"candidate_only"}')
    with pytest.raises(ValueError, match='real/dev_test'):
        with runtime.bind(None, None, path, '', None):
            pytest.fail()
    with pytest.raises(ValueError, match='changed'):
        runtime.load_manifest(path, 'bad')
    with pytest.raises(ValueError, match='Commissioning'):
        runtime.load_manifest(path, digest(path))


def test_corridor_permission_and_revocation():
    state = runtime.MasterState()
    goal = SimpleNamespace(target_slot='SLOT_B', pocket_idx=2)
    slots = dict(SLOT_B=dict(count=2, capacity=6, fsm='LOADING'))
    state.receive(sample(runtime.time(), cell_state='PICK', slots=slots))
    assert not state.live()
    with pytest.raises(TimeoutError):
        with state.authorize(goal, 'one', runtime.monotonic()):
            pytest.fail()
    for change in ({'corridor_locked_by': 'Dobot'}, {'run_id': 'two'},
                   {'slots': {}}, {'cell_state': 'INSPECT'}):
        active = dict(cell_state='PICK', slots=slots, corridor_locked_by='SO101')
        state.receive(sample(runtime.time(), **active))
        with state.authorize(goal, 'one', runtime.monotonic()+1):
            assert state.live()
            state.receive(sample(runtime.time(), **{**active, **change}))
            assert not state.live()
    goal.target_slot, goal.pocket_idx = 'NG_ZONE', -1
    state.receive(sample(runtime.time(), cell_state='PLACE_NG', corridor_locked_by='Dobot'))
    with state.authorize(goal, 'one', runtime.monotonic()+1):
        assert state.live()
    assert not state.live()


@pytest.mark.parametrize('values', [
    dict(running=False), dict(paused=True), dict(paused=0), dict(estop_latched=True),
    dict(estop_latched=0), dict(exp_tag='baseline_real'), dict(cell_state='unknown')])
def test_heartbeat_must_be_a_current_field_order(values):
    state = runtime.MasterState()
    state.receive(sample(runtime.time(), **values))
    assert not state.live()


def test_idle_and_stale():
    state = runtime.MasterState()
    state.receive(sample(runtime.time(), running=False, cell_state='IDLE'))
    assert state.fresh(idle=True) and not state.live()
    state.receive(sample(runtime.time()-10, running=False, cell_state='IDLE'))
    assert not state.fresh(idle=True)


@pytest.mark.parametrize('key', ['batch_active', 'interrupted_slots', 'corridor_locked_by', 'slots'])
def test_idle_requires_complete_master_snapshot(key):
    state = runtime.MasterState()
    row = json.loads(sample(runtime.time(), running=False, cell_state='IDLE').data)
    del row[key]
    state.receive(SimpleNamespace(data=json.dumps(row)))
    assert not state.fresh(idle=True)


@pytest.mark.parametrize('fsm', ['HANDOVER_LOCKED', 'RETURNING_LOCKED', 'ON_AMR'])
def test_idle_checks_interrupted_slots_before_start(fsm):
    state = runtime.MasterState()
    slots = dict(SLOT_A=dict(fsm=fsm, count=6, capacity=6),
                 SLOT_B=dict(fsm='READY_EMPTY', count=0, capacity=6))
    idle = dict(running=False, cell_state='IDLE', slots=slots)
    state.receive(sample(runtime.time(), **idle))
    assert not state.fresh(idle=True)
    idle['interrupted_slots'] = [dict(slot='SLOT_A', fsm=fsm)]
    state.receive(sample(runtime.time(), **idle))
    assert state.fresh(idle=True) == (fsm == 'ON_AMR')
    assert not state.live()
    for change in (dict(batch_active=True), dict(batch_active=0), dict(corridor_locked_by='DOBOT')):
        state.receive(sample(runtime.time(), **idle, **change))
        assert not state.fresh(idle=True)


@pytest.mark.parametrize('fsm,count,capacity,valid', [
    ('READY_EMPTY', 1, 6, False), ('READY_EMPTY', False, 6, False),
    ('READY_EMPTY', 0, 5, False), ('READY_EMPTY', 0, 6., False),
    ('LOADING', 0, 6, True), ('LOADING', 5, 6, True), ('LOADING', 6, 6, False),
    ('FULL_WAIT', 5, 6, False), ('FULL_WAIT', 6, 6, True), ('ON_AMR', 0, 6, False),
])
def test_idle_rejects_inconsistent_slot_counts(fsm, count, capacity, valid):
    state = runtime.MasterState()
    slots = dict(SLOT_A=dict(fsm=fsm, count=count, capacity=capacity),
                 SLOT_B=dict(fsm='READY_EMPTY', count=0, capacity=6))
    interrupted = [dict(slot='SLOT_A', fsm=fsm)] if fsm == 'ON_AMR' else []
    state.receive(sample(runtime.time(), running=False, cell_state='IDLE',
                         slots=slots, interrupted_slots=interrupted))
    assert state.fresh(idle=True) is valid


def test_master_identity_must_be_unique():
    pub = SimpleNamespace(node_namespace='/', node_name='bearing_orchestrator', endpoint_gid=[1])
    node = SimpleNamespace(get_publishers_info_by_topic=lambda _: [pub])
    assert runtime.owner_ids(node) == (bytes([1]),)*2
    node.get_publishers_info_by_topic = lambda topic: [pub, pub] if topic == runtime.STOP else [pub]
    assert not runtime.owner_ids(node)
    node.get_publishers_info_by_topic = lambda _: []
    assert not runtime.owner_ids(node)
