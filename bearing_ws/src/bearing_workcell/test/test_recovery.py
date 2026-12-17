"""No ROS graph or motor is started. Samples follow the B controller schema."""
from datetime import datetime, timezone
import json
from pathlib import Path

import pytest


@pytest.fixture
def observer(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import check_recovery
    return check_recovery


def ts(second):
    return datetime.fromtimestamp(second, timezone.utc).isoformat()


def ledger():
    return [dict(event=e, state=s, fail_code=c, timestamp=ts(i), run_id='test',
                 mode='sim', exp_tag='dev_test', meta={}, step_ms=0, jig_ver='v0_raw')
            for i, (e, s, c) in enumerate([
                ('GLOBAL_ESTOP', 'ERROR', 'COM_TIMEOUT'), ('ESTOP_CLEARED', 'ERROR', 'NONE'),
                ('RECOVERY_START', 'RECOVERING', 'NONE'), ('RECOVERY_DONE', 'IDLE', 'NONE')])]


def encode(rows):
    return b''.join(json.dumps(r).encode()+b'\n' for r in rows)


def idle_stop(reason='sim/dev_test idle handshake'):
    rows = ledger()
    rows[0]['meta'] = dict(reason=reason)
    abort = dict(rows[0], event='BATCH_ABORT', state='WAIT_TRAY',
                 meta=dict(reason=reason, slot=None))
    return [abort, *rows]


def heartbeat():
    return dict(timestamp=ts(6), run_id='test', mode='sim', exp_tag='dev_test',
                cell_state='IDLE', amr_state='WAIT_TRAY', corridor_locked_by=None,
                last_fail_code='NONE', fail_event_seq=1,
                counters=dict(ok_total=0, ng_total=0, batches_done=0,
                              by_part_type={'606ZZ': 0, '607ZZ': 0, '608ZZ': 0, 'DUMMY_608': 0}),
                slots={k: dict(fsm='READY_EMPTY', count=0, capacity=6)
                       for k in ('SLOT_A', 'SLOT_B')})


def test_nonempty_part_counts_prevent_idle_confirmation(observer):
    state = heartbeat()
    state['counters']['by_part_type']['608ZZ'] = 1
    with pytest.raises(ValueError, match='Part count mismatch'):
        observer.check_state(state, 'test', 5., 6.1)


def test_observe_recovery(observer):
    assert observer.recovery(encode(ledger()), 'test', 5.) == 3.
    observer.check_state(heartbeat(), 'test', 5., 6.1)
    q = observer.BENCH['park_rad']
    assert observer.check_fixture(observer.MODELS, [0, 0], [(5., 1., q), (5.1, 1.1, q)], 0., 5.2) == 1.1


@pytest.mark.parametrize('reason', ['sim/dev_test idle handshake', 'OPERATOR_ESTOP'])
def test_idle_batch_abort_precedes_estop(observer, reason):
    rows = idle_stop(reason)
    assert observer.recovery(encode(rows), 'test', 5., live=True) == 3.
    with pytest.raises(ValueError, match='Missing idle batch abort'):
        observer.recovery(encode(rows[1:]), 'test', 5., live=True)
    rows.insert(0, dict(rows[0], event='WORK_ORDER_APPLIED', state='IDLE', fail_code='NONE', meta={}))
    assert observer.recovery(encode(rows), 'test', 5.) == 3.
    rows[0]['fail_code'] = 'COM_TIMEOUT'
    with pytest.raises(ValueError):
        observer.recovery(encode(rows), 'test', 5.)


@pytest.mark.parametrize('change', [
    dict(state='MOVING_NEXT'), dict(fail_code='NONE'), dict(step_ms=1), dict(step_ms=False),
    dict(jig_ver='other'), dict(meta=dict(reason='OPERATOR_ESTOP', slot=None, extra='unknown')),
    dict(meta=dict(reason='OPERATOR_ESTOP', slot='SLOT_A')),
    dict(meta=dict(reason='OPERATOR_ESTOP')), dict(meta=None),
    dict(meta=dict(reason='other', slot=None)),
])
def test_reject_unrelated_or_busy_abort(observer, change):
    rows = idle_stop('OPERATOR_ESTOP')
    rows[0].update(change)
    with pytest.raises(ValueError):
        observer.recovery(encode(rows), 'test', 5.)


@pytest.mark.parametrize('reason', ['NODE_SHUTDOWN', 'BATCH_ABORTED', '', None])
def test_reject_non_operator_abort(observer, reason):
    with pytest.raises(ValueError):
        observer.recovery(encode(idle_stop(reason)), 'test', 5.)


@pytest.mark.parametrize('fault', ['duplicate', 'interleaved', 'late', 'shutdown', 'started'])
def test_abort_must_be_unique_and_adjacent_to_estop(observer, fault):
    rows = idle_stop()
    if fault == 'duplicate':
        rows.insert(0, rows[0])
    elif fault == 'interleaved':
        rows.insert(1, dict(rows[0], event='OPERATOR_PAUSE', state='IDLE', fail_code='NONE'))
    elif fault == 'late':
        rows.insert(2, dict(rows[1], event='PICK_PLACE_FAILED'))
    elif fault == 'shutdown':
        rows.append(dict(idle_stop('NODE_SHUTDOWN')[0], timestamp=ts(4)))
    elif fault == 'started':
        rows.insert(0, dict(rows[0], event='OPERATOR_START', state='IDLE', fail_code='NONE'))
    with pytest.raises(ValueError):
        observer.recovery(encode(rows), 'test', 5.)


@pytest.mark.parametrize('fault', ['late', 'repeat', 'after', 'no_confirm', 'split', 'started', 'mixed', 'partial'])
def test_reject_bad_history(observer, fault):
    rows = ledger()
    if fault == 'late':
        rows.insert(1, dict(rows[0], event='PICK_PLACE_START'))
    if fault == 'repeat':
        rows.insert(0, rows[0])
    if fault == 'after':
        rows.append(dict(rows[-1], event='CYCLE_COMPLETE'))
    if fault == 'no_confirm':
        rows = rows[:2]
    if fault == 'started':
        rows.insert(0, dict(rows[0], event='OPERATOR_START', state='IDLE'))
    if fault == 'mixed':
        rows[1]['mode'] = 'real'
    if fault == 'split':
        rows[2]['run_id'] = 'other'
    with pytest.raises(ValueError):
        observer.recovery(encode(rows).rstrip() if fault == 'partial' else encode(rows), 'test', 5.)


@pytest.mark.parametrize('change', [
    dict(fail_event_seq=2), dict(cell_state='ERROR'), dict(corridor_locked_by='SO101'),
    dict(mode='real'), dict(exp_tag='baseline_sim'), dict(slots={}), dict(run_id='other'),
    dict(timestamp=ts(4)), dict(timestamp=ts(8)), dict(counters={'ok_total': 2}),
])
def test_controller_must_still_be_idle(observer, change):
    with pytest.raises(ValueError):
        observer.check_state(heartbeat() | change, 'test', 5., 6.1)


@pytest.mark.parametrize('fault', ['model', 'old', 'moving', 'fault', 'nan', 'stale', 'missing', 'clock'])
def test_bench_must_be_empty_and_parked(observer, fault):
    models = set(observer.MODELS)
    if fault == 'model':
        models.add('ut_608ZZ_1')
    q = list(observer.BENCH['park_rad'])
    readings = [(4., 1., q.copy()), (4.1, 1.1, q)]
    if fault == 'nan':
        q[0] = float('nan')
    if fault == 'moving':
        q[0] += .1
    if fault == 'missing':
        readings.pop()
    if fault == 'clock':
        readings.reverse()
    with pytest.raises(ValueError):
        observer.check_fixture(models, [0, 2] if fault == 'fault' else [0, 0], readings,
                               2. if fault == 'old' else 0., 7. if fault == 'stale' else 4.2)


@pytest.mark.parametrize('stops,repeat', [([], False), ([False, True, False], False), ([False], True)])
def test_incomplete_or_repeated_signals(observer, stops, repeat):
    states = [heartbeat(), heartbeat() | dict(timestamp=ts(7))]
    observer.check_signals([False], states, 'test', 5., 7.1)
    if repeat:
        states[1] = states[0]
    with pytest.raises(ValueError):
        observer.check_signals(stops, states, 'test', 5., 7.1)


def test_no_reuse_of_old_bench(observer, tmp_path):
    world = tmp_path/'bearing-bench-xyz'/'bench.world'
    world.parent.mkdir()
    world.write_bytes(b'')
    process = tmp_path/'123'/'cmdline'
    process.parent.mkdir()
    process.write_bytes(b'gzserver\0-s\0'+bytes(world)+b'\0')
    assert observer.world_epoch(0, tmp_path)[0] == world
    with pytest.raises(ValueError):
        observer.world_epoch(world.stat().st_mtime, tmp_path)
