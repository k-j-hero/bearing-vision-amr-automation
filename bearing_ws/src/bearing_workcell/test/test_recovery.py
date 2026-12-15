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


def heartbeat():
    return dict(timestamp=ts(6), run_id='test', mode='sim', exp_tag='dev_test',
                cell_state='IDLE', amr_state='WAIT_TRAY', corridor_locked_by=None,
                last_fail_code='NONE', fail_event_seq=1,
                counters=dict(ok_total=0, ng_total=0, batches_done=0),
                slots={k: dict(fsm='READY_EMPTY', count=0, capacity=6)
                       for k in ('SLOT_A', 'SLOT_B')})


def test_observe_recovery(observer):
    assert observer.recovery(encode(ledger()), 'test', 5.) == 3.
    observer.check_state(heartbeat(), 'test', 5., 6.1)
    q = observer.BENCH['park_rad']
    assert observer.check_fixture(observer.MODELS, [0, 0], [(5., 1., q), (5.1, 1.1, q)], 0., 5.2) == 1.1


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
