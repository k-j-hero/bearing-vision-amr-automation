"""Check the offline probe's verdicts without importing ROS or Part B."""
from pathlib import Path

import pytest


@pytest.fixture
def checker(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import check_batch_recovery
    return check_batch_recovery


def idle(case):
    slot = dict(fsm='FULL_WAIT', count=6)
    return dict(case=case, events=[], fake_gateway=[], slot_before=slot, slot_after=slot.copy(),
                batches_done=0, published_batch_counts=[], completed_batch_rows=0)


@pytest.mark.parametrize('change', [
    dict(events=['SLOT_CLAIMED_FULL']),
    dict(fake_gateway=['HANDOVER_LOAD']),
    dict(slot_after=dict(fsm='HANDOVER_LOCKED', count=6)),
])
def test_pause_forbids_claim_or_dispatch(checker, change):
    row = idle('PAUSE_6')
    assert checker.passed(row)
    assert not checker.passed(dict(row, **change))


@pytest.mark.parametrize('target, fault', [
    ('HANDOVER_RETURN', 'FAULT_RETURN_DOCK_ERROR'),
    ('RETURN_TO_SLOT', 'FAULT_RETURN_HANDOVER_ERROR'),
])
def test_return_failure_needs_evidence_and_zero_completions(checker, target, fault):
    row = idle(target)
    assert not checker.passed(row)
    row.update(fake_gateway=[target], events=[fault, 'BATCH_ABORT', 'GLOBAL_ESTOP'])
    assert checker.passed(row)
    assert not checker.passed(dict(row, batches_done=1))
    assert not checker.passed(dict(row, published_batch_counts=[1]))
    assert not checker.passed(dict(row, completed_batch_rows=1))
    assert not checker.passed(dict(row, events=['GLOBAL_ESTOP', fault]))


def test_success_requires_empty_tray_and_matching_records(checker):
    row = idle('RETURN_SUCCESS')
    row.update(fake_gateway=['RETURN_TO_SLOT'], events=['BATCH_COMPLETE'],
               published_batch_counts=[1], batches_done=1, completed_batch_rows=1)
    assert not checker.passed(row)
    row.update(slot_after=dict(fsm='READY_EMPTY', count=0))
    assert checker.passed(row)
    assert not checker.passed(dict(row, events=[]))
    assert not checker.passed(dict(row, completed_batch_rows=0))
