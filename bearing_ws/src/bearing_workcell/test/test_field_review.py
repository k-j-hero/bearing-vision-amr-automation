from types import SimpleNamespace
import json
from pathlib import Path
import numpy as np
import pytest

from bearing_workcell.field_review import summarize, review, FieldLog
from bearing_workcell.field_camera import FieldFrame


def line(code='NONE', event='BATCH_COMPLETE', run='a', slot=None):
    return dict(timestamp='2026-12-18T16:02:01+09:00', event=event, run_id=run,
                state='WAIT_TRAY', fail_code=code, meta=dict(reason='NODE_SHUTDOWN', slot=slot))


def test_first_failure_and_idle_shutdown():
    rows = [line(), line('DOCK_TOL_EXCEED', 'FAULT_RETURN_DOCK_ERROR'),
            line('COM_TIMEOUT', 'GLOBAL_ESTOP'), line(run='b'), line('COM_TIMEOUT', 'BATCH_ABORT', 'b'),
            line('COM_TIMEOUT', 'BATCH_ABORT', 'c', 'SLOT_A')]
    runs = summarize(rows)['runs']
    assert runs['a']['first']['code'] == 'DOCK_TOL_EXCEED'
    assert runs['a']['later'][0]['code'] == 'COM_TIMEOUT'
    assert runs['b']['first'] is None and len(runs['b']['shutdown']) == 1
    assert runs['c']['first']['code'] == 'COM_TIMEOUT'
    with pytest.raises(ValueError):
        summarize([line('NEW_CODE')])


def test_unmatched_evidence_keeps_original_order():
    evidence = [dict(run_id=order, phase='inspect', received_ns=10, trace={},
                     result=dict(step_ms=1, fail_code='COM_TIMEOUT')) for order in ('b', 'c')]
    report = summarize([line(run='a')], evidence)
    assert [row['run_id'] for row in report['unmatched']] == ['b', 'c']
    assert not report['runs']['a']['evidence']


def test_failed_submission_counted_and_slot_released(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    errors = []
    log = FieldLog(lambda: 'a', errors.append)
    answer = SimpleNamespace(get_fields_and_field_types=lambda: ['step_ms', 'fail_code'],
                             step_ms=10, fail_code='NONE')

    def reject(*args):
        raise RuntimeError('worker unavailable')

    monkeypatch.setattr(log.worker, 'submit', reject)
    for _ in range(5):
        log('inspect', answer, {})
    log.close()
    assert len(errors) == 5 and all('worker unavailable' in e for e in errors)
    assert json.loads((log.root/'summary.json').read_text())['lost'] == 5


def test_log_roundtrip(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    errors = []
    log = FieldLog(lambda: 'a', errors.append)
    frame = FieldFrame(np.zeros((6, 8, 3), np.uint8), 10, 1, 'bench', (), (), object(), 0.)
    answer = SimpleNamespace(get_fields_and_field_types=lambda: ['step_ms', 'fail_code'],
                             step_ms=14, fail_code='JIG_GRASP_FAIL')
    log('verify', answer, dict(_frame=frame))
    log.close()
    assert not errors
    path = log.root/'events.jsonl'
    path.write_text(json.dumps(line('JIG_GRASP_FAIL', 'FAULT')))
    report = review(path, log.root)
    assert report['recording']['lost'] == report['incomplete'] == 0
    image = Path(report['runs']['a']['evidence'][0]['image'])
    image.write_bytes(b'changed')
    with pytest.raises(ValueError, match='checksum'):
        review(path, log.root)
