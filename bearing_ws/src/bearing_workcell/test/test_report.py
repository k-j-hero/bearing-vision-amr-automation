"""Do not confuse a supplied part number with its destination or the debug timestamp."""
from hashlib import sha256
import json

import cv2
import numpy as np
import pytest

from bearing_workcell.report import inspection, render, trial


def test_open_tray_report_distinguishes_pocket_xy_from_fixed_target(tmp_path):
    rows = [dict(phase='feed', idx=0),
            dict(phase='RELEASE', idx=0, step_ms=9000, centre_err_mm=.67,
                 parts_world_m=[[.013, .0796, .18585]]),
            dict(phase='TrayDatum', idx=0, stage='after_retract', datum_world_m=[.013, .0791, .18584]),
            dict(phase='handoff', virtual_grip=True), dict(phase='PASS', t_ms=10100)]
    (tmp_path/'telemetry.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    report = trial(tmp_path)
    assert report['virtual_grip'] is True
    assert report['samples'][0]['physical'] == .67
    assert report['samples'][0]['pocket_xy_mm'] == pytest.approx(.5)


def test_report_keeps_first_controller_fault_and_later_observer_timeout(tmp_path):
    rows = [dict(phase='feed', idx=0),
            dict(phase='failed', t_ms=8000, during='inspect-0', reason='COM_TIMEOUT')]
    (tmp_path/'telemetry.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    assert trial(tmp_path)['controller_fault'] is None
    source = tmp_path/'central/events.jsonl'
    source.parent.mkdir()
    failure = dict(timestamp='2026-12-12T21:41:19+09:00', run_id='second',
                   event='INSPECT_FAILED', fail_code='VIS_GLARE_FAIL')
    events = [dict(state='INSPECT'), dict(failure, state='ERROR'),
              dict(failure, state='ERROR', event='GLOBAL_ESTOP', fail_code='COM_TIMEOUT')]
    original = ''.join(json.dumps(row)+'\n' for row in events)+'{"partial":'
    source.write_text(original)
    report = trial(tmp_path)
    assert report['controller_fault'] == failure
    assert report['samples'][0]['error'] == 'COM_TIMEOUT'
    assert source.read_text() == original


@pytest.mark.parametrize('before', [True, False])
def test_mixed_trial_distinguishes_pre_feed_from_stopped_image(tmp_path, before):
    feed = dict(phase='feed', batch=0, idx=0, target='608ZZ')
    capture = dict(phase='inspect-0')
    done = dict(phase='DONE', step_ms=2400)
    rows = [feed, *([capture, done] if before else [done, capture]), dict(phase='PASS', t_ms=3100)]
    (tmp_path/'telemetry.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    sample, = trial(tmp_path)['samples']
    assert sample['before_feed'] is before


@pytest.mark.parametrize('durations,subtotal,measured,missing', [
    ([None], None, 0, 1),
    ([125, None, 75], 200, 2, 1),
    ([0], 0, 1, 0),
])
def test_report_preserves_unmeasured_recovered_feed(tmp_path, monkeypatch, durations, subtotal, measured, missing):
    rows = []
    for i, duration in enumerate(durations):
        rows.append(dict(phase='feed', idx=i))
        timing = dict(recovered=True) if duration is None else dict(step_ms=duration)
        rows.append(dict(phase='DONE', idx=i, **timing))
    rows.append(dict(phase='PASS', t_ms=1500))
    (tmp_path/'telemetry.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    monkeypatch.chdir(tmp_path)
    output = tmp_path/'logs/dev/report.html'
    output.parent.mkdir(parents=True)
    render([tmp_path], output)
    payload = output.read_text().split('type="application/json">', 1)[1].split('</script>', 1)[0]
    report, = json.loads(payload)['trials']
    assert report['passed'] and report['total'] == 1500
    assert [s['feed'] for s in report['samples']] == durations
    assert [s['recovered'] for s in report['samples']] == [d is None for d in durations]
    assert report['feed'] == subtotal
    assert report['feed_measured'] == measured
    assert report['feed_missing'] == missing


@pytest.mark.parametrize('slot,pocket,label', [('NG_ZONE', -1, 'NG'), ('SLOT_B', 4, 'B5')])
def test_mixed_report_maps_slot_after_measured_verdict(tmp_path, slot, pocket, label):
    rows = [
        dict(phase='feed', idx=8, batch=1, target='606ZZ'),
        dict(phase='Jetson', response=dict(part_type='607ZZ', verdict='OK', step_ms=100)),
        dict(phase='route', slot=slot, idx=pocket),
        dict(phase='route_verified', place_err_mm=.2),
        dict(phase='PASS', t_ms=1500),
    ]
    (tmp_path/'telemetry.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    sample, = trial(tmp_path)['samples']
    assert sample['name'] == '2차 · '+label
    assert sample['serial'] == 9 and sample['retracted_mm'] == .2
    assert sample['route'] == slot and sample['target'] == '606ZZ'


def test_debug_pairing_requires_exact_gazebo_stamp(tmp_path):
    pixels = np.zeros((10, 10, 3), dtype=np.uint8)
    assert cv2.imwrite(str(tmp_path/'source.png'), pixels)
    data = dict(source_file='source.png', camera=dict(stamp_ns=250),
                sha256=sha256((tmp_path/'source.png').read_bytes()).hexdigest(),
                result=dict(fail_code='NONE', verdict='OK'))
    record = tmp_path/'inspection.json'
    record.write_text(json.dumps(data))
    assert cv2.imwrite(str(tmp_path/'249.jpg'), pixels)
    assert inspection(record, tmp_path)['debug'] is None
    assert cv2.imwrite(str(tmp_path/'250.jpg'), pixels)
    report = inspection(record, tmp_path)
    assert report['debug'].startswith('data:image/jpeg')
    assert report['before'].startswith('data:image/png')


def test_recapture_report_preserves_original_and_checks_both_hashes(tmp_path):
    for i, name in enumerate(('source.png', 'alternate.png')):
        assert cv2.imwrite(str(tmp_path/name), np.full((10, 10, 3), i, np.uint8))
    original = dict(camera=dict(stamp_ns=100), result=dict(verdict='NONE'),
                    marker_focus=.16, hold_reason='focus_uncertain',
                    sha256=sha256((tmp_path/'alternate.png').read_bytes()).hexdigest(),
                    confirm_candidates=[[0, .94]], confirm_ms=31)
    data = dict(source_file='source.png', camera=dict(stamp_ns=200), recapture='confirmed',
                sha256=sha256((tmp_path/'source.png').read_bytes()).hexdigest(),
                result=dict(fail_code='NONE', verdict='OK'), alternate=original)
    record = tmp_path/'inspection.json'
    record.write_text(json.dumps(data))
    sample = inspection(record)
    assert sample['initial_reason'] == 'focus_uncertain'
    assert sample['alternate']['focus'] == .16 and sample['alternate']['stamp_text'] == '100'
    assert sample['alternate']['stamp'] < sample['camera']['stamp_ns']
    assert sample['alternate']['before'] != sample['before']
    assert sample['confirm'] == [[0, .94]] and sample['confirm_ms'] == 31
    (tmp_path/'alternate.png').write_bytes((tmp_path/'source.png').read_bytes())
    with pytest.raises(ValueError, match='Alternate source checksum'):
        inspection(record)


def test_discarded_recapture_keeps_verified_images_but_hides_rejected_pick(tmp_path):
    for i, name in enumerate(('source.png', 'alternate.png', '200.jpg')):
        assert cv2.imwrite(str(tmp_path/name), np.full((10, 10, 3), i, np.uint8))
    old = dict(camera=dict(stamp_ns=100), result=dict(verdict='OK', pick_x_m=.14),
               sha256=sha256((tmp_path/'alternate.png').read_bytes()).hexdigest(),
               candidates=[[0, .95]], confirm_candidates=[[0, .91]])
    data = dict(source_file='source.png', camera=dict(stamp_ns=200), recapture='confirmed',
                sha256=sha256((tmp_path/'source.png').read_bytes()).hexdigest(),
                result=dict(verdict='NONE', fail_code='COM_TIMEOUT', pick_x_m=0.),
                discarded=True, error='ESTOP during inspection', alternate=old,
                geometry=old['result'], surface_method='sim_yolo', candidates=[[0, .94]],
                pick_center_offset_mm=1., frame_wait_ms=12, inference_and_geometry_ms=36)
    record = tmp_path/'inspection.json'
    record.write_text(json.dumps(data))
    sample = inspection(record, tmp_path)
    assert sample['discarded'] and sample['result'] == data['result'] and sample['advice'] == data['error']
    assert sample['recapture'] is None and sample['timing'] == [12, 36]
    assert sample['debug'] is sample['offset'] is sample['method'] is None
    assert sample['scores'] == sample['confirm'] == []
    other = sample['alternate']
    assert other['before'] and other['before'] != sample['before'] and other['stamp'] == 100
    assert other['result'] is None and other['scores'] == []
    assert json.loads(record.read_text()) == data
    (tmp_path/'alternate.png').write_bytes((tmp_path/'source.png').read_bytes())
    with pytest.raises(ValueError, match='Alternate source checksum'):
        inspection(record, tmp_path)
