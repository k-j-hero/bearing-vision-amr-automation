"""Do not confuse a supplied part number with its destination or the debug timestamp."""
from hashlib import sha256
import json

import cv2
import numpy as np
import pytest

from bearing_workcell.report import inspection, trial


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
