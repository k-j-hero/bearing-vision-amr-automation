"""Optical provenance checks with synthetic PNGs, no service or controller."""
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import audit_optical_line
    return audit_optical_line


def test_camera_fixture_is_opt_in_and_matches_independent_schedule(tool, monkeypatch):
    import optical_line_camera as camera

    for profile, schedule in tool.SCHEDULE.items():
        for index in range(19):
            expected = schedule.get(index, 'native')
            assert camera.effect(profile, index, False) == expected
            assert camera.effect(profile, index, True) == (
                expected if profile == 'persistent' else 'native')
    with pytest.raises(ValueError, match='Unknown'):
        camera.effect('unspecified', 1, False)
    monkeypatch.setattr(camera, 'new_run', lambda *_: pytest.fail('Created unauthorized fixture'))
    for mode, tag, native, compressed in [('real', 'dev_test', True, True),
                                          ('sim', 'baseline_real', True, True),
                                          ('sim', 'dev_test', False, True),
                                          ('sim', 'dev_test', True, False)]:
        monkeypatch.setattr(camera, 'CFG', dict(system=dict(mode=mode, exp_tag=tag)))
        with pytest.raises(ValueError, match='dev_test'):
            camera.OpticalCamera(None, profile='transient', compressed=compressed, native_png=native)


def line(tool, folder, scenario):
    from bearing_workcell.settings import resolution
    board, optical = folder/'board', folder/'optical'
    optical.mkdir()
    width, height = resolution(False)
    camera = dict(width=width, height=height, frame_id='camera_d435i_optical_frame',
                  k=[931., 0., width/2, 0., 931., height/2, 0., 0., 1.])
    image = np.zeros((height, width, 3), np.uint8)
    image[10:20, 10:20] = 255
    png = {'native': cv2.imencode('.png', image)[1].tobytes()}
    for kind in ('blur', 'reflection'):
        altered = tool.perturb(image, SimpleNamespace(**camera), kind)
        png[kind] = cv2.imencode('.png', altered)[1].tobytes()
    native = sha256(png['native']).hexdigest()
    for n in range(19 if scenario == 'transient' else 2):
        path = board/str(n+1)
        path.mkdir(parents=True)
        effect = tool.SCHEDULE[scenario].get(n, 'native')
        retry = effect != 'native' or n == 8  # One spontaneous native retry.
        persistent = scenario == 'persistent' and retry
        record = dict(received_ns=n+1, mode='sim', trigger=True)
        if retry:
            record.update(recapture='unconfirmed' if persistent else 'confirmed', alternate={})
        if persistent:
            record['recapture_block'] = 'second_uncertain'
        for i in range(1+int(retry)):
            blocked = retry and (not i or persistent)
            kind = effect if blocked else 'native'
            name = 'alternate.png' if retry and bool(i) == persistent else 'source.png'
            frame = record if name == 'source.png' else record['alternate']
            info = dict(camera, stamp_ns=2*n+i+1)
            digest = sha256(png[kind]).hexdigest()
            result = dict(part_type='608ZZ' if n else 'UNKNOWN', verdict='OK' if n else 'NONE',
                          fail_code='NONE')
            if blocked:
                result.update(fail_code='VIS_GLARE_FAIL', verdict='NONE', pick_x_m=0., pick_y_m=0., pick_z_m=0.)
                frame['hold_reason'] = tool.REASONS.get(kind, 'surface_uncertain')
            frame.update(result=result, source_file=name, camera=info, sha256=digest)
            (path/name).write_bytes(png[kind])
            key = f'{n:03d}-{i}'
            meta = dict(profile=scenario, effect=kind, camera=info, request=n, retry=bool(i),
                        raw_sha256=native, applied_sha256=digest)
            (optical/(key+'.json')).write_text(json.dumps(meta))
            (optical/(key+'.png')).write_bytes(png['native'])
        (path/'inspection.json').write_text(json.dumps(record))
    return board, optical


def test_confirmed_and_spontaneous_retries(tool, tmp_path):
    board, optical = line(tool, tmp_path, 'transient')
    report = tool.audit('transient', board, optical)
    assert report['exposures'] == 24 and report['retries'] == [1, 3, 5, 8, 10]
    path = board/'2/inspection.json'
    record = json.loads(path.read_text())
    record['alternate']['result']['pick_y_m'] = .01
    path.write_text(json.dumps(record))
    with pytest.raises(ValueError, match='unsafe'):
        tool.audit('transient', board, optical)


def test_persistent_hold_corruption(tool, tmp_path):
    board, optical = line(tool, tmp_path, 'persistent')
    assert tool.audit('persistent', board, optical)['exposures'] == 3
    path = board/'2/inspection.json'
    record = json.loads(path.read_text())
    key = optical/'001-1.json'
    meta = json.loads(key.read_text())
    for bad in (dict(raw_sha256='0'*64), dict(applied_sha256='0'*64), dict(retry=False),
                dict(profile='transient'), dict(effect='native')):
        key.write_text(json.dumps(dict(meta, **bad)))
        with pytest.raises(ValueError):
            tool.audit('persistent', board, optical)
    meta['camera']['stamp_ns'] = record['camera']['stamp_ns']
    record['alternate']['camera'] = meta['camera']
    path.write_text(json.dumps(record))
    key.write_text(json.dumps(meta))
    with pytest.raises(ValueError, match='Stale'):
        tool.audit('persistent', board, optical)
    # Even consistent hashes cannot make an unchanged image a blurred exposure.
    meta['camera']['stamp_ns'] += 1
    (path.parent/'alternate.png').write_bytes((optical/'001-1.png').read_bytes())
    record['alternate']['sha256'] = meta['applied_sha256'] = meta['raw_sha256']
    path.write_text(json.dumps(record))
    key.write_text(json.dumps(meta))
    with pytest.raises(ValueError, match='optical effect'):
        tool.audit('persistent', board, optical)
