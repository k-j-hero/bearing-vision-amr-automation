"""Tamper tests for the USB inspection recovery trace. No cameras or ROS nodes."""
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def probe(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path(__file__).parents[1]/'tools'))
    import verify_camera_recovery as probe
    monkeypatch.chdir(tmp_path)
    return probe


def result(probe, case):
    x, y, z = probe.OFFSETS['conveyor_pick_zone']
    good = case in ('normal','delay')
    return dict(part_type='608ZZ' if good else 'UNKNOWN', verdict='OK' if good else 'NONE',
                fail_code='NONE' if good or case in ('empty','trigger_off') else
                          'CAL_MARKER_MISS' if case=='marker_mask' else 'COM_TIMEOUT',
                glare_pixel_ratio=0., step_ms=110, pick_x_m=float(x) if good else 0.,
                pick_y_m=float(y) if good else 0.,
                pick_z_m=float(z+probe.BENCH['bearings']['608ZZ'][2]) if good else 0.)


def test_each_fault_followed_by_fresh_normal_and_no_unsafe_coordinates(probe):
    assert all(case=='normal' for case in probe.PLAN[::2])
    assert len(set(probe.PLAN[1::2]))==10
    for name in probe.PLAN:
        fields = result(probe,name)
        assert probe.expected(name,SimpleNamespace(**fields))
        fields['pick_y_m'] += .1
        assert not probe.expected(name,SimpleNamespace(**fields))


@pytest.mark.parametrize('change',['missing','swapped','bad_error','stale','debug','result','model','image'])
def test_board_audit_rejects_mismatched_evidence(probe,change):
    root = Path('logs/dev')
    out, board, model = root/'out', root/'board', root/'sim.pt'
    out.mkdir(parents=True)
    board.mkdir()
    model.write_bytes(b'model')
    digest = lambda data: sha256(data).hexdigest()
    rows = []
    for i,case in enumerate(probe.PLAN):
        folder = board/str(100+i)
        folder.mkdir()
        stamp = 500+i
        source = str(i).encode()
        record = dict(mode='sim',trigger=case!='trigger_off',received_ns=100+i,
                      model_sha256=digest(b'model'),result=result(probe,case))
        stamps = [] if case in ('silent','trigger_off') else [1 if case=='replay' else stamp]
        row = dict(request=i,case=case,request_ms=920,stamps=stamps,debug=None,
                   frames_sent=0 if case=='info_only' else len(stamps),
                   info_sent=0 if case=='image_only' else len(stamps),
                   response=record['result'].copy(),source_sha256=digest(source))
        if case in probe.CAPTURES:
            (folder/'source.png').write_bytes(source)
            record.update(sha256=digest(source),camera=dict(stamp_ns=stamp,k=[0.]))
            if case=='bad_intrinsics':
                record['error']='Invalid CameraInfo for selected profile'
            row.update(debug=f'{stamp}.jpg',debug_sha256=digest(source))
            (out/row['debug']).write_bytes(source)
        elif case!='trigger_off':
            record['error']='COM_TIMEOUT'
        (folder/'inspection.json').write_text(json.dumps(record))
        rows.append(row)
    cases = out/'cases.json'
    cases.write_text(json.dumps(rows))
    probe.audit(board,out,model)
    if change=='missing':
        rows.pop()
    if change=='swapped':
        rows[0],rows[2]=rows[2],rows[0]
    if change=='bad_error':
        file = board/str(100+probe.PLAN.index('bad_intrinsics'))/'inspection.json'
        file.write_text(file.read_text().replace('Invalid CameraInfo','COM_TIMEOUT'))
    if change=='stale':
        rows[0]['stamps']=[123]
    if change=='debug':
        (out/rows[0]['debug']).write_bytes(b'edited')
    if change=='result':
        rows[1]['response']['step_ms'] += 1
    if change=='model':
        model.write_bytes(b'changed')
    if change=='image':
        rows[probe.PLAN.index('info_only')]['frames_sent']=1
    cases.write_text(json.dumps(rows))
    with pytest.raises(ValueError):
        probe.audit(board,out,model)
