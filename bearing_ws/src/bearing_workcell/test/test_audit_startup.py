"""Startup comparisons use first requests only once and count unpaired frames separately."""
import json
from pathlib import Path

import pytest


@pytest.fixture
def startup(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import audit_startup as tool
    monkeypatch.chdir(tmp_path)
    folder = tmp_path/'logs/dev/start'
    folder.mkdir(parents=True)
    for i, name in enumerate(tool.ORDER):
        warm = name.endswith('b')
        start = dict(phase='startup', stage='inspect', minutes=0, planned=90, setup_ms=7010 if warm else 7000,
                     warmup_sha256='e'*64 if warm else None, model='f'*64, source=[c*64 for c in 'abcd'],
                     profile=dict(rmw='rmw_cyclonedds_cpp', rmem_max=212992, dds_sha256=None), socket_drops=0)
        first = 201 if warm else 501
        probes = [dict(index=k, stamp_ns=(i*10+k+1)*10**9, elapsed_ms=ms, wait_decode_ms=40,
                       vision_ms=ms-41, outcome=['608ZZ', 'OK', 'NONE'])
                  for k, ms in enumerate([first, 190, 180, 150, 170, 160])]
        row = dict(minute=0, elapsed_s=6., sent=89, pairs=87, pending=1, socket_drops=3,
                   probes=probes, outcomes={'608ZZ/OK/NONE': 6}, inspection_ms=dict(max=first),
                   over_500_ms=int(first > 500), at_least_500_ms=int(first >= 500))
        (folder/(name+'.log')).write_text(json.dumps(start)+'\n'+json.dumps(row)+'\n')
    return tool, folder


def test_first_request_timing_and_delivery_are_independent(startup):
    tool, folder = startup
    report = tool.audit(folder)
    assert report['median_b_minus_a'] == dict(setup_ms=10, first_ms=-300, first_vision_ms=-300,
                                             first_wait_decode_ms=0, later_ms=0)
    assert report['summary']['a']['medians']['later_ms'] == 170
    assert report['summary']['b']['later_requests'] == 20
    assert report['summary']['a']['totals'] == dict(planned=360, sent=356, pairs=348, skipped_source=4,
                                                  unpaired=8, pending=4, socket_drop_delta=12, at_least_500_ms=4)
    assert report['summary']['b']['totals']['at_least_500_ms'] == 0


@pytest.mark.parametrize('change', [
    lambda h, r: h.update(warmup_sha256='9'*64),
    lambda h, r: h.update(warmup_sha256=None),
    lambda h, r: h.pop('warmup_sha256'),
    lambda h, r: h.update(setup_ms=0),
    lambda h, r: h['profile'].update(rmem_max=8388608),
    lambda h, r: h['source'].reverse(),
    lambda h, r: r['probes'].pop(),
    lambda h, r: r['probes'][0].update(stamp_ns=1),
    lambda h, r: r['probes'][1].update(vision_ms=190),
    lambda h, r: r['probes'][2].update(outcome=['608ZZ', 'NG', 'NONE']),
    lambda h, r: r.update(pairs=90),
])
def test_reject_unmatched_or_incomplete_run(startup, change):
    tool, folder = startup
    path = folder/'3b.log'
    start, row = map(json.loads, path.read_text().splitlines())
    change(start, row)
    path.write_text(json.dumps(start)+'\n'+json.dumps(row))
    with pytest.raises(ValueError):
        tool.audit(folder)


def test_eight_logs_only(startup):
    tool, folder = startup
    (folder/'8b.log').rename(folder/'8a.log')
    with pytest.raises(ValueError, match='eight'):
        tool.audit(folder)


def test_startup_cannot_be_counted_as_soak_or_run_in_non_inspection_stage(startup, monkeypatch):
    _, folder = startup
    from soak_report import summarize
    import soak_camera
    rows = [json.loads(line) for line in (folder/'1a.log').read_text().splitlines()]
    with pytest.raises(ValueError, match='Missing minute'):
        summarize(rows)
    monkeypatch.setattr(soak_camera, 'local_only', lambda: None)
    with pytest.raises(ValueError, match='inspection'):
        soak_camera.run([], None, 1, stage='save', startup=True)
    with pytest.raises(ValueError, match='warmup'):
        soak_camera.run([], None, 1, warmup_roi=folder/'missing.png')
