"""Synthetic counters for the Jetson replay auditor. No ROS graph, camera or GPU."""
from hashlib import sha256
import json
from pathlib import Path

import pytest


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).parents[1]/'tools'))
    import verify_raw_soak
    return verify_raw_soak


def fixture(folder, tool, tag, fault=None):
    digest = sha256((tool.TOOLS.parent/'config/camera_buffer.xml').read_text().strip().encode()).hexdigest()
    start = dict(phase='start', stage='inspect', minutes=30, planned=27000, socket_drops=0,
                 model='a'*64, source=[x*64 for x in 'bcde'],
                 profile=dict(rmem_max=tool.BUFFER, rmw='rmw_cyclonedds_cpp', dds_sha256=digest))
    rows = [dict(minute=i, elapsed_s=i*60, sent=i*900, pairs=i*900,
                 pending=0, publisher_rss_kib=20, inspection_ms={'max': 257.1},
                 at_least_500_ms=0, over_500_ms=0, outcomes={'608ZZ/OK/NONE': 60},
                 rss_kib=1024+i, anon_kib=222, fd=12, threads=5, cuda_allocated=128,
                 cuda_reserved=256, socket_drops=0) for i in range(1, 31)]
    rows[1].update(sent=1801, pending=1)  # Still in flight at a minute boundary.
    state = tool.CONDITIONS[tag]
    if not state and fault != 'duplicate':
        start['publisher_rss_kib'] = 21
    samples = [dict(seconds=i, THP_enabled=state, global_thp='[always] madvise never',
                    AnonHugePages=state*2048, Swap=0, rmem_max=tool.BUFFER)
               for i in range(0, 1800, 10)]
    if fault == 'frame':
        rows[-1]['pairs'] -= 1
    if fault == 'skipped':
        rows[-1].update(sent=26999, pairs=26999)
    if fault == 'pending':
        rows[-1]['pending'] = 1
    if fault == 'drop':
        rows[5]['socket_drops'] = 1
    if fault == 'slow':
        rows[-1].update(at_least_500_ms=1, inspection_ms={'max': 500})
    if fault == 'wrong':
        rows[8]['outcomes'] = {'608ZZ/OK/NONE': 59, '608ZZ/NG/NONE': 1}
    if fault == 'short':
        rows.pop()
    if fault == 'profile':
        start['profile']['dds_sha256'] = '7'*64
    if fault == 'latency':
        rows[0]['over_500_ms'] = 1
    if fault == 'stage':
        del start['stage']
    if fault == 'warmup':
        start['warmup_sha256'] = '2'*64
    if fault in ('source', 'model'):
        start[fault] = 'f'*64 if fault == 'model' else list(reversed(start['source']))
    if fault == 'limit':
        samples[70]['rmem_max'] = 212992
    if fault == 'THP':
        samples[4]['AnonHugePages'] = 2048
    if fault == 'incomplete':
        samples = samples[:-5]
    log = '\n'.join(json.dumps(x) for x in [start, *rows])
    done = dict(exit_code=int(fault == 'exit'), stdout_sha=sha256(log.encode()).hexdigest())
    reclaim = dict(initial={}, before=dict(rss_kib=1054), after_gc=dict(rss_kib=1053),
                   after_trim=dict(rss_kib=1000))
    (folder/(tag+'.log')).write_text(log+('\n' if fault == 'tamper' else ''))
    (folder/(tag+'-done.json')).write_text(json.dumps(done))
    (folder/(tag+'.json')).write_text(json.dumps(samples))
    (folder/(tag+'.stderr')).write_text(json.dumps(reclaim))
    if fault in ('memory_sha', 'stderr_sha'):
        done.update(memory_sha=sha256(json.dumps(samples).encode()).hexdigest(),
                    stderr_sha=sha256(json.dumps(reclaim).encode()).hexdigest())
        done[fault] = 'f'*64
        (folder/(tag+'-done.json')).write_text(json.dumps(done))


def test_paired_uses_final_drained_count_and_actual_denominator(tool, tmp_path):
    for tag in tool.CONDITIONS:
        fixture(tmp_path, tool, tag)
    result = tool.compare(tmp_path)
    assert result['delivery_and_inspection_passed']
    stats = result['normal']
    assert stats['receive_percent'] == stats['planned_percent'] == 100
    assert stats['gc_return_kib'] == 1 and stats['trim_return_kib'] == 53
    assert stats['last_six_minutes_kib'] == 6 and stats['rss_kib']['change'] == 25
    assert stats['thp_range_kib'] == [2048, 2048]
    assert result['process_only']['thp_range_kib'] == [0, 0]


def test_matched_warmup_is_identified_separately(tool, tmp_path):
    for tag in tool.CONDITIONS:
        fixture(tmp_path, tool, tag, 'warmup')
    assert tool.compare(tmp_path)['identity']['warmup_sha256'] == '2'*64


@pytest.mark.parametrize('issue', ['frame', 'skipped', 'pending', 'drop', 'slow', 'wrong'])
def test_delivery_and_inference_are_independent(tool, tmp_path, issue):
    fixture(tmp_path, tool, 'normal', issue)
    fixture(tmp_path, tool, 'process_only')
    result = tool.compare(tmp_path)
    assert not result['delivery_and_inspection_passed']
    data = result['normal']
    assert data['lossless_delivery'] == (issue in ('slow', 'wrong'))
    assert data['inspections_ok'] != data['lossless_delivery']
    assert data['skipped_source_ticks'] == int(issue == 'skipped')
    assert data['unpaired_at_snapshot'] == int(issue == 'frame')
    if issue == 'skipped':
        assert data['receive_percent'] == 100 > data['planned_percent']


@pytest.mark.parametrize('issue', ['source', 'model', 'limit', 'profile', 'THP',
                                   'duplicate', 'latency', 'stage', 'warmup', 'memory_sha', 'stderr_sha',
                                   'incomplete', 'tamper', 'short', 'exit'])
def test_incomparable_pair_is_not_a_result(tool, tmp_path, issue):
    fixture(tmp_path, tool, 'normal')
    fixture(tmp_path, tool, 'process_only', issue)
    with pytest.raises(ValueError):
        tool.compare(tmp_path)
