"""Holdout separation, scoring and bounded-load accounting without a GPU."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest


@pytest.fixture
def checks(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).parents[1]/'tools'))
    import unseen_scene
    import soak_report
    return unseen_scene, soak_report


def test_balanced_scenes_are_reproducible(checks):
    scene, _ = checks
    cases = scene.plan(813275)
    assert len(cases)==60 and cases == scene.plan(813275) and cases != scene.plan(987)
    assert len({tuple(c['camera_delta_m']) for c in cases}) == 60
    counts = Counter((c['part'], c['condition']) for c in cases)
    for kind in ('606ZZ','607ZZ','608ZZ'):
        assert [counts[kind,c] for c in ('clean','thin','stripe')] == [6,6,6]
    assert counts['DUMMY_608','clean'] == counts['DUMMY_608','stripe'] == 3


def test_score_keeps_holds_and_misses_and_rejects_missing_inputs(checks, tmp_path):
    scene, _ = checks
    rows = scene.plan(813275)
    for b in range(3):
        (tmp_path/f'b{b}').mkdir()
    predictions = {}
    for i,r in enumerate(rows):
        data = str(i).encode()
        (tmp_path/f"b{r['batch']}"/f"view-{r['index']}.png").write_bytes(data)
        verdict = {'clean':'NG','stripe':'OK','thin':'NONE'}[r['condition']]
        predictions[sha256(data).hexdigest()] = dict(part_type=r['part'], verdict=verdict,
                                                    fail_code='VIS_GLARE_FAIL' if verdict=='NONE' else 'NONE')
    (tmp_path/'plan.json').write_text(json.dumps(rows))
    results = tmp_path/'results.json'
    results.write_text(json.dumps(predictions))
    stats = scene.score(tmp_path,results)['summary']
    assert stats['clean']['false_ng'] == stats['stripe']['false_ok'] == stats['thin']['hold'] == 18
    assert sum(group['match'] for group in stats.values()) == 0
    predictions.popitem()
    results.write_text(json.dumps(predictions))
    with pytest.raises(ValueError,match='Incomplete'):
        scene.score(tmp_path,results)


def test_soak_window_and_missing_minutes(checks):
    _, report = checks
    rows = [dict(phase='start', minutes=9, socket_drops=10)]
    for i in range(1,10):
        rows.append(dict(minute=i,elapsed_s=60*i, sent=900*i,pairs=890*i, pending=2,
                         outcomes={'delivered':59,'COM_TIMEOUT':1}, socket_drops=10+20*i,
                         inspection_ms={'max':150},rss_kib=100+i,anon_kib=50,cuda_allocated=30,
                         cuda_reserved=40,fd=2,threads=4))
    stats = report.summarize(rows)
    assert stats['rss_kib']['change']==6 and stats['unpaired_at_snapshot']==90
    assert stats['outcomes']['COM_TIMEOUT']==9 and stats['socket_drop_delta']==180
    assert stats['over_500_ms'] is None and stats['minutes_over_500_ms']==0
    for row in rows[1:]:
        row['over_500_ms'] = 1
        row['inspection_ms']['max'] = 501
    assert report.summarize(rows)['over_500_ms']==9
    assert report.summarize(rows)['minutes_over_500_ms']==9
    with pytest.raises(ValueError):
        report.summarize(rows[:-1])
    rows[3]['pairs']=1
    with pytest.raises(ValueError):
        report.summarize(rows)


@pytest.mark.parametrize('conflict', ['none','remote','profile','rmw'])
def test_camera_profile_is_opt_in_and_local_only(conflict):
    script = Path(__file__).resolve().parents[1]/'tools/camera_local.bash'
    env = dict(ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
    env.update({'none':{}, 'remote':{'ROS_LOCALHOST_ONLY':'0'},
                'profile':{'CYCLONEDDS_URI':'existing'}, 'rmw':{'RMW_IMPLEMENTATION':'other'}}[conflict])
    result = subprocess.run(['bash', str(script), 'printenv', 'CYCLONEDDS_URI'], env=env,
                            text=True, capture_output=True, timeout=5)
    if conflict!='none':
        assert result.returncode == 2 and not result.stdout
        return
    assert result.returncode == 0
    domain = ET.fromstring(result.stdout).find('Domain')
    assert domain.find('General/FragmentSize') is not None
    assert domain.find('Internal/SynchronousDeliveryPriorityThreshold').text == '1'


def test_receive_buffer_profile_respects_kernel_limit():
    script = Path(__file__).resolve().parents[1]/'tools/camera_local.bash'
    env = dict(ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
    threshold = 8*1024**2
    limit = int(Path('/proc/sys/net/core/rmem_max').read_text())
    result = subprocess.run(['bash', str(script), '--buffer', 'printenv', 'CYCLONEDDS_URI'],
                            env=env, text=True, capture_output=True, timeout=5)
    if limit < threshold:
        assert result.returncode == 2 and not result.stdout
    else:
        assert result.returncode == 0
        item = ET.fromstring(result.stdout).find('Domain/Internal/SocketReceiveBufferSize')
        assert item.attrib == dict(min=f'{threshold}B', max=f'{threshold}B')
    missing = subprocess.run(['bash', str(script), '--buffer'], env=env, capture_output=True, timeout=5)
    assert missing.returncode == 2

@pytest.mark.parametrize('issue', ['none','lost','skip','short','source','profile','extra'])
def test_staged_load_rejects_incomparable_runs(checks, tmp_path, issue):
    _, report = checks
    for name in ('publish','receive','decode','save','inspect'):
        n = 30 if name=='inspect' else 1
        rows = [dict(phase='start', stage=name, minutes=n, planned=900*n, socket_drops=0,
                     rss_kib=100,publisher_rss_kib=101,
                     model='model',source=['a','b','c','d'],profile={'dds_sha256':'config'})]
        for i in range(1,n+1):
            rows.append(dict(minute=i,elapsed_s=i*60,sent=900*i,pairs=0 if name=='publish' else 900*i,
                             pending=0, outcomes={'ok':60},socket_drops=0,inspection_ms={'max':175},
                             rss_kib=100+i,publisher_rss_kib=101+i,anon_kib=12,fd=1,threads=2,
                             cuda_allocated=10,cuda_reserved=20,at_least_500_ms=0,over_500_ms=0,
                             fresh_ms={'max':100},vision_ms={'max':75}))
        if name=='inspect':
            if issue in ('lost','skip'):
                rows[-1]['pairs'] -= 1
            if issue=='skip':
                rows[-1]['sent'] -= 1
            if issue=='short':
                rows.pop()
            if issue=='source':
                rows[0]['source'][0] = 'changed'
            if issue=='profile':
                rows[0]['profile']['dds_sha256'] = 'different'
            if issue=='extra':
                rows[-1]['sent'] += 1
        (tmp_path/(name+'.log')).write_text('\n'.join(json.dumps(x) for x in rows))
        (tmp_path/(name+'.stderr')).write_text(json.dumps(dict(initial={},before=dict(rss_kib=130),
                    after_gc=dict(rss_kib=129),after_trim=dict(rss_kib=110))))
    if issue in ('short','source','profile','extra'):
        with pytest.raises(ValueError):
            report.compare_stages(tmp_path)
        return
    result = report.compare_stages(tmp_path)
    assert result['publish']['requests']==0 and result['publish']['unpaired_at_snapshot'] is None
    assert result['inspect']['lossless_delivery'] == (issue=='none')
    assert result['inspect']['skipped_source_ticks'] == int(issue=='skip')
    assert result['inspect']['unpaired_at_snapshot'] == int(issue=='lost')
    assert result['inspect']['trim_return_kib']==19
    assert result['inspect']['last_six_minutes_kib']==6
