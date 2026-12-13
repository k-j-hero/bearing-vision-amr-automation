"""Small CPU-only tests for offline memory accounting. No device or DDS."""
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import rclpy


@pytest.fixture
def profiler(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import profile_inspection_memory as tool
    monkeypatch.setattr(rclpy, 'init', lambda *a, **k: pytest.fail('Unexpected ROS init'))
    monkeypatch.setattr(rclpy, 'create_node', lambda *a, **k: pytest.fail('Unexpected ROS node'))
    return tool


@pytest.mark.parametrize('method, expected', [('sim_yolo_resampled', 1), ('sim_dummy_contrast', 0)])
def test_guard_decision_keeps_original_gpu_accounting(profiler, method, expected):
    result = SimpleNamespace(part_type='608ZZ', verdict='NG', fail_code='NONE')
    trace = dict(proposed_method=method, surface_method='sim_angular_mark')
    worker = SimpleNamespace(run=lambda *_: (result, None, trace))
    assert profiler.step('inspect', None, None, None, worker) == ('608ZZ/NG/NONE', expected)


def test_raw_replay_and_rotating_png_are_lossless(profiler):
    folder, output = Path('captures'), Path('logs/dev/save.frames')
    folder.mkdir()
    output.mkdir(parents=True)
    image = np.zeros((720, 1280, 3), np.uint8)
    for index in range(4):
        image[12, 42] = [index, 90, 130]
        assert cv2.imwrite(str(folder/f'{index}.png'), image)
    replay = profiler.Replay(folder)
    for index in range(5):
        assert profiler.cpu_step('save', replay, output) == ('save', 0)
        assert cv2.imread(str(output/f'frame-{index % 4}.png'))[12, 42].tolist() == [index % 4, 90, 130]
    frame, info = replay.read(fresh=True)
    assert (info.width, info.height) == replay.size and frame[12, 42].tolist() == [1, 90, 130]
    assert profiler.cpu_step('decode', replay, None) == ('decode', 0)
    assert len(list(output.iterdir())) == 4
    (folder/'0.png').write_bytes((folder/'1.png').read_bytes())
    with pytest.raises(ValueError, match='distinct'):
        profiler.Replay(folder)
    (folder/'1.png').unlink()
    with pytest.raises(ValueError, match='exactly four'):
        profiler.Replay(folder)


def test_process_counters_without_cuda_or_ros(profiler):
    sample = profiler.memory(None)
    assert sample['rss_kib'] > 0 and sample['anon_kib'] > 0
    assert sample['fd'] > 0 and sample['threads'] > 0
    assert sample['cuda_allocated'] is None and sample['cuda_reserved'] is None
    assert 0 <= sample['large_anon_dirty_kib'] <= sample['large_anon_rss_kib']


def test_smaps_filters_file_backed_small_and_guard_mappings(profiler):
    sample = []
    for head, size in [('100-a00 rw-p 0 00:00 0', 65536), ('200-f00 ---p 0 00:00 0', 65536),
                       ('300-c00 rw-p 0 00:01 100 /file', 65536), ('a00-b00 rw-p 0 00:00 0', 40)]:
        sample.extend([head, f'Size: {size} kB', 'Rss: 25 kB', 'Private_Dirty: 22 kB'])
    assert profiler.large_mappings(sample) == dict(large_anon_maps=1, large_anon_kib=65536,
                                                  large_anon_rss_kib=25, large_anon_dirty_kib=22)


def test_snapshots_survive_failure_and_warmup_is_excluded(profiler, monkeypatch):
    output = Path('logs/dev/trial.json')
    output.parent.mkdir(parents=True)
    calls = iter([('frame', 1)] * 64)

    def interrupt():
        try:
            return next(calls)
        except StopIteration:
            raise RuntimeError('stopped')

    monkeypatch.setattr(profiler, 'memory', lambda cuda: dict(rss_kib=123))
    with pytest.raises(RuntimeError, match='stopped'):
        profiler.measure('inspect', 120, 0, interrupt, None, output, {}, False)
    partial = json.loads(output.read_text())
    assert partial['completed'] == 60 and partial['complete'] is False
    assert partial['samples'][0]['outcomes'] == {'frame': 60}
    assert partial['samples'][0]['active'] == 60
    with pytest.raises(ValueError, match='No usable'):
        profiler.measure('inspect', 60, 0, lambda: ('empty', 0), None, output, {}, False)


@pytest.mark.parametrize('stage', ['decode', 'save', 'geometry', 'inspect'])
def test_isolated_stage_with_fake_clock_and_worker(profiler, monkeypatch, stage):
    clock = [0.]
    monkeypatch.setattr(profiler, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(profiler, 'sleep', lambda seconds: clock.__setitem__(0, clock[0]+seconds))
    monkeypatch.setattr(profiler, 'memory', lambda cuda: dict(rss_kib=123))
    monkeypatch.setattr(profiler, 'Replay', lambda folder: SimpleNamespace(source=list('abcd'), size=(1280,720)))
    model = Path('fixture.pt')
    model.write_bytes(b'only a fixture')
    Path('SHA256SUMS').write_text(sha256(model.read_bytes()).hexdigest()+'  fixture.pt\n')
    output = Path('logs/dev')/f'{stage}.json'
    worker = SimpleNamespace(run=lambda camera, start: (
        SimpleNamespace(fail_code='NONE', part_type='608ZZ', verdict='OK'),
        None, {'surface_method': 'sim_yolo'}))
    if stage == 'inspect':
        monkeypatch.setattr(profiler, 'gpu_worker', lambda pool, path: (worker, None))
    else:
        monkeypatch.setattr(profiler, 'gpu_worker', lambda *args: pytest.fail('Unexpected GPU init'))
    monkeypatch.setattr(profiler, 'cpu_step', lambda kind, *args: (kind, int(kind == 'geometry')))
    profiler.run(Path('frames'), output, stage=stage, count=120, rate=1, model=model)
    result = json.loads(output.read_text())
    assert result['complete'] and result['completed'] == 120
    assert [s['elapsed_s'] for s in result['samples']] == [60., 120.]
    assert [s['active'] for s in result['samples']] == [60 if stage in ('geometry','inspect') else 0]*2
    assert output.with_suffix('.frames').exists() == (stage == 'save')
    with pytest.raises(ValueError, match='new dev_test'):
        profiler.run(Path('frames'), output, stage=stage, count=120, rate=1, model=model)


@pytest.mark.parametrize('stage,count,rate', [('save', -60, 0), ('decode', 0, 0), ('geometry', 61, 1),
                                              ('inspect', 60, 2), ('other', 60, 0)])
def test_invalid_cli_and_protected_outputs(profiler, stage, count, rate):
    with pytest.raises(ValueError, match='positive multiples'):
        profiler.run(Path(), Path('logs/dev/out.json'), stage=stage, count=count, rate=rate, model=Path())
    with pytest.raises(ValueError, match='logs/dev'):
        profiler.run(Path(), Path('logs/exp/out.json'), stage='decode', count=60, rate=0, model=Path())
