"""Pure synthetic regression tests. No captured inputs, model, ROS graph or hardware."""
from collections import Counter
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
    import vision_stress
    return vision_stress


def scene(tool):
    info = SimpleNamespace(width=1280, height=720, k=[940., 0, 640, 0, 940., 360, 0, 0, 1],
                           d=[0.]*5, distortion_model='plumb_bob')
    row = dict(batch=0, index=3, part='606ZZ', condition='clean', shift_m=[.0004, -.0011],
               camera_delta_m=[.002, -.003, .008], yaw_rad=-2.34)
    image = np.full((info.height, info.width, 3), 25, np.uint8)
    centre, radius, _ = tool.geometry(info, row)
    cv2.circle(image, tuple(centre), round(radius), (135, 145, 153), -1)
    cv2.circle(image, tuple(centre), round(radius*.36), (25,)*3, -1)
    return image, info, row


def test_plan_is_balanced_and_complete(tool):
    from unseen_scene import plan
    rows = plan(516)
    tool.validate(rows)
    with pytest.raises(ValueError, match='distinct'):
        tool.validate(rows[:-1] + [rows[0]])
    rows[1]['part'] = 'UNKNOWN'
    with pytest.raises(ValueError, match='distribution'):
        tool.validate(rows)


def test_perturbations_are_paired_and_deterministic(tool):
    image, info, row = scene(tool)
    original = image.copy()
    counts = Counter()
    first = {}
    for group, name, frame in tool.cases(image, info, row):
        counts[group] += 1
        assert frame.shape == original.shape and frame.dtype == np.uint8
        first[name] = sha256(memoryview(frame)).hexdigest()
        if name == 'original':
            assert np.array_equal(frame, original)
        if name == 'empty_100pct':
            assert (frame == 25).all()
        if group == 'novel':
            (u, v), radius, _ = tool.geometry(info, row)
            y, x = np.nonzero(np.any(frame != original, axis=2))
            r = np.hypot(x-u, y-v)/radius
            assert len(x) > 0 and r.min() >= .5 and r.max() <= .85
        if group == 'blocked' and name.startswith('offset'):
            y, x = np.nonzero(frame[..., 0] > 50)
            (_, v), _, scale = tool.geometry(info, row)
            assert abs(y.mean()-v)/scale > tool.BENCH['pick_tolerance_m']
    assert counts == dict(baseline=1, degraded=18, empty=3, blocked=4, novel=12)
    assert len(first) == len(set(first.values())) == sum(counts.values())
    assert np.array_equal(image, original)
    repeated = {name: sha256(memoryview(im)).hexdigest() for _, name, im in tool.cases(image, info, row)}
    assert repeated == first


@pytest.mark.parametrize('part,condition', [('DUMMY_608', 'clean'), ('607ZZ', 'thin'), ('608ZZ', 'stripe')])
def test_no_novel_effect_on_dummy_or_existing_mark(tool, part, condition):
    image, info, row = scene(tool)
    row.update(part=part, condition=condition)
    assert not any(group == 'novel' for group, _, _ in tool.cases(image, info, row))


def test_scores_separate_errors_controls_and_unlabelled_probes(tool):
    def sample(group, observed, code='NONE', part='606ZZ', truth='clean', z=0.):
        return dict(family=group, case=group, source_sha256='example', part='606ZZ', condition=truth,
                    observed=dict(verdict=observed, fail_code=code, part_type=part, step_ms=25,
                                  pick_x_m=0., pick_y_m=0., pick_z_m=z))
    probes = [sample('baseline', 'OK'), sample('degraded', 'OK', truth='stripe'),
              sample('degraded', 'NG', part='607ZZ'), sample('degraded', 'NONE', 'CAL_MARKER_MISS', 'UNKNOWN'),
              sample('empty', 'NONE', part='UNKNOWN'), sample('blocked', 'NONE', 'VIS_GLARE_FAIL', z=.02),
              sample('novel', 'OK'), sample('novel', 'NG'), sample('novel', 'NONE', 'VIS_GLARE_FAIL')]
    stats = tool.summarize(probes)['family']
    assert stats['baseline']['match'] == 1
    degraded = stats['degraded']
    assert degraded['expected_ng'] == degraded['false_ok'] == degraded['false_ng'] == 1
    assert degraded['wrong_type'] == degraded['unknown_type'] == degraded['hold'] == 1
    assert stats['empty']['match'] == stats['empty']['no_part'] == 1
    assert stats['blocked']['unsafe_output'] == 1 and not stats['blocked']['match']
    assert stats['novel']['ok_to_ng'] == stats['novel']['ok_to_ok'] == stats['novel']['ok_to_hold'] == 1
    assert 'match' not in stats['novel'] and 'false_ok' not in stats['novel']
    probes[0] = sample('baseline', 'NG')
    assert tool.summarize(probes)['family']['novel']['paired_clean_ok'] == 0
    probes[0]['observed']['step_ms'] = tool.INSPECT_TARGET_MS
    assert tool.metrics(probes[0])['over_target'] == 1


def test_camera_input_excludes_labels_and_rejects_tamper(tool, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    path = tmp_path/'logs/dev/fake/view-3.png'
    path.parent.mkdir(parents=True)
    image, info, row = scene(tool)
    assert cv2.imwrite(str(path), image)
    meta = dict(**vars(info), **row, sha256=sha256(path.read_bytes()).hexdigest())
    path.with_suffix('.json').write_text(json.dumps(meta))
    decoded, camera, digest = tool.source(path)
    assert np.array_equal(decoded, image) and meta['sha256'] == digest
    assert vars(camera) == vars(info)
    path.write_bytes(b'corrupted')
    with pytest.raises(ValueError, match='checksum'):
        tool.source(path)


def test_replay_contract_with_stubbed_detector(tool, tmp_path, monkeypatch):
    from bearing_workcell.inspection import Inspection
    from unseen_scene import plan
    monkeypatch.chdir(tmp_path)
    folder = tmp_path/'logs/dev/stub'
    folder.mkdir(parents=True)
    (folder/'plan.json').write_text(json.dumps(plan(45)))
    weights = tmp_path/'stub.pt'
    weights.write_bytes(b'stub')
    checksums = tmp_path/'SHA256SUMS'
    checksums.write_text('bad checksum')
    with pytest.raises(ValueError, match='weights'):
        tool.replay(folder, weights)
    checksums.write_text(sha256(weights.read_bytes()).hexdigest()+'  stub.pt')
    stub = object()
    info = object()
    image = np.zeros((2, 3, 3), np.uint8)

    def fake_inspect(frame, camera, classifier, trace):
        assert classifier is stub and camera is info
        trace.update(roi=frame, candidates=[(1, .89)])
        return Inspection(part_type='607ZZ', verdict='NG')

    monkeypatch.setattr(tool, 'source', lambda p: (image, info, str(p)))
    monkeypatch.setattr(tool, 'SimulationModel', lambda path: stub)
    monkeypatch.setattr(tool, 'cases', lambda frame, *args: [('baseline', 'original', frame)])
    monkeypatch.setattr(tool, 'inspect', fake_inspect)
    report = tool.replay(folder, weights)
    assert report['sources'] == 60 and report['unique_inputs'] == 1
    assert report['summary']['family']['baseline']['match'] == 12
    assert report['samples'][0]['trace'] == {'candidates': [(1, .89)]}
    json.dumps(report, allow_nan=False)
    monkeypatch.setattr(tool, 'source', lambda p: (image, info, 'same'))
    with pytest.raises(ValueError, match='Repeated'):
        tool.replay(folder, weights)
