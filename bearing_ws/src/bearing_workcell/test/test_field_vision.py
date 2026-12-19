"""Synthetic geometry and stub detector tests. No hardware, training, or field metrics."""
import json
from pathlib import Path
from runpy import run_path
import sys
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest
import yaml

from bearing_workcell import field_calibration as fc
from bearing_workcell import field_dataset as ds
from bearing_workcell import field_vision as fv
from bearing_workcell.calibration import CalibrationError
from bearing_workcell.inspection import Inspection


@pytest.fixture
def fixture():
    scene = run_path(str(Path(__file__).with_name('test_field_calibration.py')))['scene']
    bgr, info, m, project = scene()
    survey = fc.calibrate(bgr, info, m)
    survey['serial'] = 'synthetic-test'
    pose = fv.checked_pose(bgr, info, survey['serial'], survey)
    pick = survey['workspace_offsets_m']['conveyor_pick_zone']
    return bgr, info, pose, pick, survey


@pytest.mark.parametrize('fault', ['height', 'frame', 'serial', 'model', 'd', 'k', 'shift', 'missing'])
def test_rejects_mismatched_calibration(fault, fixture):
    bgr, info, _, _, survey = fixture
    ref = survey['camera']
    if fault == 'height':
        ref['height'] = 1
    elif fault == 'frame':
        ref['frame_id'] = 'other'
    elif fault == 'serial':
        survey['serial'] = 'other'
    elif fault == 'model':
        ref['distortion_model'] = 'other'
    elif fault == 'd':
        ref['d'][3] = .01
    elif fault == 'k':
        ref['k'][0] *= 1.02
    elif fault == 'shift':
        survey['marker_pixels'][0][1] += 8
    else:
        del survey['marker']
    with pytest.raises(CalibrationError):
        fv.checked_pose(bgr, info, 'synthetic-test', survey)


def _detect(label, *, score=.93, box=(.5, .5, .5, .5)):
    return label, score, list(box)


@pytest.mark.parametrize('objects,expected', [
    ([], 'HOLD'), ([_detect('607ZZ')], 'HOLD'), ([_detect('unknown')], 'HOLD'),
    ([_detect('608ZZ'), _detect('NG')], 'HOLD'),
    ([_detect('608ZZ', score=.01)], 'HOLD'), ([_detect('NG', score=float('nan'))], 'HOLD'),
    ([_detect('608ZZ', box=(.2, .5, .9, .9))], 'HOLD'),
    ([_detect('NG', box=(.05, .05, .1, .1))], 'HOLD'),
    ([_detect('608ZZ', box=(.5, .5, .6, float('nan')))], 'HOLD'),
    ([_detect('NG')], 'NG'), ([_detect('608ZZ')], '608ZZ'), ([_detect('DUMMY_608')], 'DUMMY_608')
])
def test_actual_opencv_outline_with_detector_double(fixture, objects, expected):
    bgr, _, pose, pick, survey = fixture
    # Stop centred on the reference plane. The injected detector cannot supply geometry.
    mid = np.array(pick)+[0., 0., .00345]
    centre = tuple(np.rint(pose.project(mid)).astype(int))
    scale = pose.scale_at(mid)
    bgr[:] = 10
    cv2.circle(bgr, centre, round(.01095*scale), (167, 169, 170), -1)
    cv2.circle(bgr, centre, round(.004*scale), (10, 10, 10), -1)
    trace = dict(pick_top_z_m=survey['pick_top_z_m'])
    answer = fv.inspect_field(bgr, pose, pick, lambda _: objects, .15, trace)
    if expected == 'HOLD':
        assert answer.fail_code == 'VIS_GLARE_FAIL' and answer.verdict == 'NONE'
        assert answer.pick_x_m == answer.pick_y_m == answer.pick_z_m == 0
    else:
        assert answer.fail_code == 'NONE'
        assert answer.verdict == ('NG' if expected == 'NG' else 'OK')
        assert answer.part_type == ('608ZZ' if expected == 'NG' else expected)
        assert answer.pick_z_m == survey['pick_top_z_m'][answer.part_type]


def test_cross_check_empty_and_od_boundary(fixture, monkeypatch):
    bgr, _, pose, pick, survey = fixture
    bgr[:] = 10
    detector = lambda _: [_detect('608ZZ')]
    assert fv.inspect_field(bgr, pose, pick, detector, .1, {}).fail_code == 'VIS_GLARE_FAIL'
    empty = fv.inspect_field(bgr, pose, pick, lambda _: [], .1, {})
    assert empty == Inspection()
    for invalid in (True, 0., float('nan'), -1.):
        with pytest.raises(CalibrationError):
            fv.inspect_field(bgr, pose, pick, detector, invalid, {})

    def near_cutoff(bgr, pose, trace, *, field_pick):
        trace['measured_od_mm'] = fv.P['diameter_607_range_m'][1]*1000 + .1
        return Inspection('608ZZ', 'NONE', 0., *pick[:2], pick[2]+.0069), bgr

    monkeypatch.setattr(fv, 'measure_ring', near_cutoff)
    trace = {}
    answer = fv.inspect_field(bgr, pose, pick, detector, .1, trace)
    assert trace['hold_reason'] == 'od_uncertain' and answer.pick_x_m == 0.


def test_capture_uses_camera_serial_and_restores_header(fixture, monkeypatch, tmp_path):
    bgr, info, pose, pick, survey = fixture
    monkeypatch.chdir(tmp_path)
    frame = NS(serial=survey['serial'], bgr_info=lambda: (bgr, info))
    checked = []

    class Owner:
        def __enter__(self):
            return self
        def __exit__(self, *args):
            pass
        def capture(self):
            return frame
        def check(self, value):
            checked.append(value)

    monkeypatch.setattr(ds.D435i, 'from_team_config', lambda serial: Owner())
    path = ds.capture(survey['serial'], 'piece1', 'day1', survey)
    assert checked == [frame]
    saved, source, roi, restored = ds._load(path)
    assert np.array_equal(bgr, source) and np.array_equal(roi, fv.crop(bgr, pose, pick))
    np.testing.assert_allclose(restored.origin, pose.origin)
    saved['camera']['frame_id'] = 'wrong'
    (path/'frame.json').write_text(json.dumps(saved))
    with pytest.raises(CalibrationError):
        ds._load(path)


@pytest.mark.parametrize('name,box', [('UNKNOWN', [.5]*4), ('NG', [0., .5, .3, .3]),
                                      ('608ZZ', [.5, .5, 0., .4]), ('EMPTY', [.5]*4),
                                      ('607ZZ', [float('nan')]*4), ('DUMMY_608', [True]*4)])
def test_label_rejects_invalid_annotation(name, box):
    with pytest.raises(ValueError):
        ds.label_line(name, box)


def test_training_input_groups_and_scoring_are_bound_to_the_same_manifest(fixture, monkeypatch, tmp_path):
    bgr, info, pose, pick, survey = fixture
    monkeypatch.chdir(tmp_path)
    for name in ('YOLO_AUTOINSTALL', 'YOLO_OFFLINE', 'YOLO_CONFIG_DIR'):
        monkeypatch.setenv(name, 'test')
    d = Path('logs/dev')
    manifest = d/'manifest.json'
    rows = []
    u, v = np.rint(pose.project(pick)).astype(int)
    for split in ('train', 'val', 'test'):
        for label in (*fv.LABELS, 'EMPTY'):
            idx = len(rows)
            folder = d/f'specimen-{idx}'
            folder.mkdir(parents=True)
            source = bgr.copy()
            source[v, u] = idx
            for kind, image in [('source', source), ('roi', fv.crop(source, pose, pick))]:
                assert cv2.imwrite(str(folder/(kind+'.png')), image)
            frame = dict(camera=dict(survey['camera'], stamp_ns=100+idx),
                         serial=survey['serial'], piece=f'id{idx}', session=split,
                         source_sha256=fv.digest(folder/'source.png'),
                         roi_sha256=fv.digest(folder/'roi.png'), survey=survey)
            (folder/'frame.json').write_text(json.dumps(frame))
            row = dict(label=label, sample=str(folder), split=split,
                       box=[] if label == 'EMPTY' else [.5]*4)
            if label == 'NG':
                row['part_type'] = '606ZZ'
            rows.append(row)
    manifest.write_text(json.dumps(rows))
    # Replace the ML library. All artifacts live in pytest's temporary directory.
    class Model:
        def train(self, **options):
            data = yaml.safe_load(Path(options['data']).read_text())
            assert data['names'] == list(fv.LABELS) and not options['pretrained']
            path = Path(options['project'])/'fit/weights/best.pt'
            path.parent.mkdir(parents=True)
            path.write_bytes(b'test double')
            self.trainer = NS(best=path)
        def val(self, **options):
            assert options['split'] in ('val', 'test')
            return NS(box=NS(ap_class_index=[4, 3, 2, 1, 0], ap50=[0.]*5))

    monkeypatch.setitem(sys.modules, 'ultralytics', NS(YOLO=lambda name: Model()))
    monkeypatch.setattr(ds, '_offline', lambda _: 'test-double')
    train = ds.train(manifest, 1, 1)
    record = json.loads((train/'training.json').read_text())
    weights = Path(record['weights'])
    monkeypatch.setattr(ds, 'Detector', lambda *args: NS(model=Model()))
    monkeypatch.setattr(ds, 'inspect_field', lambda *args: Inspection('608ZZ', 'NG'))
    report = ds.score(manifest, weights, record['sha256'], .1)
    result = json.loads((report/'test.json').read_text())
    assert result['ng_wrong_size'] == 1 and result['correct'] == 0
    assert result['empty_false_detections'] == 1
    assert result['similar_confusion'] == 3 and result['similar_count'] == 4
    assert result['bearing_accuracy'] == 0 and result['ng_missed_as_ok'] == 0
    assert set(result['val_ap50']) == set(fv.LABELS)
    assert 'source' in result['failed_checks'] and result['source'] == 'unverified'
    assert result['observations_sha256'] == fv.digest(report/'observations.json')
    assert result['survey_sha256'] == fv.survey_digest(survey)
    weights.write_bytes(b'changed')
    with pytest.raises(ValueError, match='checkpoint'):
        ds.score(manifest, weights, record['sha256'], .1)
    weights.write_bytes(b'test double')
    assert len(json.loads((report/'observations.json').read_text())) == 6
    assert len(list((train/'labels/test').glob('*.txt'))) == 6
    manifest.write_text(json.dumps(rows[::-1]))
    with pytest.raises(ValueError, match='split'):
        ds.score(manifest, weights, record['sha256'], .1)
    for key, value in [('piece', ' ID0 '), ('session', ' train ')]:
        meta = Path(rows[6]['sample'])/'frame.json'
        saved = meta.read_text()
        meta.write_text(json.dumps(dict(json.loads(saved), **{key: value})))
        manifest.write_text(json.dumps(rows))
        with pytest.raises(ValueError, match='Leaking'):
            ds.prepare(manifest)
        meta.write_text(saved)
    for bad in ([rows[0], rows[0]], rows[:1], [dict(rows[4], part_type='NG')]):
        manifest.write_text(json.dumps(bad))
        with pytest.raises(ValueError):
            ds.prepare(manifest)
    meta = Path(rows[4]['sample'])/'frame.json'
    meta.write_text(json.dumps(dict(json.loads(meta.read_text()), piece='ID0')))
    manifest.write_text(json.dumps(rows))
    with pytest.raises(ValueError, match='inconsistent sizes'):
        ds.prepare(manifest)


def test_detector_rejects_mock_and_incompatible_classes(tmp_path, monkeypatch):
    path = tmp_path/'test.pt'
    path.write_bytes(b'stub')
    monkeypatch.setitem(sys.modules, 'ultralytics', NS(YOLO=lambda *a, **k: NS(task='detect', names={})))
    with pytest.raises(ValueError, match='SHA256'):
        fv.Detector(path, 'bad')
    with pytest.raises(ValueError, match='class order'):
        fv.Detector(path, fv.digest(path))


def test_synthetic_rehearsal_and_reviewed_boxes_are_separate_from_field(tmp_path, monkeypatch):
    from bearing_workcell.field_rehearsal import generate
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(ds.D435i, 'from_team_config', lambda **kwargs: pytest.fail('camera requested'))
    manifest = generate(1219)
    rows = json.loads(manifest.read_text())
    groups = {split: [r['sample'] for r in rows if r['split'] == split] for split in ds.SPLITS}
    draft = ds.draft(**groups)
    proposals = json.loads(draft.read_text())
    assert all(r['label'] is None for r in proposals)
    with pytest.raises(ValueError, match='labelled'):
        ds.prepare(draft)
    for expected, proposed in zip(rows, proposals, strict=True):
        assert expected['sample'] == proposed['sample']
        proposed['label'] = expected['label']
        if expected['label'] == 'NG':
            proposed['part_type'] = expected['part_type']
        np.testing.assert_allclose(proposed['box'], expected['box'], atol=.025)
    draft.write_text(json.dumps(proposals))
    folder = ds.prepare(draft)
    assert yaml.safe_load((folder/'data.yaml').read_text())['names'] == list(fv.REHEARSAL_LABELS)
    staged = json.loads((folder/'dataset.json').read_text())
    assert staged['source'] == 'synthetic'
    assert staged['manifest_sha256'] == fv.digest(draft)
    assert staged['counts'] == {k: dict.fromkeys((*fv.LABELS, 'EMPTY'), 1) for k in ds.SPLITS}
    frame_path = Path(rows[1]['sample'])/'frame.json'
    data = json.loads(frame_path.read_text())
    data['survey']['measurement_uncertainty_m'] += 1e-6
    frame_path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='Capture changed'):
        ds.prepare(draft)
    with pytest.raises(ValueError, match='Mixed'):
        ds.prepare(manifest)
    data['source'] = 'd435i'
    frame_path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='config'):
        ds.prepare(manifest)


def test_even_renamed_rehearsal_weights_are_rejected(tmp_path, monkeypatch):
    path = tmp_path/'best.pt'
    path.write_bytes(b'test')
    fake = NS(task='detect', names=dict(enumerate(fv.REHEARSAL_LABELS)))
    monkeypatch.setitem(sys.modules, 'ultralytics', NS(YOLO=lambda *a, **kw: fake))
    assert ds._RehearsalDetector(path, fv.digest(path)).model == fake
    with pytest.raises(ValueError, match='class order'):
        fv.Detector(path, fv.digest(path))


@pytest.mark.parametrize('key,value', [
    ('accuracy', .949), ('bearing_accuracy', True), ('ng_missed_as_ok', 1),
    ('empty_false_detections', False), ('wrong_size_rate', .03), ('similar_confusion_rate', -.001),
    ('od_uncertainty_mm', float('nan')), ('od_uncertainty_mm', 0), ('source', 'synthetic'),
    ('source', 'unverified'), ('sha256', '0'*64), ('samples_sha256', ''),
    ('manifest_sha256', 'j'*64), ('survey_sha256', 'a'*64),
    ('ap50', dict.fromkeys(fv.LABELS, .899)), ('val_ap50', {}), ('ap50', None),
])
def test_field_eligibility_rechecks_metrics_and_provenance(key, value):
    survey = {'serial': 'controlled-fixture', 'camera': {'frame_id': 'sample'}}
    weights = 'c'*64
    report = dict(source='d435i', sha256=weights, accuracy=.95, bearing_accuracy=.95,
                  od_uncertainty_mm=.1, wrong_size_rate=.029, similar_confusion_rate=.029,
                  ng_missed_as_ok=0, empty_false_detections=0, val_ap50=dict.fromkeys(fv.LABELS, .9),
                  ap50=dict.fromkeys(fv.LABELS, .9), manifest_sha256='b'*64, samples_sha256='d'*64,
                  survey_sha256=fv.survey_digest(survey))
    fv.validate_evaluation(report, weights, survey)
    with pytest.raises(ValueError, match='survey'):
        fv.validate_evaluation(report, weights, dict(survey, serial='other'))
    with pytest.raises(ValueError, match='source'):
        fv.validate_evaluation(report, weights, dict(survey, rehearsal=True))
    report[key] = value
    with pytest.raises(ValueError, match='not accepted'):
        fv.validate_evaluation(report, weights, survey)


@pytest.mark.parametrize('limit', [None, 0., -1., float('nan'), float('inf'), True])
def test_score_requires_measured_uncertainty_before_loading_anything(limit):
    with pytest.raises(ValueError, match='OD error'):
        ds.score(None, None, None, limit)


def test_capture_cli_uses_reviewed_config_before_camera(tmp_path, monkeypatch):
    from copy import deepcopy
    from bearing_workcell import field_host
    monkeypatch.chdir(tmp_path)
    root = Path('logs/dev')
    root.mkdir(parents=True)
    settings = deepcopy(ds.CFG)
    settings['system']['mode'] = 'real'
    settings['workspace_offsets_m']['conveyor_pick_zone'][0] += .001
    config = root/'site.yaml'
    config.write_text(yaml.safe_dump(settings))
    survey = root/'survey.json'
    survey.write_text(json.dumps(dict(workspace_offsets_m=settings['workspace_offsets_m'])))
    # Keep activation local to this test; all device access is replaced.
    cfg = deepcopy(ds.CFG)
    cfg['system']['mode'] = 'sim'
    monkeypatch.setattr(field_host, 'CFG', cfg)
    monkeypatch.setattr(ds, 'CFG', cfg)
    monkeypatch.setattr(ds, 'OFFSETS', cfg['workspace_offsets_m'])
    calls = []
    monkeypatch.setattr(ds, 'capture', lambda **kw: calls.append(kw))
    argv = ['capture', '--serial', 'test', '--survey', str(survey), '--piece', 'one', '--session', 'a']
    monkeypatch.setattr(sys, 'argv', ['field_dataset', *argv])
    with pytest.raises(SystemExit):
        ds.main()
    assert not calls
    monkeypatch.setattr(sys, 'argv', ['field_dataset', '--config', str(config), *argv])
    ds.main()
    assert len(calls) == 1 and cfg['system']['mode'] == 'real'
    assert cfg['workspace_offsets_m'] == settings['workspace_offsets_m']
