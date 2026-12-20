"""Temporary synthetic files only. No ROS initialization, motor, camera or model loads."""
from copy import deepcopy
from dataclasses import asdict
import json
from pathlib import Path

import pytest
import yaml

from bearing_workcell import field_arm, field_host, field_routes, field_runtime
from bearing_workcell.field_vision import LABELS, digest, survey_digest
from bearing_workcell.settings import ARM, CFG
from route_examples import example, print_report


@pytest.fixture
def bundle(tmp_path, monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail('Offline checks must not load a model, open a device or serve ROS')

    monkeypatch.setattr(field_host, 'serve', forbidden)
    monkeypatch.setattr(field_arm._Bus, 'open', forbidden)
    monkeypatch.setattr(field_runtime, 'D435i', forbidden)
    monkeypatch.setattr(field_runtime, 'Detector', forbidden)
    monkeypatch.chdir(tmp_path)
    base = deepcopy(CFG)
    try:
        field_host.main(['template', 'site'])
        root = Path('site')
        config = yaml.safe_load((root/'config.yaml').read_text())
        config['system']['mode'] = 'real'
        (root/'config.yaml').write_text(yaml.safe_dump(config))
        survey, routes, axes = example()
        survey.update(status='candidate_only', serial='SYNTHETIC-NONEXISTENT')
        survey['vision']['bearing_height_m'] = config['vision']['bearing_height_m']
        tray = print_report(survey)
        del survey['print_fit']
        (root/'weights.pt').write_bytes(b'Test sentinel. This file is not a model.')
        evaluation = dict(source='d435i', sha256=digest(root/'weights.pt'), survey_sha256=survey_digest(survey),
                          manifest_sha256='1'*64, samples_sha256='2'*64, od_uncertainty_mm=.1,
                          accuracy=.99, bearing_accuracy=.99, wrong_size_rate=.01, similar_confusion_rate=.01,
                          ng_missed_as_ok=0, empty_false_detections=0, ap50=dict.fromkeys(LABELS, .95),
                          val_ap50=dict.fromkeys(LABELS, .94))
        data = dict(survey=survey, tray=tray, axes={k: asdict(a) for k, a in zip(ARM, axes)},
                    evaluation=evaluation, permit=dict(chip='/dev/gpiochip99999', offset=99999, active_level=1),
                    taught=[asdict(r) for r in routes.values()])
        for name, value in data.items():
            (root/(name+'.json')).write_text(json.dumps(value))
        Path('logs/dev').mkdir(parents=True)
        files = {k: 'site/'+k+'.json' for k in data}
        files.update(weights='site/weights.pt', routes='logs/dev/routes.json', config='site/config.yaml')
        common = ['--config', files['config'], '--axes', files['axes'], '--tray', files['tray'],
                  '--survey', files['survey']]
        assert field_routes.main(['prepare', *common, '--taught', files['taught'], '--out', files['routes']]) == 0
        assert field_routes.main(['check', *common, '--routes', files['routes']]) == 0
        candidate = root/'candidate.json'
        build = ['prepare', '--place-uncertainty-m', '.0001', '--out', str(candidate)]
        for key in (*field_host.FILES, 'permit', 'config'):
            build.extend(('--'+key, files[key]))
        assert field_host.main(build) == 0
        yield candidate, files
    finally:
        # activate() mutates these dictionaries in place to preserve module aliases.
        for key, values in base.items():
            CFG[key].clear()
            CFG[key].update(values)


def _check(candidate, files):
    return field_host.main(['check', '--config', files['config'], '--manifest', str(candidate),
                            '--approved-sha256', digest(candidate)])


def test_full_temp_review_and_invalidation(bundle, capsys):
    candidate, files = bundle
    doc = json.loads(candidate.read_text())
    assert doc['status'] == 'candidate_only' and not doc['reviewer']
    assert _check(candidate, files) == 2
    assert 'Commissioning record missing' in capsys.readouterr().err
    # Simulate the review transition in a temporary unit test only.
    doc.update(reviewer='AUTOMATED TEST ONLY', status='commissioned')
    candidate.write_text(json.dumps(doc))
    assert _check(candidate, files) == 0
    report = json.loads(capsys.readouterr().out)
    assert report['motion_enabled'] is False and report['axes'] == 6 and report['routes'] == 39
    _, routes, axes, weights, checksum = field_runtime.load_manifest(candidate, digest(candidate))
    assert len(axes) == 6 and len(routes) == 39 and digest(weights) == checksum
    for name in field_host.FILES:
        path = Path(files[name])
        raw = path.read_bytes()
        path.write_bytes(raw+b' ')
        assert _check(candidate, files) == 2
        assert 'Changed input: '+name in capsys.readouterr().err
        path.write_bytes(raw)
    with pytest.raises(ValueError, match='manifest changed'):
        field_runtime.load_manifest(candidate, 'invalid')


@pytest.mark.parametrize('fault', ['jaw', 'ng_missing', 'stale_tray', 'rehearsal', 'bad_evaluation'])
def test_rehashed_invalid_approval_is_rejected(bundle, capsys, fault):
    candidate, files = bundle
    doc = json.loads(candidate.read_text())
    doc.update(reviewer='AUTOMATED TEST ONLY', status='commissioned')
    key = 'evaluation' if fault in ('rehearsal', 'bad_evaluation') else 'routes'
    path = Path(files[key])
    data = json.loads(path.read_text())
    if fault == 'jaw':
        steps = dict(data['routes'][0]['steps'])
        steps['RELEASE'][0] += .004
    elif fault == 'ng_missing':
        data['routes'] = [row for row in data['routes'] if row['slot'] != 'NG_ZONE']
    elif fault == 'stale_tray':
        data['tray_sha256'] = '0'*64
    elif fault == 'rehearsal':
        data['source'] = 'rehearsal'
    elif fault == 'bad_evaluation':
        data['ng_missed_as_ok'] = 1
    path.write_text(json.dumps(data))
    doc[key]['sha256'] = digest(path)
    candidate.write_text(json.dumps(doc))
    assert _check(candidate, files) == 2
    assert 'Field operation blocked' in capsys.readouterr().err
