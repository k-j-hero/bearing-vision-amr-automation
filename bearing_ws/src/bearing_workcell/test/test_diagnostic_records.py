"""Part A's private evidence must not become a second production logger."""
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace
from time import monotonic

import pytest

from bearing_workcell.evidence import DiagnosticSeries, dev_path, dump, new_run, read_records
from bearing_workcell.report import paired_rows, trial
from bearing_workcell.settings import CFG
from bearing_workcell.trial import Trial


@pytest.fixture
def project(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    (tmp_path/'logs/exp').mkdir(parents=True)
    return tmp_path


@pytest.mark.parametrize('setting, value', [('exp_tag', 'baseline_sim'), ('log_dir', 'logs/exp')])
def test_reject_production_settings(project, monkeypatch, setting, value):
    monkeypatch.setitem(CFG['system'], setting, value)
    with pytest.raises(ValueError, match='dev_test'):
        new_run(project, 'trial')
    with pytest.raises(ValueError, match='dev_test'):
        dump(Path('logs/dev/result.json'), {})
    assert not (project/'logs/dev').exists()
    assert not list((project/'logs/exp').iterdir())


def test_no_traversal_or_symlink_at_dev_root_or_below(project):
    dev, official = project/'logs/dev', project/'logs/exp'
    dev.symlink_to(official)
    with pytest.raises(ValueError, match='logs/dev'):
        new_run(project, 'trial')
    dev.unlink()
    dev.mkdir()
    (dev/'link').symlink_to(official)
    (dev/'out.json').symlink_to(official/'out.json')
    for file in (official/'out.json', dev/'../exp/out.json', dev/'link/out.json', dev/'out.json'):
        with pytest.raises(ValueError, match='logs/dev'):
            dump(file, {})
    assert dev_path(Path('logs/dev/trial')) == Path('logs/dev/trial')
    assert not list(official.iterdir())


def test_interrupted_trial_publishes_only_complete_steps(project):
    folder = new_run(project, 'trial')
    writer = DiagnosticSeries(folder, 'telemetry')
    fixture = SimpleNamespace(started=monotonic(), arm=SimpleNamespace(position=[0.]*6), telemetry=writer)
    Trial.record(fixture, 'feed', idx=0)
    first = writer.folder/'00000000.json'
    original = first.stat()
    with pytest.raises(ValueError):
        writer.append(dict(t_ms=float('nan')))
    (writer.folder/'partial').write_bytes(b'{')
    assert [row['phase'] for row in read_records(folder, 'telemetry')] == ['feed']
    assert not trial(folder)['passed']
    Trial.record(fixture, 'PASS')
    assert trial(folder)['passed']
    assert first.stat().st_mtime_ns == original.st_mtime_ns
    assert first.stat().st_ino == original.st_ino
    with pytest.raises(FileExistsError):
        dump(first, {}, exclusive=True)
    assert not list(folder.rglob('*.csv')) and not list(folder.rglob('*.jsonl'))
    first.unlink()
    with pytest.raises(ValueError, match='Missing'):
        read_records(folder, 'telemetry')


def test_observation_checksum_and_legacy_read_only(project):
    folder = new_run(project, 'vision')
    writer = DiagnosticSeries(folder, 'observations')
    rows = [dict(input='a.jpg'), dict(input='b.jpg')]
    for row in rows:
        writer.append(row)
    digest = sha256()
    assert read_records(folder, 'observations', digest=digest) == rows
    data = b''.join(file.read_bytes() for file in sorted(writer.folder.glob('*.json')))
    assert digest.digest() == sha256(data).digest()
    archived = new_run(project, 'vision')
    legacy = archived/'observations.jsonl'
    original = '\n'.join(map(json.dumps, rows)).encode()
    legacy.write_bytes(original)
    digest = sha256()
    assert read_records(archived, 'observations', digest=digest) == rows
    assert digest.digest() == sha256(original).digest()
    with pytest.raises(FileExistsError):
        DiagnosticSeries(archived, 'observations')
    assert legacy.read_bytes() == original


def test_paired_tables_are_json_and_archived_csv_remains_readable(project):
    folder = new_run(project, 'paired')
    rows = [dict(file='crop.png', verdict='OK')]
    dump(folder/'paired.json', rows, exclusive=True)
    assert paired_rows(folder) == rows
    old = new_run(project, 'paired')
    (old/'paired.csv').write_text('file,verdict\ncrop.png,OK\n')
    assert paired_rows(old) == rows
