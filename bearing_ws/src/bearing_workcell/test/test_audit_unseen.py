"""Tests for leakage checks, independent of the detector and GPU."""
import json
from pathlib import Path

import cv2
import numpy as np
import pytest


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import audit_unseen
    return audit_unseen


def test_detect_repeated_model_inputs_across_scales(tool):
    rows = {'a': dict(bgr='one', model='x'), 'b': dict(bgr='two', model='y', retry_candidate='x')}
    result = tool.compare(rows, {'train': {'x': 'old.png'}, 'input_sha256': {'two': 'past.json'}})
    assert result['unique'] == {'bgr': 2, 'model': 2}
    assert result['repeats'] == [['b', 'retry_candidate', 'a']]
    assert result['matches'] == [['a', 'model', 'train', 'old.png'],
                                 ['b', 'bgr', 'input_sha256', 'past.json'],
                                 ['b', 'retry_candidate', 'train', 'old.png']]


def test_first_606_crop_matches_training_and_other_model_inputs(tool, monkeypatch):
    from types import SimpleNamespace
    pixels = np.arange(86*86*3, dtype=np.uint8).reshape(86, 86, 3)
    ring = SimpleNamespace(part_type='606ZZ')
    monkeypatch.setattr(tool, 'estimate', lambda frame, info: (ring, frame))
    keys = tool.scene(pixels, None)
    cropped = tool.model_pixels(pixels[10:-10, 10:-10])
    assert cropped not in (keys['model'], keys['retry_candidate'])
    rows = {'first': {'model': cropped}, 'second': keys}
    result = tool.compare(rows, {'train': {cropped: 'old.png'}})
    assert result['repeats'] == [['second', 'crop_candidate', 'first']]
    assert ['second', 'crop_candidate', 'train', 'old.png'] in result['matches']
    ring.part_type = '607ZZ'
    assert 'crop_candidate' not in tool.scene(pixels, None)


def test_history_excludes_entire_experiment_and_detects_reencoding(tmp_path, tool, monkeypatch):
    current = tmp_path/'current'
    current.mkdir()
    (current/'scores.json').write_text(json.dumps({'input_sha256': '0'*64}))
    pixels = np.arange(16*16*3, dtype=np.uint8).reshape(16, 16, 3)
    assert cv2.imwrite(str(tmp_path/'roi.png'), pixels, [cv2.IMWRITE_PNG_COMPRESSION, 0])
    assert cv2.imwrite(str(current/'new.png'), pixels, [cv2.IMWRITE_PNG_COMPRESSION, 9])
    (tmp_path/'view-19.png').hardlink_to(tmp_path/'roi.png')
    (tmp_path/'view-19.json').write_text('{}')
    replayed = []
    monkeypatch.setattr(tool, 'trials', lambda folder, thin: replayed.append(folder) or ())
    (tmp_path/'previous.json').write_text(json.dumps({'input_sha256': '1'*64}))
    for split, count in [('train', 240), ('val', 60)]:
        folder = tmp_path/'marks-gpu/images'/split
        folder.mkdir(parents=True)
        for i in range(count):
            (folder/f'{i}.png').hardlink_to(tmp_path/'roi.png')
    index, counts, skipped = tool.history(tmp_path, current)
    assert replayed == [tmp_path]
    assert not skipped and counts['train_val_overlap'] == 1
    assert tool.digest((current/'new.png').read_bytes()) not in index['files']
    assert tool.digest(pixels.tobytes()) in index['pixels']
    assert set(index['input_sha256']) == {'1'*64}


@pytest.mark.parametrize('stem', ['a-roi', 'z-roi'])
def test_duplicate_file_also_indexes_retry_pixels(tmp_path, tool, stem):
    # The very same encoded frame may appear under both a plain filename and
    # a saved crop, in either order. Index each crop once, across both names.
    pixels = np.arange(16*16*3, dtype=np.uint8).reshape(16, 16, 3)
    source = tmp_path/'frame.png'
    assert cv2.imwrite(str(source), pixels)
    for name in (stem, 'zz-roi'):
        (tmp_path/(name+'.png')).hardlink_to(source)
    for split, count in [('train', 240), ('val', 60)]:
        folder = tmp_path/'marks-gpu/images'/split
        folder.mkdir(parents=True)
        for i in range(count):
            (folder/f'{i}.png').hardlink_to(source)
    index, counts, skipped = tool.history(tmp_path, tmp_path/'current')
    retry = tool.model_pixels(tool.scaled_surface('606ZZ', pixels)[0])
    assert not skipped and counts['saved_roi'] == 1
    assert index['scaled_roi'][retry] == stem+'.png'
    assert index['cropped_roi'][tool.model_pixels(pixels[2:-2, 2:-2])] == stem+'.png'
    assert ['new', 'retry_candidate', 'scaled_roi', stem+'.png'] in tool.compare(
        {'new': {'retry_candidate': retry}}, index)['matches']


def test_incomplete_holdout_fails_before_scanning_history(tmp_path, tool, monkeypatch):
    monkeypatch.chdir(tmp_path)
    folder = tmp_path/'logs/dev/experiment/holdout'
    folder.mkdir(parents=True)
    (folder/'plan.json').write_text(json.dumps([dict(batch=0, index=1)]*60))
    with pytest.raises(ValueError, match='duplicate station'):
        tool.audit(folder)
    with pytest.raises(ValueError, match='logs/dev'):
        tool.audit(tmp_path/'logs/exp/holdout')
