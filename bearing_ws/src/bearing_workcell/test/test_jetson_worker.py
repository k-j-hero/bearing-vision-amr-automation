"""Keep GPU warm-up and inspection on one worker without queuing stale requests."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from threading import Event, get_ident
from time import monotonic
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from bearing_workcell import jetson
from bearing_workcell.inspection import Inspection


def test_warmup_and_live_predictions_share_thread_and_keep_separate_inputs(monkeypatch, tmp_path):
    calls = []

    class Model:
        def __init__(self, path):
            calls.append(('init', get_ident()))

        def classify(self, image):
            calls.append((int(image[0, 0, 0]), get_ident()))
            self.scores = [(0, 0.9)]
            return 'OK'

    monkeypatch.setattr(jetson, 'SimulationModel', Model)

    def classify(bgr, info, classifier, details):
        assert classifier.scores == []
        return Inspection(part_type='608ZZ', verdict=classifier.classify(bgr))

    monkeypatch.setattr(jetson, 'inspect', classify)
    roi = tmp_path / 'roi.png'
    assert cv2.imwrite(str(roi), np.full((86, 86, 3), 31, np.uint8))
    camera = Mock()
    camera.decode.return_value = (np.full((720, 1280, 3), 172, np.uint8), object())
    with ThreadPoolExecutor(max_workers=1) as pool:
        with pytest.raises(ValueError, match='checksum'):
            jetson.InspectionWorker(pool, 'sim.pt', roi, 'wrong')
        calls.clear()
        worker = jetson.InspectionWorker(pool, 'sim.pt', roi, sha256(roi.read_bytes()).hexdigest())
        result, pair, _ = worker.run(camera, monotonic())
    assert result.verdict == 'OK' and pair is camera.pair.return_value
    assert [kind for kind, _ in calls] == ['init', 31, 172]
    assert len({thread for _, thread in calls}) == 1 and calls[0][1] != get_ident()
    camera.pair.assert_called_once_with(fresh=True)


def test_overdue_and_busy_work_is_never_reused(monkeypatch):
    unlock = Event()
    entered = Event()
    replies = iter(['old', 'new'])
    seen = []

    def inspect(bgr, info, classifier, details):
        tag = next(replies)
        seen.append(tag)
        if tag == 'old':
            entered.set()
            assert unlock.wait(5)
        details['tag'] = tag
        return Inspection(verdict='OK')

    monkeypatch.setattr(jetson, 'timeout', lambda name: .15 if name == 'inspect_service' else 1.)
    monkeypatch.setattr(jetson, 'SimulationModel', Mock())
    monkeypatch.setattr(jetson, 'inspect', inspect)
    camera = Mock()
    camera.decode.return_value = (object(), object())
    with ThreadPoolExecutor(max_workers=1) as pool, ThreadPoolExecutor(max_workers=1) as client:
        worker = jetson.InspectionWorker(pool, 'sim.pt')
        try:
            first = client.submit(worker.run, camera, monotonic())
            assert entered.wait(2)
            with pytest.raises(TimeoutError, match='busy'):
                worker.run(camera, monotonic())
            with pytest.raises(TimeoutError, match='deadline'):
                first.result(timeout=2)
            with pytest.raises(TimeoutError, match='busy'):
                worker.run(camera, monotonic())
        finally:
            unlock.set()
        worker.active.result(timeout=2)
        result, _, details = worker.run(camera, monotonic())
        assert result.verdict == 'OK' and details['tag'] == 'new' and seen == ['old', 'new']
        camera.decode.side_effect = ValueError('bad frame')
        result, pair, details = worker.run(camera, monotonic())
        assert result.fail_code == 'COM_TIMEOUT' and details['error'] == 'bad frame' and pair is not None
