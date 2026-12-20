"""Keep GPU warm-up and inspection on one worker without queuing stale requests."""
from concurrent.futures import CancelledError, ThreadPoolExecutor
from hashlib import sha256
import json
from threading import Event, get_ident
from time import monotonic
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import Bool

from bearing_interfaces.srv import InspectPart
from bearing_workcell import inspection, jetson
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


@pytest.fixture
def service():
    node, worker, writer = Mock(), Mock(), Mock()
    node.get_publishers_info_by_topic.return_value = [Mock(node_name='part_a_usb_camera')]
    request, stop = jetson.register_inspection(node, Mock(), worker, writer, 'sim-checksum')
    assert node.create_service.call_args.args == (InspectPart, '/cell/inspect', request)
    assert isinstance(node.create_service.call_args.kwargs['callback_group'], ReentrantCallbackGroup)
    kind, name, callback, qos = node.create_subscription.call_args.args
    assert (kind, name, callback) == (Bool, '/cell/emergency_stop', stop)
    assert qos.depth == 10 and qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL

    def inspect(trigger=True):
        return request(InspectPart.Request(trigger=trigger), InspectPart.Response())

    return inspect, stop, worker, writer


def assert_no_pick(response, fail_code='COM_TIMEOUT'):
    assert (response.part_type, response.verdict, response.fail_code) == ('UNKNOWN', 'NONE', fail_code)
    assert (response.pick_x_m, response.pick_y_m, response.pick_z_m) == (0., 0., 0.)
    assert response.glare_pixel_ratio == 0.


def test_stopped_service_blocks_capture_but_preserves_trigger_off(service):
    inspect, stop, worker, writer = service
    stop(Bool(data=True))
    assert_no_pick(inspect())
    assert writer.submit.call_args.args[0]['error'] == 'ESTOP active at request'
    assert_no_pick(inspect(False), 'NONE')
    assert 'error' not in writer.submit.call_args.args[0]
    worker.run.assert_not_called()
    stop(Bool(data=False))
    worker.run.return_value = Inspection(part_type='608ZZ', verdict='OK'), None, {}
    assert inspect().verdict == 'OK'
    worker.run.assert_called_once()


@pytest.mark.parametrize('clear_early', [False, True])
def test_stop_during_capture_discards_old_pick_even_after_clear(service, clear_early):
    inspect, stop, worker, writer = service
    entered, release = Event(), Event()

    def capture(camera, start):
        entered.set()
        assert release.wait(3)
        return Inspection(part_type='608ZZ', verdict='OK', glare_pixel_ratio=.1,
                          pick_x_m=.1, pick_y_m=.2, pick_z_m=.3), object(), {}

    worker.run.side_effect = capture
    with ThreadPoolExecutor(max_workers=1) as client:
        old = client.submit(inspect)
        try:
            assert entered.wait(2)
            stop(Bool(data=True))
            if clear_early:
                stop(Bool(data=False))
        finally:
            release.set()
        assert_no_pick(old.result(timeout=2))
    trace = writer.submit.call_args.args[0]
    assert trace['error'] == 'ESTOP during inspection'
    assert trace['result']['fail_code'] == 'COM_TIMEOUT' and trace['result']['pick_x_m'] == 0.
    if not clear_early:
        stop(Bool(data=False))
    worker.run.side_effect = None
    worker.run.return_value = Inspection(part_type='607ZZ', verdict='OK', pick_x_m=.25), object(), {}
    fresh = inspect()
    assert (fresh.part_type, fresh.verdict, fresh.fail_code, fresh.pick_x_m) == ('607ZZ', 'OK', 'NONE', .25)
    assert worker.run.call_count == 2


def test_cancelled_inspection_cannot_return_a_pick(service):
    inspect, _, worker, writer = service
    worker.run.side_effect = CancelledError()
    assert_no_pick(inspect())
    assert writer.submit.call_args.args[0]['error'] == 'CancelledError'


@pytest.mark.parametrize('phase', ['writer', 'debug', 'logger'])
@pytest.mark.parametrize('clear', [False, True])
def test_stop_after_inference_before_reply(phase, clear):
    node, worker, writer, debug = Mock(), Mock(), Mock(), Mock()
    node.get_publishers_info_by_topic.return_value = [Mock(node_name='part_a_usb_camera')]
    worker.run.return_value = Inspection(part_type='608ZZ', verdict='OK', pick_x_m=.195), object(), {}
    request, stop = jetson.register_inspection(node, Mock(), worker, writer, 'test', debug=debug)

    def interrupt(*args):
        stop(Bool(data=True))
        if clear:
            stop(Bool(data=False))

    {'writer': writer.submit, 'debug': debug.submit,
     'logger': node.get_logger.return_value.info}[phase].side_effect = interrupt
    reply = request(InspectPart.Request(trigger=True), InspectPart.Response())
    assert_no_pick(reply)
    saved = writer.submit.call_args.args[0]
    assert saved['result']['fail_code'] == 'COM_TIMEOUT'
    assert saved['error'] == 'ESTOP during inspection'


@pytest.mark.parametrize('outcome', ['normal', 'stop', 'pulse', 'deadline'])
def test_record_and_debug_consume_only_final_response(outcome, tmp_path, monkeypatch):
    node, worker = Mock(), Mock()
    node.get_publishers_info_by_topic.return_value = [Mock(node_name='part_a_usb_camera')]
    frame = CompressedImage(format='png', data=b'\x89PNG\r\n\x1a\nsource')
    pair = frame, CameraInfo(width=1280, height=720)
    worker.run.return_value = (Inspection(part_type='608ZZ', verdict='OK', pick_x_m=.195),
                               pair, {'geometry': {'pick_x_m': .195}})
    errors = []
    writer = jetson.Evidence(tmp_path, errors.append)
    debug = jetson.DebugImages(node)
    debug.render = Mock(return_value=CompressedImage())
    request, stop = jetson.register_inspection(node, Mock(), worker, writer, 'sim', debug=debug)
    clock = [0.]
    monkeypatch.setattr(jetson, 'monotonic', lambda: clock[0])
    queued, release = Event(), Event()

    def barrier(*args):
        queued.set()
        release.wait(3)

    node.get_logger.return_value.info.side_effect = barrier
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            pending = pool.submit(request, InspectPart.Request(trigger=True), InspectPart.Response())
            try:
                assert queued.wait(2)
                assert not list(writer.root.glob('*/inspection.json'))
                debug.publisher.publish.assert_not_called()
                if outcome in ('stop', 'pulse'):
                    stop(Bool(data=True))
                    if outcome == 'pulse':
                        stop(Bool(data=False))
                if outcome == 'deadline':
                    clock[0] = jetson.timeout('inspect_service')+1
            finally:
                release.set()
            response = pending.result(timeout=2)
    finally:
        debug.close()
        writer.close()

    assert not errors
    record, = writer.root.glob('*/inspection.json')
    stored = json.loads(record.read_text())
    shown = debug.render.call_args.args[1]
    debug.publisher.publish.assert_called_once()
    assert stored['sha256'] == sha256(bytes(frame.data)).hexdigest()
    assert stored['result'] == shown['result'] == {
        key: getattr(response, key) for key in response.get_fields_and_field_types()}
    if outcome == 'normal':
        assert response.verdict == 'OK' and 'discarded' not in stored
    else:
        assert_no_pick(response)
        assert stored['discarded'] is shown['discarded'] is True
        assert stored['error'] == shown['error']
        assert ('deadline' if outcome == 'deadline' else 'ESTOP') in stored['error']


def test_failed_observer_does_not_bypass_stop(service):
    inspect, stop, worker, writer = service
    worker.run.return_value = Inspection(part_type='608ZZ', verdict='OK', pick_x_m=.195), None, {}

    def fail(*args):
        stop(Bool(data=True))
        raise RuntimeError('recorder closed')

    writer.submit.side_effect = fail
    assert_no_pick(inspect())
    assert writer.submit.call_args.args[0]['diagnostic_error'] == 'recorder closed'


@pytest.mark.parametrize('failed', ['classifier', 'debug', 'error_log'])
def test_failed_inference_discards_geometry_and_preserves_record(monkeypatch, failed):
    node, camera, writer, debug = Mock(), Mock(), Mock(), Mock()
    node.get_publishers_info_by_topic.return_value = [Mock(node_name='part_a_usb_camera')]
    roi = np.zeros((44, 44, 3), np.uint8)
    camera.decode.return_value = (roi, CameraInfo(width=1280, height=720))
    geometry = Inspection(part_type='608ZZ', pick_x_m=.195)
    monkeypatch.setattr(inspection, 'estimate', Mock(return_value=(geometry, roi)))
    model = Mock()
    model.classify.side_effect = RuntimeError('classification failed')
    monkeypatch.setattr(jetson, 'SimulationModel', Mock(return_value=model))
    if failed == 'debug':
        debug.submit.side_effect = RuntimeError('debug failed')
    if failed == 'error_log':
        node.get_logger.return_value.error.side_effect = RuntimeError('error_log failed')
    with ThreadPoolExecutor(max_workers=1) as pool:
        worker = jetson.InspectionWorker(pool, 'sim.pt')
        request, _ = jetson.register_inspection(node, camera, worker, writer, 'test', debug=debug)
        response = request(InspectPart.Request(trigger=True), InspectPart.Response())
    assert_no_pick(response)
    model.classify.assert_called_once()
    debug.submit.assert_called_once()
    writer.submit.assert_called_once()
    record, pair, saved_roi = writer.submit.call_args.args
    assert pair is camera.pair.return_value and saved_roi is roi
    assert debug.submit.call_args.args[1] is record
    saved = record.snapshot()
    assert saved['discarded'] and saved['error'] == 'classification failed'
    assert saved['geometry']['pick_x_m'] == .195 and saved['result']['pick_x_m'] == 0.
    if failed != 'classifier':
        assert saved['diagnostic_error'] == failed+' failed'
