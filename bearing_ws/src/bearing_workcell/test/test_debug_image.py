"""Offline ROS-TOP-04 rendering tests, without a ROS graph or a model."""
from dataclasses import asdict
from pathlib import Path
from threading import Event
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, CompressedImage
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

from bearing_workcell.calibration import Calibration
from bearing_workcell.debug_image import make_debug_image
from bearing_workcell.inspection import Inspection
from bearing_workcell.jetson import DebugImages
from bearing_workcell.overhead import marker_dictionary
from bearing_workcell.settings import BENCH, OFFSETS


def test_observer_preserves_compressed_pixels_and_cannot_overwrite(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    from capture_debug import save_frame
    packet, _ = frame('.jpg')
    packet.format = 'jpeg'
    with pytest.raises(ValueError, match='Unexpected debug frame'):
        save_frame(tmp_path, packet)
    packet.header.frame_id = 'camera_d435i_optical_frame'
    saved = save_frame(tmp_path, packet)
    assert saved.name == '123000000000.jpg'
    assert saved.read_bytes() == bytes(packet.data)
    with pytest.raises(FileExistsError):
        save_frame(tmp_path, packet)
    packet.data = b'\xff\xd8broken'
    with pytest.raises(ValueError, match='image size'):
        save_frame(tmp_path, packet)


def test_debug_output_is_optional_and_bounded():
    node = Mock()
    output = DebugImages(node)
    msg_type, topic, qos = node.create_publisher.call_args.args
    assert msg_type is CompressedImage and topic == '/workcell/vision/debug_image'
    assert qos.reliability == ReliabilityPolicy.BEST_EFFORT
    assert qos.durability == DurabilityPolicy.VOLATILE
    entered, proceed = Event(), Event()
    seen = []

    def slow(pair, trace):
        entered.set()
        if not proceed.wait(3):
            raise TimeoutError('Test worker never released')
        seen.append(trace['sample'])
        return CompressedImage()

    output.render = slow
    try:
        trace = {'sample': 1}
        output.submit(None, trace)
        assert entered.wait(2)
        trace.clear()
        output.submit(None, {'sample': 2})
        output.submit(None, {'sample': 3})
        output.log.warning.assert_called_once()
        output.publisher.publish.assert_not_called()
    finally:
        proceed.set()
        output.close()
    assert seen == [1, 2]
    assert output.publisher.publish.call_count == 2


def test_debug_encoding_error_cannot_block_next_frame():
    output = DebugImages(Mock())
    output.render = Mock(side_effect=[ValueError('Bad frame'), CompressedImage()])
    try:
        output.submit(None, {})
        output.submit(None, {})
    finally:
        output.close()
    output.log.warning.assert_called_once()
    output.publisher.publish.assert_called_once()


def frame(extension, marker=True):
    pixels = np.full((720, 1280, 3), 170, np.uint8)
    if marker:
        generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
        pixels[160:248, 362:450] = generate(marker_dictionary(), BENCH['marker_id'], 88)[:, :, None]
    ok, payload = cv2.imencode(extension, pixels)
    assert ok
    source = CompressedImage(format=extension[1:], data=payload.tobytes())
    source.header.frame_id = 'camera_optical_frame'
    source.header.stamp.sec = 123
    info = CameraInfo(width=1280, height=720)
    info.k = [931., 0., 640.5, 0., 931., 360.5, 0., 0., 1.]
    return source, info


def annotated(pair, trace, monkeypatch):
    source, info = pair
    original = bytes(source.data)
    labels = []
    draw = cv2.putText

    def spy(image, text, *args):
        labels.append(text)
        return draw(image, text, *args)

    monkeypatch.setattr(cv2, 'putText', spy)
    debug = make_debug_image(pair, trace)
    assert isinstance(debug, CompressedImage)
    assert debug.header == source.header and debug.header is not source.header
    assert debug.format == 'jpeg' and bytes(debug.data).startswith(b'\xff\xd8')
    assert bytes(source.data) == original
    image = cv2.imdecode(np.frombuffer(debug.data, np.uint8), cv2.IMREAD_COLOR)
    assert image.shape == (info.height, info.width, 3)
    return image, ' '.join(labels)


@pytest.mark.parametrize('extension,verdict', [('.jpg', 'OK'), ('.png', 'NG')])
def test_measurement_window_and_measured_midplane_are_projected(extension, verdict, monkeypatch):
    pair = frame(extension)
    raw = cv2.imdecode(np.frombuffer(pair[0].data, np.uint8), cv2.IMREAD_COLOR)
    camera = Calibration.from_frame(raw, pair[1])
    x, y, z = OFFSETS['conveyor_pick_zone']
    height = BENCH['bearings']['608ZZ'][2]
    part = Inspection('608ZZ', verdict, 0., x+.001, y, z+height)
    trace = dict(result=asdict(part), geometry=asdict(part), roi=raw[:88, :88],
                 model_sha256='cd'*32, surface_method='sim_yolo', candidates=[(0, .91)],
                 pick_center_offset_mm=1.)
    image, text = annotated(pair, trace, monkeypatch)
    assert verdict in text and '608ZZ' in text and '1.000 mm' in text and 'Place n/a' in text
    assert 'Measure ROI' in text and 'ring 0.91' in text and 'cd'*5 in text
    assert 'roi' in trace and 'RMS' in text
    u, v = np.rint(camera.project((x+.001, y, z+height/2))).astype(int)
    b, g, r = map(int, image[v, u])
    assert r > b and g > b
    assert np.any(image[158:163, 380:430, 0] > 190)  # cyan ArUco boundary
    half = round(camera.scale_at((x, y, z+height/2))*BENCH['inspection']['roi_m']/2)
    assert np.any(image[v-6:v+6, u-half-3:u-half+4, 0] > 190)  # measurement window


@pytest.mark.parametrize('reason', ['ESTOP during inspection', 'COM_TIMEOUT: inspection deadline exceeded'])
def test_discarded_frame_shows_failure_without_rejected_pick(reason, monkeypatch):
    x, y, z = OFFSETS['conveyor_pick_zone']
    rejected = Inspection('608ZZ', 'OK', 0., x+.001, y, z+.0069)
    trace = dict(result=asdict(Inspection(fail_code='COM_TIMEOUT')), discarded=True, error=reason,
                 geometry=asdict(rejected), pick_center_offset_mm=1., candidates=[(0, .91)],
                 surface_method='sim_yolo', recapture='confirmed')
    circle = Mock(wraps=cv2.circle)
    monkeypatch.setattr(cv2, 'circle', circle)
    _, text = annotated(frame('.png'), trace, monkeypatch)
    assert 'HOLD' in text and 'DISCARDED' in text and reason in text
    assert 'RMS' in text and 'Ring centre unavailable' in text and 'Pick offset n/a' in text
    assert all(item not in text for item in ('608ZZ', 'OK', '1.000 mm', 'ring 0.91', 'sim_yolo'))
    circle.assert_not_called()
    assert trace['geometry'] == asdict(rejected) and trace['pick_center_offset_mm'] == 1.


@pytest.mark.parametrize('marker,code,status', [
    (True, 'NONE', 'EMPTY'),
    (True, 'VIS_GLARE_FAIL', 'HOLD'),
    (False, 'CAL_MARKER_MISS', 'HOLD'),
])
def test_missing_measurement_never_fakes_a_ring_or_a_placement(marker, code, status, monkeypatch):
    trace = dict(result=asdict(Inspection(fail_code=code)))
    if code == 'VIS_GLARE_FAIL':
        trace.update(hold_reason='glare', roi=None)
    _, text = annotated(frame('.png', marker), trace, monkeypatch)
    assert status in text and 'Ring centre unavailable' in text
    assert 'Pick offset n/a' in text and 'Place n/a' in text
    if not marker:
        assert 'ArUco unavailable' in text
    if status == 'HOLD':
        assert code in text


def test_wrong_camera_profile_or_empty_bytes_are_rejected():
    source, info = frame('.jpg')
    info.height //= 2
    with pytest.raises(ValueError):
        make_debug_image((source, info), {})
    with pytest.raises(ValueError):
        make_debug_image((CompressedImage(), info), {})
