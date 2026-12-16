"""The HIL adapter must preserve camera pixels and capture metadata at native resolution."""
from contextlib import nullcontext
from io import BytesIO
import signal
import subprocess
from time import monotonic
from unittest.mock import Mock
from xml.etree import ElementTree

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Header
from builtin_interfaces.msg import Time

from bearing_workcell.camera import Camera, hil_encoding
from bearing_workcell.hil import read_pairs, send_pair
from bearing_workcell.settings import resolution


@pytest.mark.parametrize('local', [False, True])
def test_controller_discovery_stays_on_usb(monkeypatch, local):
    from bearing_workcell import hil
    sock = Mock()
    monkeypatch.setattr(hil.socket, 'socket', lambda *_: nullcontext(sock))
    env = hil.usb_environment('pc', discover_local=local)
    pc, board = hil.NET['hil_pc_ip'], hil.NET['hil_jetson_ip']
    sock.bind.assert_called_once_with((pc, 0))
    domain = ElementTree.fromstring(env['CYCLONEDDS_URI']).find('Domain')
    assert domain.find('General/Interfaces/NetworkInterface').get('address') == pc
    assert domain.findtext('General/AllowMulticast') == 'false'
    assert [p.get('address') for p in domain.findall('Discovery/Peers/Peer')] == (
        [board, pc] if local else [board])


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_relay_stop_is_deferred_and_signal_handlers_restored(sig):
    from bearing_workcell.hil import relay_signals
    previous = signal.getsignal(sig)
    with relay_signals() as stopping:
        assert not stopping()
        signal.getsignal(sig)(sig, None)
        assert stopping()
    assert signal.getsignal(sig) == previous


def test_unresponsive_forwarder_is_reaped_and_reported(monkeypatch):
    from bearing_workcell import hil
    child = Mock()
    expired = subprocess.TimeoutExpired('test', 3)
    child.wait.side_effect = [expired, expired, -9]
    monkeypatch.setattr(hil.subprocess, 'Popen', Mock(return_value=child))
    with pytest.raises(RuntimeError, match='COM_TIMEOUT'):
        with hil.usb_publisher() as (_, sender):
            assert sender.fileno() >= 0
    assert sender.fileno() == -1
    child.terminate.assert_called_once()
    child.kill.assert_called_once()
    assert child.wait.call_count == 3


def intrinsic(width, height):
    header = Header(stamp=Time(sec=12, nanosec=7), frame_id='camera_d435i_optical_frame')
    return CameraInfo(width=width, height=height, header=header,
                      k=[920., 0., width/2, 0., 920., height/2, 0., 0., 1.])


def test_native_hil_roundtrip_preserves_rgb_and_calibration():
    width, height = resolution(False)
    source = np.random.default_rng(12).integers(0, 256, (height, width, 3), dtype=np.uint8)
    info = intrinsic(width, height)
    image = Image(header=info.header, width=width, height=height, encoding='rgb8',
                  step=width*3, data=source.tobytes())
    bgr, _ = Camera(Mock()).decode((image,info), monotonic()+1.)
    ok, png = cv2.imencode('.png', bgr)
    assert ok
    frame = CompressedImage(header=info.header, format='rgb8; png compressed bgr8', data=png.tobytes())
    assert len(frame.data) > 1024*1024
    wire = Mock()
    send_pair(wire, frame, info)
    raw, = wire.sendall.call_args.args
    (copy, copy_info), = read_pairs(BytesIO(raw))
    assert copy_info == info and hil_encoding(copy, copy_info) == 'png'
    camera = Camera(Mock(), compressed=True, native_png=True)
    pixels, _ = camera.decode((copy,copy_info), monotonic()+1.)
    assert np.array_equal(pixels, source[:, :, ::-1])
    with pytest.raises(ConnectionError):
        list(read_pairs(BytesIO(raw[:-1])))


def test_hil_profiles_reject_mislabeled_or_unsynchronized_frames():
    w,h = resolution(True)
    info = intrinsic(w,h)
    _, jpeg = cv2.imencode('.jpg', np.zeros((h, w, 3), np.uint8))
    frame = CompressedImage(header=info.header, format='jpeg', data=jpeg.tobytes())
    assert hil_encoding(frame,info) == 'jpeg'
    with pytest.raises(ValueError):
        Camera(Mock(), compressed=True, native_png=True).decode((frame,info), monotonic()+1.)
    native_info = intrinsic(*resolution(False))
    frame.format = 'png'
    with pytest.raises(ValueError):
        hil_encoding(frame,native_info)
    frame.format = 'jpeg'
    info.header = Header(frame_id='different')
    with pytest.raises(ValueError):
        hil_encoding(frame,info)
    frame.header = info.header
    with pytest.raises(ValueError):
        hil_encoding(frame,info)


@pytest.mark.parametrize('first,last', [(Image, CameraInfo), (CameraInfo, Image)])
def test_fresh_capture_skips_a_pair_started_before_trigger(monkeypatch, first, last):
    camera = Camera(Mock())
    header = Header(stamp=Time(sec=1))
    camera.receive(first(header=header))
    next_header = Header(stamp=Time(sec=2))
    arrivals = iter([last(header=header), Image(header=next_header), CameraInfo(header=next_header)])
    monkeypatch.setattr(camera.condition, 'wait', lambda seconds: camera.receive(next(arrivals)))
    image, info = camera.pair(fresh=True)
    assert image.header == info.header == next_header


@pytest.mark.parametrize('first', [Image, CameraInfo])
def test_optical_retry_overlaps_analysis_but_rejects_split_pairs(monkeypatch, first):
    camera = Camera(Mock())
    now = [12.]
    monkeypatch.setattr('bearing_workcell.camera.monotonic', lambda: now[0])
    other = CameraInfo if first is Image else Image
    stale, current = (Header(stamp=Time(sec=i)) for i in (1, 2))
    camera.receive(first(header=stale))
    boundary = 12.02
    now[0] = 12.05
    camera.receive(other(header=stale))
    with pytest.raises(TimeoutError):
        camera.pair(fresh=True, since=boundary, deadline=12.04)
    arrivals = iter([Image(header=current), CameraInfo(header=current)])
    monkeypatch.setattr(camera.condition, 'wait', lambda _: camera.receive(next(arrivals)))
    image, info = camera.pair(fresh=True, since=boundary, deadline=12.2)
    assert image.header == info.header == current
    # An already arrived pair must not wait for yet another exposure.
    now[0] = 12.1
    assert camera.pair(fresh=True, since=boundary, deadline=12.2) == (image, info)
    with pytest.raises(TimeoutError):
        camera.pair(fresh=True, since=boundary, deadline=12.09)
    with pytest.raises(ValueError):
        camera.pair(fresh=True, since=12.15, deadline=12.2)


@pytest.mark.parametrize('compressed,native', [(False, False), (True, False), (True, True)])
def test_image_and_intrinsics_use_team_sensor_qos(compressed, native):
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data

    node = Mock()
    Camera(node, compressed=compressed, native_png=native)
    image, info = node.create_subscription.call_args_list
    assert image.args[0] is (CompressedImage if compressed else Image)
    assert info.args[0] is CameraInfo
    for subscription in (image, info):
        qos = subscription.args[3]
        assert qos.reliability == ReliabilityPolicy.BEST_EFFORT
        assert qos.durability == DurabilityPolicy.VOLATILE
        assert qos.depth == qos_profile_sensor_data.depth


@pytest.mark.parametrize('reduced', [True, False])
def test_gazebo_native_transport_configured_before_camera_starts(tmp_path, reduced):
    import xml.etree.ElementTree as ET
    from bearing_workcell.fixture import world

    root = ET.fromstring(world(reduced, tmp_path, '608ZZ', suction=False))
    camera = root.find(".//sensor[@name='color']")
    width = int(camera.findtext('camera/image/width'))
    assert width == resolution(reduced)[0]
    fmt = camera.findtext("plugin/ros/parameter[@name='.color.image_raw.format']")
    assert fmt == (None if reduced else 'png')
