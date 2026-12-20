"""Exercise the belt HIL wire profile without launching ROS, SSH or hardware."""
from contextlib import nullcontext
from io import BytesIO
from pathlib import Path
import shlex
from struct import pack
from time import monotonic
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, CompressedImage

from bearing_workcell import hil, jetson
from bearing_workcell.camera import BELT_TOPIC, Camera, hil_encoding
from bearing_workcell.settings import BELT_FRAME, BENCH, CFG


def pair(data):
    width, height = BENCH['belt_camera']['image_px']
    info = CameraInfo(width=width, height=height,
                      k=[1397., 0., width/2, 0., 1397., height/2, 0., 0., 1.])
    info.header.frame_id = BELT_FRAME
    info.header.stamp.sec = 13
    return CompressedImage(header=info.header, format='rgb8; png compressed bgr8', data=data), info


def test_full_frame_hil_transport_preserves_pixels_and_cannot_cross_profiles():
    width, height = BENCH['belt_camera']['image_px']
    image = np.random.default_rng(12).integers(0, 256, (height, width, 3), dtype=np.uint8)
    ok, encoded = cv2.imencode('.png', image)
    assert ok
    frame, info = pair(encoded.tobytes())
    stream = BytesIO()
    sock = Mock(sendall=stream.write)
    hil.send_pair(sock, frame, info)
    # A noisy 1080p stream can exceed the old 720p safety limit.
    stream.seek(0)
    with pytest.raises(ValueError, match='length'):
        list(hil.read_pairs(stream))
    stream.seek(0)
    (copy, meta), = hil.read_pairs(stream, belt=True)
    assert info == meta and frame.data == copy.data
    with pytest.raises(ValueError):
        hil_encoding(copy, meta)
    assert hil_encoding(copy, meta, belt=True) == 'png'
    camera = Camera(Mock(), compressed=True, native_png=True, belt=True)
    decoded, _ = camera.decode((copy, meta), monotonic()+2)
    np.testing.assert_array_equal(decoded, image)


@pytest.mark.parametrize('width,height,depth,channels', [
    (1280, 720, 8, 2), (1920, 1080, 16, 2), (1920, 1080, 8, 0), (1920, 1080, 8, 6)])
def test_mislabelled_png_is_rejected_before_decode(width, height, depth, channels):
    data = b'\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR' + pack('>IIBB', width, height, depth, channels)
    with pytest.raises(ValueError, match='lossless'):
        hil_encoding(*pair(data), belt=True)


@pytest.mark.parametrize('mode,tag', [('real', 'dev_test'), ('mock', 'dev_test'), ('sim', 'baseline_sim')])
def test_belt_hil_refuses_wrong_mode_before_opening_usb(monkeypatch, mode, tag):
    monkeypatch.setitem(CFG['system'], 'mode', mode)
    monkeypatch.setitem(CFG['system'], 'exp_tag', tag)
    monkeypatch.setattr(hil, 'local_only', Mock())
    monkeypatch.setattr(hil, 'usb_environment', Mock())
    monkeypatch.setattr(jetson, 'usb_environment', Mock())
    for entry in (lambda: jetson.main(['--belt']), lambda: hil.relay(belt=True),
                  lambda: hil.forward(Mock(), belt=True)):
        with pytest.raises(ValueError, match='sim/dev_test'):
            entry()
    hil.usb_environment.assert_not_called()
    jetson.usb_environment.assert_not_called()


@pytest.mark.parametrize('cause', ['missing', 'duplicate', 'namespace', 'gazebo', 'valid'])
def test_jetson_requires_a_single_usb_owner_on_both_belt_topics(cause):
    source = Mock(node_name='part_a_usb_camera', node_namespace='/')
    node = Mock()
    publishers = {'duplicate': [source, source], 'missing': [],
                  'namespace': [Mock(node_name=source.node_name, node_namespace='/other')],
                  'gazebo': [Mock(node_name='belt_rgb', node_namespace='/belt_inspection')],
                  'valid': [source]}
    def lookup(topic):
        return {BELT_TOPIC+'/image_raw/compressed': [source],
                BELT_TOPIC+'/camera_info': publishers[cause]}[topic]
    node.get_publishers_info_by_topic.side_effect = lookup
    if cause == 'valid':
        jetson.check_source(node, belt=True)
    else:
        with pytest.raises(RuntimeError, match='USB'):
            jetson.check_source(node, belt=True)


def test_relay_belt_implies_native_and_passes_flag_to_forwarder(monkeypatch):
    process, sender, stopping = Mock(), Mock(), Mock()
    publisher = Mock(return_value=nullcontext((process, sender)))
    for key in ('local_only', 'usb_environment', 'rclpy', 'stream_camera', 'await_receiver'):
        monkeypatch.setattr(hil, key, Mock())
    monkeypatch.setattr(hil, 'relay_signals', lambda: nullcontext(stopping))
    monkeypatch.setattr(hil, 'usb_publisher', publisher)
    hil.relay(belt=True)
    publisher.assert_called_once_with(belt=True)
    hil.stream_camera.assert_called_once_with(hil.rclpy.create_node.return_value, True,
                                              stopping, process, sender, belt=True)


def test_jetson_belt_implies_native(monkeypatch):
    ros, subscribe = Mock(), Mock()
    monkeypatch.setattr(jetson, 'rclpy', ros)
    monkeypatch.setattr(jetson, 'usb_environment', lambda _: {})
    monkeypatch.setattr(jetson, 'observe', Mock())
    jetson.main(['--belt'], camera_factory=subscribe)
    subscribe.assert_called_once_with(ros.create_node.return_value, compressed=True, native_png=True, belt=True)


@pytest.fixture
def trial_tool(monkeypatch):
    pytest.importorskip('nav2_msgs.action')
    pytest.importorskip('bearing_logistics.srv')
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / 'tools'))
    import verify_auto_jetson
    return verify_auto_jetson


@pytest.mark.parametrize('overlay', ['/tmp/build', 'logs/dev/../old', 'logs/dev/a b', 'logs/dev/a;exit'])
def test_jetson_planner_rejects_untrusted_build_directories(trial_tool, tmp_path, overlay):
    with pytest.raises(ValueError, match='dev build'):
        trial_tool.BeltPlanner(tmp_path / 'socket', overlay)


def test_planning_and_action_use_selected_board_build(trial_tool, tmp_path):
    planner = trial_tool.BeltPlanner(tmp_path / 'socket', 'logs/dev/test-123')
    for module in ('bearing_workcell.hil_plan', 'bearing_workcell.hil_action'):
        cmd = planner.remote_python('-u', '-m', module)
        assert 'StrictHostKeyChecking=yes' in cmd and 'ProxyCommand=false' in cmd
        bash, mode, script = shlex.split(cmd[-1])
        assert (bash, mode) == ('bash', '-c')
        assert 'source logs/dev/test-123/bearing_ws/install/local_setup.bash' in script
        assert 'BEARING_SIM_RANDOM_ENTRY=1' in script
        assert script.endswith('exec python -u -m ' + module)


@pytest.mark.parametrize('fault', ['duplicate', 'local', 'velocity', 'another_master', None])
def test_controller_preflight_requires_board_and_isolation(trial_tool, fault):
    node = Mock()
    names = {'jetson_sim_vision': '/cell/inspect',
             trial_tool.SERVER: trial_tool.ENDPOINT + '/_action/send_goal'}
    if fault == 'local':
        del names['jetson_sim_vision']
    if fault in ('local', 'duplicate'):
        names['local_vision'] = '/cell/inspect'
    node.get_node_names_and_namespaces.return_value = [(name, '/') for name in names]
    node.get_service_names_and_types_by_node.side_effect = lambda name, ns: [(names[name], [])]
    publisher = Mock(node_name='other_master', node_namespace='/')
    node.get_publishers_info_by_topic.return_value = [publisher] if fault == 'another_master' else []
    node.count_subscribers.return_value = int(fault == 'velocity')
    with pytest.raises(ValueError) if fault else nullcontext():
        trial_tool.graph(node, False)
