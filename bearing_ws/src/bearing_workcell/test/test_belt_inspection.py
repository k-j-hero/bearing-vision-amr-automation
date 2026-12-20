"""Prove that the oblique local bench never takes a pick from the monitor."""
from copy import deepcopy
from pathlib import Path
from time import monotonic
from types import SimpleNamespace
from unittest.mock import Mock
from xml.etree import ElementTree as ET

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, CompressedImage

from bearing_workcell.belt_view import add_belt_camera, mount_pose
from bearing_workcell.calibration import Calibration, CalibrationError, belt_marker_edges
from bearing_workcell.camera import BELT_TOPIC, Camera
from bearing_workcell.inspection import belt_top_face, inspect
from bearing_workcell.settings import BELT_FRAME, BENCH, CFG, OFFSETS


def test_camera_subscribes_only_to_the_lossless_belt_stream():
    node = Mock()
    camera = Camera(node, compressed=True, native_png=True, belt=True)
    topics = [call.args[1] for call in node.create_subscription.call_args_list]
    assert topics == [BELT_TOPIC+'/image_raw/compressed', BELT_TOPIC+'/camera_info']
    assert camera.size == tuple(BENCH['belt_camera']['image_px'])
    with pytest.raises(ValueError):
        Camera(node, compressed=True, belt=True)


def test_fixture_retains_independent_monitors():
    link = ET.fromstring("""
    <link><sensor name="color"><pose/><camera><image><width>1280</width><height>720</height>
    </image></camera><plugin name="rgb"><ros><namespace>/camera</namespace>
    <parameter name=".color.image_raw.format">png</parameter></ros>
    <frame_name>camera_d435i_optical_frame</frame_name></plugin></sensor></link>""")
    original = ET.tostring(link.find('sensor'))
    add_belt_camera(link)
    assert ET.tostring(link.find('sensor')) == original
    belt = link.find("sensor[@name='belt_color']/plugin")
    assert belt.findtext('frame_name') == BELT_FRAME
    assert belt.findtext('ros/namespace')+'/'+belt.findtext('camera_name') == BELT_TOPIC
    assert belt.findtext("ros/parameter[@name='.belt_color.image_raw.format']") == 'png'


@pytest.mark.parametrize('mode,tag', [('real', 'dev_test'), ('mock', 'dev_test'), ('sim', 'baseline_sim')])
def test_belt_profile_is_local_simulation_only(monkeypatch, mode, tag):
    monkeypatch.setitem(CFG['system'], 'mode', mode)
    monkeypatch.setitem(CFG['system'], 'exp_tag', tag)
    with pytest.raises(ValueError):
        Camera(Mock(), compressed=True, native_png=True, belt=True)


@pytest.mark.parametrize('case', ['valid', 'overhead', 'stamp', 'size', 'format', 'bytes', 'stale'])
def test_belt_pair(case):
    camera = Camera(Mock(), compressed=True, native_png=True, belt=True)
    w, h = camera.size
    info = CameraInfo(width=w, height=h, k=[1400., 0., w/2, 0., 1400., h/2, 0., 0., 1.])
    info.header.frame_id = 'camera_d435i_optical_frame' if case == 'overhead' else BELT_FRAME
    info.header.stamp.sec = 3
    frame = CompressedImage(header=deepcopy(info.header), format='rgb8; png compressed bgr8')
    frame.data = cv2.imencode('.png', np.zeros((h, w, 3), np.uint8))[1].tobytes()
    if case == 'stamp':
        frame.header.stamp.sec += 1
    if case == 'size':
        info.width -= 1
    if case == 'format':
        frame.format = 'jpeg'
    if case == 'bytes':
        frame.data = b'not PNG'
    if case == 'stale':
        for _ in range(2):
            camera.receive(frame)
            camera.receive(info)
        assert camera.received == 1
        with pytest.raises(TimeoutError):
            camera.pair(fresh=True, deadline=monotonic())
    elif case == 'valid':
        pixels, _ = camera.decode((frame, info), monotonic()+2)
        assert pixels.shape == (h, w, 3)
    else:
        with pytest.raises(ValueError):
            camera.decode((frame, info), monotonic()+2)


@pytest.mark.parametrize('case', ['sensor', 'monitor_only', 'duplicate', 'wrong_owner'])
def test_source_identity(monkeypatch, case):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    from verify_auto_line import local_source
    node = Mock()
    belt = SimpleNamespace(node_namespace='/belt_inspection', node_name='belt_rgb')
    top = SimpleNamespace(node_namespace='/camera', node_name='rgb')
    def publishers(topic):
        if topic.startswith('/camera/'):
            return [top]
        return dict(sensor=[belt], monitor_only=[], duplicate=[belt, belt], wrong_owner=[top])[case]
    node.get_publishers_info_by_topic.side_effect = publishers
    if case == 'sensor':
        local_source(node, 'd435i')
    else:
        with pytest.raises(ValueError, match='Expected one Gazebo camera'):
            local_source(node, 'd435i')


def test_unusable_marker_prevents_model_and_pick():
    w, h = BENCH['belt_camera']['image_px']
    blank = np.zeros((h, w, 3), np.uint8)
    info = CameraInfo(width=w, height=h)
    info.header.frame_id = BELT_FRAME
    model = Mock()
    result = inspect(blank, info, model)
    assert result.fail_code == 'CAL_MARKER_MISS' and result.verdict == 'NONE'
    assert (result.pick_x_m, result.pick_y_m, result.pick_z_m) == (0., 0., 0.)
    model.classify.assert_not_called()
    corners = np.array([[10, 10], [160, 10], [160, 100], [10, 100]], dtype=float)
    with pytest.raises(CalibrationError, match='Unclear'):
        belt_marker_edges(blank, SimpleNamespace(marker_pixels=corners))


@pytest.mark.parametrize('part', ['606ZZ', '607ZZ', '608ZZ'])
def test_rectify_projected_surface_not_side_or_bore(part):
    lens, pitch, yaw = mount_pose()
    cp, sp, cy, sy = np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    rotation = np.array([[sy, -cy, 0.], [-cy*sp, -sy*sp, -cp], [cy*cp, sy*cp, -sp]])
    k = np.array([[1397., 0, 960.], [0., 1397., 540.], [0., 0., 1.]])
    camera = Calibration(k, np.zeros(5), cv2.Rodrigues(rotation)[0], (-rotation@lens).reshape(3,1),
                         rotation, lens, 0.)
    inner, outer, height, _ = BENCH['bearings'][part]
    center = np.array(OFFSETS['conveyor_pick_zone']) + [.012, -.005, height]
    image = np.full((1080, 1920, 3), 12, np.uint8)
    points = [center, center+[0., (inner+outer)/4, 0.], center+[0., outer*.7, 0.]]
    for uv in camera.project(points):
        cv2.circle(image, tuple(np.rint(uv).astype(int)), 3, (200,)*3, -1)
    surface = belt_top_face(image, camera, center, 176, inner, outer)
    assert surface[88, 88, 0] == 12
    assert surface[88, round(87.5+(inner+outer)*44/BENCH['inspection']['roi_m']), 0] > 150
    assert surface[88, round(87.5+outer*.7*176/BENCH['inspection']['roi_m']), 0] == 12
