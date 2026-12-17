"""Static camera visibility and height screens for the isolated route fixture."""
from pathlib import Path

import numpy as np
import pytest


CANDIDATE = [-1.87, -.35, -.10, 1.43, -1.50, .31]
CLEAR = [-1.90, -.42, -.52, 1.29, -1.30, .31]


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import check_route_park
    return check_route_park


def test_static_clearances_and_partial_field_of_view(tool):
    report = tool.compare(CANDIDATE)
    assert report['passed'] and not report['full_belt_in_frame']
    original, pose = report['reference'], report['candidate']
    assert pose['tcp_mm'] == pytest.approx([240.579, -54.951, 158.118], abs=.01)
    assert pose['min_wrist_jaw_z_mm'] > original['min_wrist_jaw_z_mm']
    assert pose['projected_gap_mm']['inspection'] > original['projected_gap_mm']['inspection']
    assert {k: sum(key == k for key, *_ in tool.regions()) for k in ('slot_a', 'slot_b')} == {
        'slot_a': 6, 'slot_b': 6}
    assert min(pose['projected_gap_mm'].values()) > 0


@pytest.mark.parametrize('candidate, reason', [
    ([np.nan]*6, 'finite'), ([0.]*5, 'finite'), ([4., *CANDIDATE[1:]], 'Joint limit'),
    ([-1.68, *CANDIDATE[1:]], 'obscures inspection'),
    ([1.8, -.1, .32, 1.35, 1.85, .31], 'tool height'),
    ([*CANDIDATE[:-1], 0.], 'Closed'),
])
def test_reject_invalid_pose(tool, candidate, reason):
    with pytest.raises(ValueError, match=reason):
        tool.evaluate(candidate)


def test_projected_separation_checks_oblique_edges_and_contact(tool):
    triangle = np.array([[0., 3.], [3., 0.], [3., 3.]])
    assert tool.separation(triangle, [0., 0.], 2.) == pytest.approx(1/np.sqrt(2))
    assert tool.separation(triangle, [0., 0.], 3.) == pytest.approx(0.)
    assert tool.separation(triangle, [0., 0.], 4.) < 0


def test_park_frame_rejects_stale_stamp_non_native_size_and_missing_marker(tool):
    camera = dict(stamp_ns=21, width=1280, height=720, frame_id='camera_d435i_optical_frame')
    image = np.zeros((720, 1280, 3), dtype=np.uint8)
    with pytest.raises(ValueError, match='Stale'):
        tool.check_park_frame(image, camera, 21)
    with pytest.raises(ValueError, match='resolution'):
        tool.check_park_frame(image[::2, ::2], camera, 20)
    with pytest.raises(ValueError, match='marker'):
        tool.check_park_frame(image, camera, 20)


def test_full_raster_requires_wrist_and_both_jaws_outside(tool):
    old = tool.frustum(CANDIDATE)
    assert old['targets_clear'] and not old['distal_clear'] and not old['passed']
    assert old['min_distal_px'] == pytest.approx(-82.338, abs=.01)
    new = tool.frustum(CLEAR)
    assert new['passed'] and new['distal_clear'] and new['targets_clear']
    assert new['resolution_px'] == [1280, 720]
    assert new['min_distal_px'] == pytest.approx(34.520, abs=.01)
    assert all(new['link_margins_px'][name] > 0 for name in tool.DISTAL)
    assert not new['whole_arm_clear'] and 'base_link' in new['links_with_vertices_in_frame']
    assert set(new['target_frame_px']) == {'inspection', 'marker', 'slot_a', 'slot_b', 'ng_zone'}
    assert min(new['target_frame_px'].values()) > 0


@pytest.mark.parametrize('sign', [-1, 1])
def test_measured_pose_and_camera_offset(tool, sign):
    q = np.array(CLEAR) + sign*tool.BENCH['joint_tolerance_rad']
    assert tool.frustum(q, camera_delta_m=(.003, sign*.003, .009))['passed']


def test_camera_shift_can_hide_a_target_or_reveal_the_wrist(tool):
    wrist = tool.frustum(CLEAR, camera_delta_m=(.010, 0., 0.))
    assert not wrist['passed'] and not wrist['distal_clear'] and wrist['targets_clear']
    cropped = tool.frustum(CLEAR, camera_delta_m=(-.050, 0., 0.))
    assert cropped['distal_clear'] and not cropped['passed'] and not cropped['targets_clear']
    assert cropped['target_frame_px']['ng_zone'] < 0
    with pytest.raises(ValueError, match='finite camera offset'):
        tool.frustum(CLEAR, camera_delta_m=(0., np.nan, 0.))


def test_raster_gap_catches_crossings_half_pixels_and_corner_clearance(tool):
    # 4x2 pixels span [-.5,3.5] x [-.5,1.5]. All vertices can be outside
    # while a projected face still spans the entire raster.
    strip = np.array([[-1., 0.], [4., 0.], [4., 1.], [-1., 1.]])
    assert tool.raster_gap(strip, (4, 2)) < 0
    assert tool.raster_gap(strip + [0., 1.5], (4, 2)) == 0
    assert tool.raster_gap(strip + [0., 1.75], (4, 2)) == pytest.approx(.25)
    triangle = np.array([[3., 3.], [5., 1.], [5., 3.]])
    assert tool.raster_gap(triangle, (4, 2)) == pytest.approx(1/np.sqrt(2))
