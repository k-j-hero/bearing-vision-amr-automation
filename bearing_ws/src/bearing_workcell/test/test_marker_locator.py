"""Search filtering must not alter the source pixels or relax marker admission."""
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from bearing_workcell.calibration import CalibrationError, marker_corners
from bearing_workcell.inspection import estimate
from bearing_workcell.overhead import marker_dictionary
from bearing_workcell.settings import BENCH, CFG


@pytest.fixture(autouse=True)
def sim_profile(monkeypatch):
    monkeypatch.setitem(CFG['system'], 'mode', 'sim')
    monkeypatch.setitem(CFG['system'], 'exp_tag', 'dev_test')


def scene(*ids):
    image = np.full((200, 360), 255, np.uint8)
    generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    for offset, marker_id in enumerate(ids):
        x = 40 + 160*offset
        image[40:160, x:x+120] = generate(marker_dictionary(), marker_id, 120)
    return image


@pytest.mark.parametrize('legacy', [False, True])
@pytest.mark.parametrize('color', [False, True])
def test_filter_only_the_detector_input(monkeypatch, legacy, color):
    image = scene(BENCH['marker_id'])
    image[12, 12] = 0
    if color:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    original = image.copy()
    corners = np.float32([[[40, 40], [159, 40], [159, 159], [40, 159]]])
    detect = Mock(return_value=([corners], np.array([[BENCH['marker_id']]]), []))
    if legacy:
        monkeypatch.delattr(cv2.aruco, 'ArucoDetector', raising=False)
        monkeypatch.setattr(cv2.aruco, 'detectMarkers', detect, raising=False)
    else:
        monkeypatch.setattr(cv2.aruco, 'ArucoDetector',
                            lambda *_: SimpleNamespace(detectMarkers=detect), raising=False)
    refine = Mock(wraps=cv2.cornerSubPix)
    monkeypatch.setattr(cv2, 'cornerSubPix', refine)
    marker_corners(image)
    np.testing.assert_array_equal(image, original)
    np.testing.assert_array_equal(detect.call_args.args[0], cv2.medianBlur(original, 3))
    gray = cv2.cvtColor(original, cv2.COLOR_BGR2GRAY) if color else original
    np.testing.assert_array_equal(refine.call_args.args[0], gray)
    detect.assert_called_once()
    refine.assert_called_once()


@pytest.mark.parametrize('mode,tag', [('real', 'dev_test'), ('sim', 'baseline_sim')])
def test_other_profiles_keep_the_original_search(monkeypatch, mode, tag):
    monkeypatch.setitem(CFG['system'], 'mode', mode)
    monkeypatch.setitem(CFG['system'], 'exp_tag', tag)
    monkeypatch.setattr(cv2, 'medianBlur', Mock(side_effect=AssertionError('Unvalidated profile')))
    assert marker_corners(scene(BENCH['marker_id'])).shape == (4, 2)


@pytest.mark.parametrize('noise', [0, 4, 12])
def test_marker_localization_on_noisy_pixels(noise):
    clean = cv2.cvtColor(scene(BENCH['marker_id']), cv2.COLOR_GRAY2BGR)
    frame = np.clip(clean + np.random.default_rng(42).normal(0, noise, clean.shape), 0, 255).astype(np.uint8)
    expected = [[39.5, 39.5], [159.5, 39.5], [159.5, 159.5], [39.5, 159.5]]
    np.testing.assert_allclose(marker_corners(frame), expected, atol=.5)


def test_missing_wrong_occluded_and_duplicate_markers_hold_coordinates():
    target = BENCH['marker_id']
    covered = scene(target)
    covered[:, :100] = 128
    info = SimpleNamespace(height=200, width=360)
    for image in (scene(), scene((target+1) % 50), covered, scene(target, target)):
        with pytest.raises(CalibrationError, match='exactly one'):
            marker_corners(image)
        result, crop = estimate(image, info)
        assert result.fail_code == 'CAL_MARKER_MISS' and crop is None
        assert (result.pick_x_m, result.pick_y_m, result.pick_z_m) == (0., 0., 0.)
