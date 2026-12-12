"""Independent pinhole scenes test camera intrinsics, both plane heights and failure modes."""
from pathlib import Path
from runpy import run_path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from bearing_workcell.calibration import Calibration, CalibrationError
from bearing_workcell.inspection import estimate
from bearing_workcell.settings import BENCH


def test_failed_replay_cannot_overwrite_unrelated_reports(tmp_path, monkeypatch):
    evaluate = run_path(str(Path(__file__).resolve().parents[1] /
                            'tools/check_calibration_scene.py'))['evaluate']
    monkeypatch.chdir(tmp_path)
    folder = Path('logs/dev/poses')
    folder.mkdir(parents=True)
    outside = Path('logs/exp')
    outside.mkdir()
    reference = outside/'errors.json'
    reference.write_text('original')
    (folder/'errors.json').symlink_to(reference.resolve())
    for location in (folder, folder.parent, outside):
        with pytest.raises(ValueError, match='logs/dev'):
            evaluate(location)
    assert reference.read_text() == 'original'
    (folder/'errors.json').unlink()
    with pytest.raises(FileNotFoundError):
        evaluate(folder)
    assert '"passed": false' in (folder/'errors.json').read_text()


def synthetic_scene():
    # Deliberately non-centred principal point, unequal focal lengths and a tilted camera.
    k = np.array([[906., 0., 638.], [0., 921., 356.], [0., 0., 1.]])
    d = np.array([-.15, .055, .0015, -.0007, .005])
    camera = SimpleNamespace(width=1280, height=720, k=k.ravel(), d=d,
                             distortion_model='plumb_bob')
    nominal = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
    rotation = cv2.Rodrigues(np.array([.08, -.055, .06]))[0] @ nominal
    rvec = cv2.Rodrigues(rotation)[0]
    origin = np.array([.099, .126, .562])
    tvec = -rotation @ origin
    half = BENCH['marker_side_m']/2
    z = BENCH['marker_surface_z_m']
    corners = np.array([[-half,-half,z], [-half,half,z], [half,half,z], [half,-half,z]])
    pixels = cv2.projectPoints(corners, rvec, tvec, k, d)[0].reshape(-1, 2)
    return camera, pixels, (rvec, tvec, k, d)


def test_held_out_targets_with_distortion_and_two_heights():
    info, corners, truth = synthetic_scene()
    pose = Calibration.from_corners(corners, info)
    for height in (0., .060):
        targets = np.array([[.195,-.010,height], [.045,.095,height], [.045,.235,height]])
        observed = cv2.projectPoints(targets, *truth)[0].reshape(-1, 2)
        np.testing.assert_allclose(pose.intersect(observed, height), targets, atol=1e-6)
        np.testing.assert_allclose(pose.project(targets), observed, atol=.002)
    # The same pixel intersects the conveyor and tabletop at different XY.
    px = cv2.projectPoints(np.array([[.195,-.010,.060]]), *truth)[0].ravel()
    assert np.linalg.norm(pose.intersect(px, 0.)[:2] - pose.intersect(px, .060)[:2]) > .015


def test_invalid_intrinsics_degenerate_geometry_and_unseen_marker():
    info, corners, _ = synthetic_scene()
    with pytest.raises(CalibrationError):
        Calibration.from_corners(corners[::-1], info)
    with pytest.raises(CalibrationError):
        Calibration.from_corners(np.zeros((4,2)), info)
    with pytest.raises(CalibrationError):
        Calibration.from_corners(corners + [[0,0],[0,0],[18,-9],[0,0]], info)
    with pytest.raises(CalibrationError):
        Calibration.from_corners(corners, SimpleNamespace(k=[0.]*9))
    with pytest.raises(CalibrationError):
        Calibration.from_corners(corners, SimpleNamespace(k=info.k, distortion_model='equidistant'))
    pose = Calibration.from_corners(corners, info)
    with pytest.raises(CalibrationError):
        pose.intersect(corners[0], pose.origin[2]+.1)
    image = np.zeros((info.height, info.width, 3), np.uint8)
    trace = {}
    result, roi = estimate(image, info, trace)
    assert roi is None and result.fail_code == 'CAL_MARKER_MISS'
    assert result.pick_x_m == result.pick_y_m == result.pick_z_m == 0.
    assert 'calibration_error' in trace


def test_occluded_or_duplicate_worktable_marker_blocks_coordinates():
    from bearing_workcell.overhead import marker_dictionary
    side = 120
    marker = cv2.aruco.generateImageMarker(marker_dictionary(), BENCH['marker_id'], side)
    info, _, _ = synthetic_scene()
    frame = np.full((info.height, info.width, 3), 255, np.uint8)
    frame[200:200+side, 350:350+side] = marker[:, :, None]
    Calibration.from_frame(frame, info)
    occluded = frame.copy()
    occluded[200:200+side, 350:350+side//2] = 150
    duplicate = frame.copy()
    duplicate[200:200+side, 750:750+side] = marker[:, :, None]
    for invalid in (occluded, duplicate):
        result, roi = estimate(invalid, info)
        assert roi is None and result.fail_code == 'CAL_MARKER_MISS'
        assert (result.pick_x_m, result.pick_y_m, result.pick_z_m) == (0., 0., 0.)
