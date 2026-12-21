"""Independent camera projections and arm measurements, never device I/O."""
from copy import deepcopy
import json
from math import cos, sin
from pathlib import Path
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from bearing_workcell import field_calibration as fc
from bearing_workcell.calibration import Calibration, CalibrationError
from bearing_workcell.field_camera import FRAME_ID
from bearing_workcell.settings import BENCH
from bearing_workcell.tray_profile import SUCTION_V2, TEAM_PRINT


def scene(*, distorted=False):
    stamp = NS(sec=100, nanosec=1)
    k = np.array([[972., 0., 639.5], [0., 972., 359.5], [0., 0., 1.]])
    d = np.array([-.11, .02, .001, -.002, .003] if distorted else [0.]*5)
    info = NS(width=1280, height=720, header=NS(stamp=stamp, frame_id=FRAME_ID),
              k=k.ravel().tolist(), d=d.tolist(), distortion_model='plumb_bob')
    # Independently placed 90px square, optical centre and camera transform.
    rotation = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
    origin = np.array([.09, .135, .5404])
    if distorted:
        rotation = cv2.Rodrigues(np.array([.015, .02, .06]))[0] @ rotation
    rvec = cv2.Rodrigues(rotation)[0]
    tvec = -rotation @ origin
    frame = np.full((720, 1280, 3), 185, np.uint8)
    symbol = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 0, 90)
    frame[153:243, 352:442] = symbol[:, :, None]

    def project(xyz):
        return cv2.projectPoints(np.array(xyz), rvec, tvec, k, d)[0].reshape(-1, 2)

    def controls(xy, z):
        points = [[x, y, z] for x, y in xy]
        return np.column_stack((xy, project(points))).tolist()

    side = .051 if distorted else .05
    m = dict(marker_side_m=side, marker_surface_z_m=.0004, measurement_uncertainty_m=.0001,
             tray_floor_m=.0024, conveyor_surface_z_m=.062, pick_xy_m=[.194, -.009],
             bearing_heights_m={'608ZZ': .0069, '606ZZ': .0059, '607ZZ': .0059, 'DUMMY_608': .007},
             camera_checks=dict(table=controls([[.042, .062], [.189, .10], [.064, .239]], 0.),
                                belt=controls([[.162, -.038], [.225, -.026], [.206, .013]], .062)))
    m['pockets_m'] = {name: [[.046+(i%3-1)*.032, y+(i//3-.5)*.032, .0024] for i in range(6)]
                      for name, y in [('SLOT_A', .095), ('SLOT_B', .234)]}
    yaw = np.pi-.025
    base = np.array([.216, .164, .001])
    r = np.array([[cos(yaw), -sin(yaw), 0.], [sin(yaw), cos(yaw), 0.], [0., 0., 1.]])
    table = np.array([[.042, .05, .01], [.208, .066, .063], [.131, .251, .013],
                      [.049, .237, .005], [.201, .023, .065]])
    rows = np.column_stack(((table-base) @ r, table)).tolist()
    m.update(base_fit_m=rows[:3], base_check_m=rows[3:])
    return frame, info, m, project


def test_detect_real_marker_and_teach_without_mutation():
    bgr, info, measured, project = scene()
    saved = deepcopy(measured)
    result = fc.calibrate(bgr, info, measured)
    assert measured == saved
    assert result['status'] == 'candidate_only'
    assert 'tray_profile' not in result  # Rechecking pre-profile measurements stays reproducible.
    offsets = result['workspace_offsets_m']
    assert offsets['so101_base'] == pytest.approx([.216, .164, .001])
    assert result['base_yaw_rad'] == pytest.approx(np.pi-.025)
    assert offsets['slot_a_origin'] == pytest.approx([.046, .095, 0.])
    assert offsets['slot_b_origin'] == pytest.approx([.046, .234, 0.])
    assert offsets['conveyor_pick_zone'] == pytest.approx([.194, -.009, .062])
    assert result['vision']['conveyor_surface_z_m'] == .062
    assert result['pick_top_z_m']['608ZZ'] == pytest.approx(.0689)
    assert result['pick_top_z_m']['606ZZ'] == pytest.approx(.0679)
    for name in ('table', 'belt'):
        assert result['checks'][name]['max_mm'] < 1.5


def test_printed_mat_axes_preserve_world_coordinates_and_live_checks():
    from bearing_workcell.field_vision import checked_pose
    bgr, info, measured, _ = scene()
    original = fc.calibrate(bgr, info, measured)
    # Same synthetic installation, with the printed pattern turned one quarter.
    bgr[153:243, 352:442] = np.rot90(bgr[153:243, 352:442], -1).copy()
    with pytest.raises(CalibrationError):
        fc.calibrate(bgr, info, measured)
    for axes in (None, 'automatic'):
        with pytest.raises(CalibrationError, match='marker_axes'):
            fc.calibrate(bgr, info, dict(measured, marker_axes=axes))
    survey = fc.calibrate(bgr, info, dict(measured, marker_axes='x_right_y_up'))
    assert survey['marker']['marker_axes'] == 'x_right_y_up'
    survey['serial'] = 'TEST'
    pose = checked_pose(bgr, info, 'TEST', survey)
    assert pose.origin == pytest.approx(original['workspace_offsets_m']['camera_d435i'], abs=.0001)
    assert survey['checks']['belt']['max_mm'] < 1.5
    survey['marker']['marker_axes'] = 'x_down_y_right'
    with pytest.raises(CalibrationError):
        checked_pose(bgr, info, 'TEST', survey)


def test_suction_template_and_measured_grid(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    root = Path('logs/dev/survey')
    bgr, info, measured, _ = scene()
    fc._save_capture(root/'frame', bgr, info, 'simulated')
    assert fc.template()['tray_profile'] == TEAM_PRINT
    source = root/'measurements.json'
    fc.main(['--out', str(source), 'template', '--tray-profile', SUCTION_V2])
    blank = json.loads(source.read_text())
    assert blank['tray_profile'] == SUCTION_V2 and blank['tray_floor_m'] is None
    measured.update(tray_profile=blank['tray_profile'], tray_floor_m=.011)
    # Independent v2 dimensions. The two slots have different support heights.
    for slot, y, z in [('SLOT_A', .095, 0.), ('SLOT_B', .234, .0004)]:
        measured['pockets_m'][slot] = [
            [.046+dx, y+dy, z+.011] for dy in (-.027, .027) for dx in (-.035, 0., .035)]
    source.write_text(json.dumps(measured))
    survey = fc._fit(root/'frame', source)
    assert survey['tray_profile'] == SUCTION_V2
    assert survey['tray_floor_m'] == .011
    assert survey['workspace_offsets_m']['slot_b_origin'] == pytest.approx([.046, .234, .0004])
    assert survey['pockets_m'] == measured['pockets_m']
    for change in (dict(tray_profile=TEAM_PRINT), dict(tray_profile='suction'),
                   dict(tray_floor_m=.0024), dict(tray_profile=None)):
        with pytest.raises(CalibrationError):
            fc.calibrate(bgr, info, {**measured, **change})
    measured['pockets_m']['SLOT_A'][1][2] += .002
    with pytest.raises(CalibrationError, match='exceeds limit'):
        fc.calibrate(bgr, info, measured)


def test_off_axis_distorted_held_out_planes_and_non_standard_marker(monkeypatch):
    bgr, info, readings, project = scene(distorted=True)
    half = readings['marker_side_m']/2
    pixels = project([[x, y, .0004] for x, y in
                      [(-half, -half), (-half, half), (half, half), (half, -half)]])
    # Isolate physical scale and pose correction from corner pixel quantization.
    monkeypatch.setattr('bearing_workcell.calibration.marker_corners', lambda image: pixels)
    pose = fc.calibrate(bgr, info, readings)
    assert pose['workspace_offsets_m']['camera_d435i'] == pytest.approx([.09, .135, .5404], abs=1e-6)
    assert pose['checks']['belt']['max_mm'] < .001
    assert pose['checks']['table']['max_mm'] < .001


@pytest.mark.parametrize('fault', [
    'marker_hidden', 'wrong_k', 'frame', 'marker_scale', 'belt_height', 'glare', 'off_image',
    'wrong_serial_frame', 'distortion', 'no_independent', 'overlap', 'reflection', 'base_scale',
    'base_collinear', 'base_single_axis', 'misfit', 'validation', 'uncertainty', 'swapped',
    'wrong_pitch', 'pocket_uncertain', 'overlapping', 'pick_far', 'crop_out', 'invalid_z',
    'nonfinite', 'absent_size', 'same_point', 'repeated', 'marker_control', 'unknown_height',
])
def test_reject_uncertain_geometry(fault, monkeypatch):
    bgr, info, m, _ = scene()
    if fault == 'marker_hidden':
        bgr[:] = 80
    elif fault == 'wrong_k':
        info.k[0] = 0
    elif fault == 'frame':
        bgr = bgr[:360]
    elif fault == 'marker_scale':
        m['marker_side_m'] *= 1.05
    elif fault == 'belt_height':
        m['conveyor_surface_z_m'] += .012
    elif fault == 'glare':
        pose = Calibration.from_frame(bgr, info)
        monkeypatch.setattr(Calibration, 'from_frame', lambda image, info: pose)
        bgr[153:170, 352:442] = 255
        bgr[226:243, 352:442] = 255
    elif fault == 'off_image':
        m['camera_checks']['table'][1][2] = 1450.
    elif fault == 'wrong_serial_frame':
        info.header.frame_id = 'other'
    elif fault == 'distortion':
        info.distortion_model = 'unsupported'
    elif fault == 'no_independent':
        m['base_check_m'] = []
    elif fault == 'overlap':
        m['base_check_m'] = m['base_fit_m'][:1]
    elif fault == 'reflection':
        for row in m['base_fit_m']:
            row[1] *= -1
    elif fault == 'base_scale':
        for row in m['base_fit_m']:
            row[0] *= 1.12
            row[1] *= 1.12
    elif fault == 'base_collinear':
        for row in m['base_fit_m']:
            row[0] = .1
    elif fault == 'base_single_axis':
        for i, row in enumerate(m['base_fit_m']):
            row[0] = .1+1e-6*i
    elif fault == 'misfit':
        m['base_fit_m'][1][5] += .007
    elif fault == 'validation':
        m['base_check_m'][1][5] += .0021
    elif fault == 'uncertainty':
        m['measurement_uncertainty_m'] = .002
    elif fault == 'swapped':
        m['pockets_m']['SLOT_A'], m['pockets_m']['SLOT_B'] = (
            m['pockets_m']['SLOT_B'], m['pockets_m']['SLOT_A'])
    elif fault == 'wrong_pitch':
        m['pockets_m']['SLOT_B'][0][0] -= .006
    elif fault == 'pocket_uncertain':
        m['pockets_m']['SLOT_A'][4][2] += .002
    elif fault == 'overlapping':
        for row in m['pockets_m']['SLOT_B']:
            row[1] -= .057
    elif fault == 'pick_far':
        m['pick_xy_m'][0] = -.12
    elif fault == 'crop_out':
        m['pick_xy_m'][0] = .286
    elif fault == 'invalid_z':
        m['marker_surface_z_m'] = -.01
    elif fault == 'nonfinite':
        m['pockets_m']['SLOT_B'][2][2] = float('nan')
    elif fault == 'absent_size':
        m['bearing_heights_m'].pop('DUMMY_608')
    elif fault == 'same_point':
        m['camera_checks']['table'][1] = m['camera_checks']['table'][0]
    elif fault == 'repeated':
        m['camera_checks']['belt'][2][2:] = m['camera_checks']['belt'][1][2:]
    elif fault == 'marker_control':
        m['camera_checks']['table'][0][:2] = [0., 0.]
    elif fault == 'unknown_height':
        m['bearing_heights_m']['607ZZ'] = None
    with pytest.raises(CalibrationError):
        fc.calibrate(bgr, info, m)


def test_cli_preserves_team_config_and_existing_files(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    folder = Path('logs/dev/field')
    bgr, info, m, _ = scene()
    fc._save_capture(folder, bgr, info, 'simulated')
    output = folder/'config.candidate.json'
    source = folder/'readings.json'
    source.write_text(json.dumps(m))
    params = ['--out', str(output), 'fit', '--capture', str(folder), '--measurements', str(source)]
    fc.main(params)
    before = output.read_bytes()
    assert json.loads(before)['status'] == 'candidate_only'
    with pytest.raises(SystemExit):
        fc.main(params)
    assert output.read_bytes() == before
    for unsafe in ('config.yaml', 'logs/exp/candidate.json'):
        with pytest.raises(SystemExit):
            fc.main(['--out', unsafe, *params[2:]])
        assert not Path(unsafe).exists()
    (folder/'source.png').write_bytes(b'fake')
    with pytest.raises(SystemExit):
        fc.main(['--out', str(folder/'other.json'), *params[2:]])
    assert not (folder/'other.json').exists()
    fc.main(['--out', str(folder/'blank.json'), 'template'])
    assert json.loads((folder/'blank.json').read_text())['pick_xy_m'] == [None, None]


def test_real_profile_with_measured_team_tray_seat(monkeypatch, tmp_path):
    import yaml
    from bearing_workcell import calibration, field_host, settings, team_tray
    monkeypatch.chdir(tmp_path)
    # activate() mutates settings in place. Keep a private copy for the test.
    profile = deepcopy(settings.CFG)
    profile['system']['mode'] = 'real'
    config = tmp_path/'local.yaml'
    config.write_text(yaml.safe_dump(profile))
    local = deepcopy(settings.CFG)
    monkeypatch.setattr(field_host, 'CFG', local)
    monkeypatch.setattr(calibration, 'CFG', local)

    frame, info, measured, _ = scene()
    measured['tray_floor_m'] = team_tray.SEAT
    for slot in fc.SLOTS:
        for center in measured['pockets_m'][slot]:
            center[2] = team_tray.SEAT
    root = Path('logs/dev/real-profile-test')
    fc._save_capture(root, frame, info, 'simulated')
    source = root/'measurement.json'
    source.write_text(json.dumps(measured))
    output = root/'candidate.json'
    fc.main(['--config', str(config), '--out', str(output), 'fit',
             '--capture', str(root), '--measurements', str(source)])
    assert local['system']['mode'] == 'real'
    survey = json.loads(output.read_text())
    assert survey['tray_floor_m'] == pytest.approx(.0121)
    for slot in fc.SLOTS:
        offset = survey['workspace_offsets_m'][slot.lower()+'_origin']
        grid = np.array([[x, y, team_tray.SEAT] for x, y in team_tray.pockets()])
        np.testing.assert_allclose(survey['pockets_m'][slot], grid+offset)

    target = root/'measured.yaml'
    options = ['--config', str(config), '--out', str(target), 'apply', '--survey', str(output),
               '--capture', str(root), '--measurements', str(source)]
    fc.main(options)
    staged = yaml.safe_load(target.read_text())
    assert yaml.safe_load(config.read_text()) == profile
    expected = deepcopy(profile)
    for section in ('vision', 'workspace_offsets_m'):
        expected[section].update(survey[section])
    assert staged == expected
    with pytest.raises(SystemExit):
        fc.main(options)
    assert yaml.safe_load(target.read_text()) == expected
    options[3] = 'logs/exp/not-allowed.yaml'
    with pytest.raises(SystemExit):
        fc.main(options)
    options[3] = str(root/'rejected.yaml')
    survey['workspace_offsets_m']['conveyor_pick_zone'][0] += .001
    output.write_text(json.dumps(survey))
    with pytest.raises(SystemExit):
        fc.main(options)
    assert not Path(options[3]).exists()
