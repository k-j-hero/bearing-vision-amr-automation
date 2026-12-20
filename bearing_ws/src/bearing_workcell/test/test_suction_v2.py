"""Part B's supplied CAD and Part A's survey, preflight and runtime must agree."""
from copy import deepcopy
import json
from pathlib import Path

import numpy as np
import pytest

from bearing_workcell import field_host
from bearing_workcell.field_runtime import check_print
from bearing_workcell.settings import OFFSETS
from bearing_workcell.tray_profile import SUCTION_V2, TEAM_PRINT, V2, V2_STL, profile_for


@pytest.fixture(scope='module')
def api():
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
        import field_tray
        yield field_tray


def test_field_templates_and_previous_unlabelled_surveys(tmp_path):
    assert field_host.main(['template', str(tmp_path/'new')]) == 0
    measurements = json.loads((tmp_path/'new/measurements.json').read_text())
    assert profile_for(measurements) == V2
    assert measurements['tray_floor_m'] is None
    assert profile_for({}).name == TEAM_PRINT
    assert field_host.main(['template', str(tmp_path/'old'), '--tray-profile', TEAM_PRINT]) == 0
    assert profile_for(json.loads((tmp_path/'old/measurements.json').read_text())).name == TEAM_PRINT
    for name in (None, 'suction', '', False):
        with pytest.raises(ValueError):
            profile_for({'tray_profile': name})


def test_mesh_datum_and_all_six_through_bores(api, tmp_path):
    path = Path(__file__).resolve().parents[2]/'bearing_logistics/meshes/tray'/V2_STL
    if not path.is_file():
        pytest.skip('Requires the Part B source mesh')
    volume, _ = api.verify_v2(path)
    assert volume*1e6 == pytest.approx(91.701, abs=.001)
    faces = np.fromfile(path, offset=84, dtype=[
        ('n', '<f4', 3), ('xyz', '<f4', (3, 3)), ('tag', '<u2')])['xyz']
    points = np.unique(faces.reshape(-1, 3), axis=0).astype(float)
    np.testing.assert_allclose(np.ptp(points, axis=0), [.125, .09, V2.height_m], atol=1e-7)
    floor = points[points[:, 2] == 0, :2]
    for x, y in V2.pockets():
        ring = floor[np.linalg.norm(floor-[x, y], axis=1) < .009]
        assert len(ring) == 72
        np.testing.assert_allclose(ring.mean(axis=0), [x, y], atol=1e-7)
        seat = points[np.isclose(points[:, 2], V2.seat_m), :2]
        assert np.isclose(np.linalg.norm(seat-[x, y], axis=1), .0115).sum() >= 96
    wrong = tmp_path/V2_STL
    wrong.write_bytes(path.read_bytes()[:-1])
    with pytest.raises(ValueError, match='Unreviewed'):
        api.verify_v2(wrong)


@pytest.fixture
def measurements(api):
    return dict(tray_profile=SUCTION_V2, pockets=api.reference(SUCTION_V2),
                xy_error_mm=.3, z_error_mm=.5, handle_error_mm=.5)


def test_profile_mismatch_is_rejected_before_planning(api, measurements, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    path = tmp_path/'wrong.json'
    path.write_text(json.dumps(measurements))
    with pytest.raises(ValueError, match='disagree'):
        api.review(Path('logs/dev/out'), path)
    with pytest.raises(ValueError, match='datum'):
        api.validate(dict(measurements, pockets=api.reference()))
    assert not (tmp_path/'logs/dev/out').exists()


def test_v2_report_and_runtime_binding(api, measurements, tmp_path, monkeypatch):
    if not (Path(api.__file__).resolve().parents[2]/'bearing_logistics/meshes/tray'/V2_STL).is_file():
        pytest.skip('Requires the Part B source mesh')
    monkeypatch.chdir(tmp_path)
    path = tmp_path/'synthetic.json'
    path.write_text(json.dumps(measurements))
    folder = Path('logs/dev/v2')
    report = api.review(folder, path, max_od_mm={'606ZZ': 17., '607ZZ': 18.9, '608ZZ': 21.9},
                        tray_profile=SUCTION_V2)
    assert report['geometry_only'] and not report['motion_authorized']
    assert report['screens'] == {}  # No results from the unrelated T-handle design.
    result = report['corrected']
    assert result['evaluated'] == 36 and result['rejected'] == 0
    assert result['minimum_mm']['jaw_wall'] > 0 and result['minimum_mm']['part_wall'] > 0
    assert max(r['open_rad'] for r in result['cases']) <= V2.open_limit_rad
    survey = dict(tray_profile=SUCTION_V2, pockets_m={})
    for slot in ('SLOT_A', 'SLOT_B'):
        x, y, z = OFFSETS[slot.lower()+'_origin']
        survey['pockets_m'][slot] = [[x+dx, y+dy, z+V2.seat_m] for dx, dy in V2.pockets()]
    assert check_print(report, survey)['tray_profile'] == SUCTION_V2
    with pytest.raises(ValueError, match='profiles disagree'):
        check_print(report, dict(survey, tray_profile=TEAM_PRINT))
    with pytest.raises(ValueError, match='mesh'):
        check_print(dict(report, export_sha256={}), survey)
    unsafe = deepcopy(report)
    unsafe['corrected']['cases'][0]['open_rad'] = .18
    with pytest.raises(ValueError, match='gripper opening'):
        check_print(unsafe, survey)
    for key in ('jaw_wall', 'part_wall', 'jaw_slot', 'jaw_handle'):
        incomplete = deepcopy(report)
        del incomplete['corrected']['cases'][0]['margins_mm'][key]
        with pytest.raises(ValueError, match='Unverified'):
            check_print(incomplete, survey)
