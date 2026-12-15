"""F-C05a print geometry. No ROS graph, real serial or motion commands."""
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import numpy as np
import pytest

from bearing_workcell import team_tray as tray
from bearing_workcell.settings import BENCH


@pytest.fixture(scope='module')
def shell():
    return tray.design()


def test_print_topology_and_volume(shell):
    assert 0 < tray.check_shell(shell)*1.24e6 < 70
    with pytest.raises(ValueError):
        tray.check_shell(shell[1:])
    other = shell.copy()
    other[0] = other[0, ::-1]
    with pytest.raises(ValueError):
        tray.check_shell(other)


def test_team_datums_and_open_insert_independent(shell):
    cloud = np.unique(shell.reshape(-1, 3), axis=0)*1000
    np.testing.assert_allclose(np.ptp(cloud[cloud[:, 2] <= 18.00001], axis=0), [125, 90, 18])
    assert cloud[:, 2].max() == pytest.approx(43)
    shoulder = cloud[np.isclose(cloud[:, 2], 41)]
    np.testing.assert_allclose(np.unique(shoulder[:, 0]), [-7.5, -5.5, 5.5, 7.5])
    assert tray.T['floor_m'] == .0024
    assert tray.SEAT == pytest.approx(.0121)
    for x, y in np.array(tray.pockets())*1000:
        rel = cloud-[x, y, 0]
        r = np.linalg.norm(rel[:, :2], axis=1)
        for z, expected in [(12.1, 11.5), (17, 11.5), (18, 12.5)]:
            rim = rel[np.isclose(rel[:, 2], z) & np.isclose(r, expected)]
            assert len(rim) == 98
            assert np.abs(rim[:, 1]).min() == pytest.approx(6)
        ends = rel[np.isclose(rel[:, 2], 8) & np.isclose(abs(rel[:, 0]), 8.5) & (r < 12)]
        assert len(ends) == 50 and np.ptp(ends[:, 1]) == pytest.approx(12)
        assert np.count_nonzero(np.isclose(rel[:, 2], 0) & np.isclose(r, 6.5)) == 96
        for _, od, h, _ in BENCH['bearings'].values():
            assert tray.THROUGH_R < od/2 < tray.INNER
            assert (tray.SEAT+h) >= tray.TOP


def test_export_and_units_match(tmp_path, shell):
    tray.export(tmp_path)
    for units, scale in [('m', 1.), ('mm', 1000.)]:
        triangles = np.fromfile(tmp_path/f'team-tray-{units}.stl', offset=84,
                                dtype=[('n', '<f4', 3), ('xyz', '<f4', (3, 3)), ('tag', '<u2')])
        np.testing.assert_allclose(triangles['xyz']/scale, shell, atol=1e-8)
    with ZipFile(tmp_path/'team-tray.3mf') as zf:
        src = ET.fromstring(zf.read('3D/3dmodel.model'))
    assert src.get('unit') == 'millimeter'
    xyz = np.array([[float(v.get(k)) for k in 'xyz'] for v in src.iterfind('.//{*}vertex')])
    idx = [[int(t.get(k)) for k in ('v1', 'v2', 'v3')] for t in src.iterfind('.//{*}triangle')]
    np.testing.assert_allclose(xyz[idx], shell*1000, atol=1e-6)
    with pytest.raises(FileExistsError):
        tray.export(tmp_path)


def test_flag_grasp_and_neighbours_without_altering_drive(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import check_team_tray as check
    jaws = check.check_jaws()
    assert jaws['configured']['neighbour_x_mm'] < 0
    assert min(jaws['candidate'].values()) > 0
    assert all(min(g.values()) > 0 for g in jaws['positive_separation_at_hold_mm'].values())
    paths = check.check_motion()
    before, after = ([p for p in paths if p['approach_mm'] == h] for h in (42., 48.))
    assert len(before) == len(after) == 36
    assert min(p['handle_mm'] for p in before) < 0
    assert min(p['handle_mm'] for p in after) > 0
    assert BENCH['handoff']['open_rad'] == .12
