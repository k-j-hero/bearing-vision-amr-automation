"""The photographed bench behind the live observer."""
import json
from math import atan2, cos, degrees, pi, sin
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from bearing_workcell import field_look as look, field_twin as twin, kinematics, twin_cell, twin_view as view
from bearing_workcell.settings import ARM, BENCH, OFFSETS

POCKETS = json.loads((Path(__file__).resolve().parents[1]/'so101_field/data/pockets12.json').read_text())


def radians_of(ticks):
    return [(t-2048)*2*pi/4096 for t in ticks]


@pytest.fixture
def bench():
    """apply() edits the shared settings for a whole process, so put them back."""
    offsets, yaw = dict(OFFSETS), BENCH['base_yaw_rad']
    look.apply()
    yield
    OFFSETS.clear()
    OFFSETS.update(offsets)
    BENCH['base_yaw_rad'] = yaw


def test_arm_pose_is_the_fit_of_the_taught_seats():
    taught, drawn = [], []
    for slot, (x, y) in zip(('SLOT_A', 'SLOT_B'), look.C['trays']):
        for i, (dx, dy) in enumerate(twin_cell.V2.pockets()):
            p, _ = kinematics.forward(radians_of(POCKETS['pockets'][slot][i]['seat']))
            taught.append(1000*np.array(p[:2]))
            drawn.append((x+1000*dx, y+1000*dy))
    a, b = np.mean(taught, 0), np.mean(drawn, 0)
    h = (np.array(taught)-a).T @ (np.array(drawn)-b)
    t = atan2(h[0, 1]-h[1, 0], h[0, 0]+h[1, 1])
    r = np.array([[cos(t), -sin(t)], [sin(t), cos(t)]])
    assert degrees(t) == pytest.approx(look.C['so101']['yaw_deg'], abs=.01)
    assert b-r @ a == pytest.approx(look.C['so101']['xy'], abs=.1)
    assert np.linalg.norm((np.array(taught)-a) @ r.T+b-drawn, axis=1).max() < 5


def test_taught_belt_pose_ends_on_the_drawn_belt(bench):
    x, y, z = (1000*v for v in twin_cell.jaw_point(radians_of(POCKETS['belt']), BENCH['base_yaw_rad']))
    assert (x, y) == pytest.approx(look.C['pick_xy'], abs=1)
    assert 0 < z+look.C['floor']-look.C['belt_top'] < 7
    cx, cy = look.C['conveyor']
    assert abs(x-cx) < 50 and abs(y-cy) < 113 and abs(y-1000*twin_cell.FEED_M-cy) < 113


@pytest.mark.parametrize('camera', [False, True])
def test_world_is_still_display_only(tmp_path, bench, camera):
    data = ET.fromstring(view.scene(tmp_path, BENCH['base_yaw_rad'], '/t', look='bench', camera=camera))
    names = [m.get('name') for m in data.iter('model')]
    assert {'field_layout', 'so101', 'dobot_view', 'tb3_view', 'live_arm', 'live_dobot', 'live_tb3'} <= set(names)
    assert 'test_cell' not in names and not data.findall('.//collision')
    assert len(data.findall('.//sensor')) == camera
    assert all(p.findtext('ros/namespace').startswith('/t') for p in data.iter('plugin'))


def test_parked_arm_fits_the_display_joints(tmp_path):
    data = ET.fromstring(view.scene(tmp_path, 0., '/t'))
    for name, angle in zip(ARM, look.Rest().pose['arm'], strict=True):
        limit = data.find(f".//joint[@name='{name}']/axis/limit")
        assert float(limit.findtext('lower')) < angle < float(limit.findtext('upper'))


def test_silent_robots_stand_still_without_a_live_lamp(bench):
    rest = look.Rest()
    parked = list(rest.pose['arm'])
    assert rest.fill({})['arm'] == parked
    assert set(rest.lamps({}, None).values()) == {None}
    seen = [0.]*6
    lamps = rest.lamps({'arm': seen}, None)
    assert lamps['live_arm'] and not lamps['live_dobot'] and not lamps['live_tb3']
    rest.fill({'arm': seen})
    assert rest.fill({})['arm'] == seen


@pytest.mark.parametrize('amr, drawn', [('WAIT_TRAY', False), ('TRAY_LOADED', True)])
def test_loaded_tb3_counts_as_docked_without_a_marker(amr, drawn):
    state = twin.Observations()
    end = twin.monotonic()+9
    state.values = dict(cell=(1, end, ['IDLE', amr, False, ['ON_AMR', 6], ['READY_EMPTY', 0]]), odom=(1, end, [4., 1., .5]))
    assert state.snapshot().get('tb3') == (pytest.approx(twin_cell.docked_base()) if drawn else None)


def test_picture_is_replaced_whole(tmp_path):
    path = tmp_path/'a.jpg'
    view.save(path, b'not a picture')
    assert not path.exists()
    view.save(path, b'\xff\xd8 1')
    assert path.read_bytes() == b'\xff\xd8 1' and list(tmp_path.iterdir()) == [path]


def test_look_needs_a_mode_it_can_place(capsys):
    start = '946,850,3074,2856,1984,2266'           # read from the resting arm on 2026-12-22
    assert look.Rest(twin.ticks(start)).pose['arm'][0] == pytest.approx(-1.690, abs=.001)
    for wrong in (['--demo', '--look'], ['--nominal', '--picture', 'a.jpg'], ['--nominal', '--arm-start', start],
                  ['--nominal', '--look', '--arm-start', '946,850'], ['--nominal', '--look', '--arm-start', '0'+',2048'*5]):
        with pytest.raises(SystemExit):
            twin.main(['--view-domain', '92', *wrong])


def test_dobot_page_angles():
    home = twin.page_joints(dict(j1=.05, j2=3.08, j3=13.7))
    assert home == pytest.approx(twin_cell.DOBOT_HOME, abs=.002)
    assert twin.page_joints(dict(j1=0., j2=2.5, j3=89.45)) is None          # read before homing
    with pytest.raises(ValueError):
        twin.dobot_page('http://127.0.0.1:8090/api/home', {})


def test_tb3_said_to_be_docked_follows_odometry_without_a_marker():
    def base(state, x, y, yaw):
        state.accept('odom', twin.time_ns(), [x, y, yaw], 1.)
        return state.snapshot().get('tb3')
    assert base(twin.Observations(), 1.3, -.4, .5) is None
    state = twin.Observations(docked=True)
    dock = twin_cell.docked_base()
    assert base(state, 1.3, -.4, .5) == pytest.approx(dock, abs=1e-9)
    moved = base(state, 1.3-.25*cos(.5), -.4-.25*sin(.5), .5)       # 25 cm straight back
    assert moved == pytest.approx((dock[0]-.25*cos(dock[2]), dock[1]-.25*sin(dock[2]), dock[2]), abs=1e-9)
