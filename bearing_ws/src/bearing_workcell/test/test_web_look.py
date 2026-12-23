"""Part B's web viewer scene behind the live observer."""
import json
from math import degrees, hypot, pi
import xml.etree.ElementTree as ET

import pytest

from bearing_workcell import twin_cell, twin_view as view, web_look as look
from bearing_workcell.settings import BENCH, OFFSETS


@pytest.fixture
def web():
    offsets, yaw = dict(OFFSETS), BENCH['base_yaw_rad']
    look.apply()
    yield
    OFFSETS.clear()
    OFFSETS.update(offsets)
    BENCH['base_yaw_rad'] = yaw


def test_layout_is_close_to_the_numbers_on_the_page():
    at = look.layout()
    assert hypot(*(at['b']-at['a'])) == pytest.approx(140, abs=.05)
    assert at['arm'] == pytest.approx((242.8, 169.7), abs=13) and degrees(at['yaw']) % 360 == pytest.approx(173.6, abs=1)
    cx, cy = look.CONVEYOR
    assert abs(at['pick'][0]-cx) < 40 and at['pick'][1]-cy < 140 and at['pick'][1]-1000*twin_cell.FEED_M-cy > -147
    assert at['dock'] == pytest.approx((-133.95, 435.09), abs=.1) and at['seat'] == pytest.approx(3)
    assert at['ng'] == pytest.approx((219., 333.8), abs=.1)             # part B's taught NG_ZONE, 12/23


def test_taught_pockets_end_on_the_drawn_trays(web):
    path = twin_cell.logistics_share()/'config/so101_12pockets_ik_real.json'
    places = {k: v for k, v in json.loads(path.read_text())['poses'].items() if k.endswith('_PLACE')}
    assert len(places) == 12
    for name, ticks in places.items():
        x, y, _ = twin_cell.jaw_point([(t-2048)*2*pi/4096 for t in ticks], BENCH['base_yaw_rad'])
        ox, oy, _ = OFFSETS['slot_a_origin' if 'SLOT_A' in name else 'slot_b_origin']
        assert min(hypot(x-ox-dx, y-oy-dy) for dx, dy in twin_cell.V2.pockets()) < .007, name       # SLOT_B_P5 was trimmed by hand on site


@pytest.mark.parametrize('camera', [False, True])
def test_world_is_still_display_only(tmp_path, web, camera):
    data = ET.fromstring(view.scene(tmp_path, BENCH['base_yaw_rad'], '/t', look='web', camera=camera))
    names = [m.get('name') for m in data.iter('model')]
    assert {'field_layout', 'so101', 'dobot_view', 'tb3_view', 'live_arm', 'live_dobot', 'live_tb3'} <= set(names)
    assert 'test_cell' not in names and not data.findall('.//collision')
    assert len(data.findall('.//sensor')) == camera
    assert all(p.findtext('ros/namespace').startswith('/t') for p in data.iter('plugin'))


def test_silent_robots_park_out_of_the_shared_zone(web):
    pose = look.Rest().pose
    assert twin_cell.cup(pose['dobot'])[1] < (look.DOBOT[1]-140)/1000
    assert set(look.Rest.lamps({}, None).values()) == {None}


def test_part_moves_only_while_the_belt_does(web):
    objects, stop = twin_cell.Objects(0.), OFFSETS['conveyor_pick_zone'][1]

    def y(belt, now):
        return objects.update({'belt': belt}, now)[twin_cell.PART][1]
    assert y('MOVING', 0.) == pytest.approx(stop-twin_cell.FEED_M)
    half = y('MOVING', twin_cell.FEED_S/2)
    assert half == pytest.approx(stop-twin_cell.FEED_M/2)
    assert y('FAULT', 5.) == y(None, 60.) == half              # stopped on the way
    assert y('MOVING', 61.) == half                             # and goes on from there
    assert y('MOVING', 62.) > half
    assert y('DONE', 62.1) == stop == y('IDLE', 62.2)


def test_missed_done_still_ends_at_the_pick_point(web):
    for last in ({'belt': 'IDLE'}, {'cell': ['PICK', 'IDLE', False, ['LOADING', 0], ['READY_EMPTY', 0]]}):
        objects = twin_cell.Objects(0.)
        objects.update({'belt': 'MOVING'}, 0.)
        objects.update({'belt': 'MOVING'}, twin_cell.FEED_S*(.95 if 'belt' in last else .5))
        assert objects.update(last, 9.)[twin_cell.PART][1] == OFFSETS['conveyor_pick_zone'][1]
