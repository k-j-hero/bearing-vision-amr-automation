"""Independent fixture tests. Do not open a USB device or contact any ROS participant."""
import hashlib
import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from bearing_workcell.arm import joint_limits, motion_seconds
from bearing_workcell.conveyor import Registers, State
from bearing_workcell.hardware import handoff_check, servo_speed
from bearing_workcell.inspection import estimate
from bearing_workcell.kinematics import solve, forward
from bearing_workcell.overhead import project, marker_dictionary
from bearing_workcell.pick_action import supported
from bearing_workcell.review import recheck
from bearing_workcell.settings import BENCH, CFG, OFFSETS, SHARE
from bearing_workcell.survey import pattern
from bearing_workcell.tray import blank, pockets
from bearing_interfaces.action import PickPlace


def test_conveyor_one_feed_per_request():
    reg = Registers()
    for k in range(1,101):
        reg.setValues(6, 0, [0])
        reg.setValues(6, 0, [1])
        assert reg.state == State.MOVING
        reg.setValues(6, 0, [1])
        reg.transition(State.DONE)
        reg.setValues(6, 0, [1])
        assert reg.state == State.DONE and reg.sequence == k
        reg.setValues(6, 0, [0])
        assert reg.state == State.IDLE


def test_conveyor_fault():
    reg = Registers()
    with pytest.raises(ValueError):
        reg.setValues(6, 1, [3])
    reg.setValues(6, 0, [2])
    assert reg.state == State.FAULT
    reg.emergency(True)
    reg.setValues(6, 0, [0])
    reg.setValues(6, 0, [1])
    assert reg.state == State.FAULT and reg.sequence == 0
    reg.emergency(False)
    reg.setValues(6, 0, [0])
    assert reg.state == State.IDLE and reg.sequence == 0


@pytest.mark.parametrize('slot', ['slot_a_origin','slot_b_origin'])
@pytest.mark.parametrize('idx', range(6))
def test_vertical_targets(slot, idx):
    dx, dy = pockets()[idx]
    x, y, _ = OFFSETS[slot]
    release = BENCH['tray']['floor_m'] + BENCH['bearings']['608ZZ'][2]/2 + BENCH['handoff']['drop_clearance_m']
    for z in [release, BENCH['handoff']['pre_place_m']]:
        p = [x+dx, y+dy, z]
        q = solve(*p)
        xyz, _ = forward(q)
        assert np.linalg.norm(xyz*np.array([-1,-1,1])+OFFSETS['so101_base']-p) < 0.0003
        start = BENCH['park_rad']
        duration = motion_seconds(start, q, joint_limits())
        assert 1.5*max(abs(np.array(q)-start))/duration <= servo_speed()*CFG['safety_limits']['so101_max_vel_scale']+1e-9


def test_reject_invalid_geometry():
    for x in (np.nan, 1, np.inf):
        with pytest.raises(ValueError):
            solve(x,0,0)
    with pytest.raises(ValueError):
        handoff_check(OFFSETS['slot_a_origin'], 0.51)
    with pytest.raises(ValueError):
        handoff_check(OFFSETS['conveyor_pick_zone'], 0.13)


def test_assets_and_tray():
    directory = SHARE/'models/so101'
    for line in (directory/'SHA256SUMS').read_text().splitlines():
        sha, item = line.split()
        assert hashlib.sha256((directory/item).read_bytes()).hexdigest() == sha
    for coupon, w in [(True,38), (False,125)]:
        mesh = blank(coupon)
        assert np.allclose(np.ptp(mesh.reshape(-1,3), axis=0)*1000, (w,90,8.3))


def test_measurement_bias():
    points = np.array([[0,0],[50,0],[0,70],[50,70]])
    result = pattern(points, points+[4,-3])
    assert result['bias_mm'] == [4,-3] and result['raw_max_mm'] == 5 and result['fit_max_mm']==0
    with pytest.raises(ValueError):
        pattern(points, points[:,::-1])
    with pytest.raises(ValueError):
        pattern(points[:2], points[:2])


def test_optical_faults():
    f = 320/math.tan(BENCH['camera_hfov_rad']/2)
    info = SimpleNamespace(width=640, height=360, k=[f,0,320,0,f,180,0,0,1])
    img = np.full((360,640,3), 120, np.uint8)
    assert estimate(img, info)[0].fail_code == 'CAL_MARKER_MISS'
    u,v = np.rint(project((0,0,0),info)).astype(int)
    marker = cv2.aruco.generateImageMarker(marker_dictionary(), BENCH['marker_id'], 42)
    img[v-30:v+30,u-30:u+30] = 255
    img[v-21:v+21,u-21:u+21] = marker[:,:,None]
    assert estimate(img, info)[0].part_type == 'UNKNOWN'
    x,y,z = OFFSETS['conveyor_pick_zone']
    u,v = np.rint(project((x,y,z+BENCH['bearings']['608ZZ'][2]/2),info)).astype(int)
    img[v-18:v+18,u-18:u+18] = 255
    assert estimate(img, info)[0].fail_code == 'VIS_GLARE_FAIL'


def test_inspection_integrity(tmp_path):
    (tmp_path/'source.jpg').write_bytes(b'changed')
    with pytest.raises(ValueError, match='checksum'):
        recheck(tmp_path/'inspection.json', dict(camera={}, mode='sim', sha256='wrong'))


def test_action_guard():
    x, y, belt = OFFSETS['conveyor_pick_zone']
    g = PickPlace.Goal(part_type='608ZZ', verdict='OK', target_slot='SLOT_A', pocket_idx=0,
                       pick_x_m=x, pick_y_m=y, pick_z_m=belt+BENCH['bearings']['608ZZ'][2],
                       pick_mode='DETERMINISTIC')
    assert supported(g)
    for attr, value in [('verdict','NG'), ('target_slot','SLOT_B'), ('pocket_idx',6),
                        ('pick_x_m',float('nan')), ('pick_z_m',belt), ('pick_mode','PAI_STATIC')]:
        old = getattr(g,attr)
        setattr(g,attr,value)
        assert not supported(g)
        setattr(g,attr,old)


def test_humble_log_levels():
    from bearing_workcell.watch import level_value
    from rcl_interfaces.msg import Log
    assert level_value(Log.INFO) < level_value(Log.WARN) < level_value(Log.ERROR)
    assert level_value(Log(level=40).level) == level_value(Log.ERROR)


@pytest.mark.parametrize('response,route', [
    (('608ZZ','OK','NONE'),'ACCEPT'),
    (('608ZZ','NG','NONE'),'DEFECT'),
    (('606ZZ','OK','NONE'),'WRONG_SIZE'),
    (('607ZZ','NG','NONE'),'WRONG_SIZE'),
    (('UNKNOWN','NONE','NONE'),'HOLD'),
    (('608ZZ','OK','CAL_MARKER_MISS'),'HOLD'),
    (('608ZZ','NONE','NONE'),'HOLD'),
    (('UNKNOWN','NONE','VIS_GLARE_FAIL'),'HOLD'),
])
def test_vision_routes(response, route):
    from bearing_workcell.vision_score import disposition
    assert disposition(response,'608ZZ') == route
