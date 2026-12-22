"""Offline checks of the overhead-view IK cell. No serial port or camera."""
import json
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import pytest

from bearing_workcell import ik_cell as C
from bearing_workcell.field_arm import ArmFault

ROOT = Path(__file__).resolve().parents[1]
TABLE = ROOT/'so101_field/data/pockets12.json'
SERVO = ROOT/'field_handoff/20261222/approach/current.json'
VIEW = ROOT/'so101_field/data/camera50.json'
PICK = (.1995, -.037)
TRAYS = C.design_trays()
POCKETS = [(s, i) for s in ('SLOT_A', 'SLOT_B') for i in range(6)]


@pytest.fixture
def fit(tmp_path):
    path = tmp_path/'fit.json'
    path.write_text(json.dumps(dict(zero_ticks=[2048]*5, base_m=[.2148, .165], jaw_open=2380,
                                    jaw_closed=2160, held_out_mm={})))
    return C.Fit.load(path, SERVO)


def test_view_round_trip():
    view = C.View(VIEW)
    assert np.allclose(view.table(view.pixel((.08, .2, .018)), .018), (.08, .2), atol=2e-4)


def test_belt_photo():
    """Bench photo of one metal 608ZZ on the belt. Reference is the hand-read centre."""
    img = cv2.imread(str(Path(__file__).parent/'data/belt_608.jpg'))
    xy, width, _ = C.find_belt_part(img, C.View(VIEW))
    assert np.hypot(*(xy-PICK)) < .003 and abs(width-.022) < .003


def test_tray_outline_matches_the_independent_calibration():
    """camera50.json holds tray centres fitted earlier by another method."""
    old = json.loads(VIEW.read_text())['tray_centers_xy_yaw_mm_rad']
    trays = C.measure_trays(cv2.imread(str(Path(__file__).parent/'data/belt_608.jpg')), C.View(VIEW))
    for got, ref in zip(trays.values(), old):
        assert np.hypot(got[0]*1000-ref[0], got[1]*1000-ref[1]) < 1.


def test_placed_part_in_a_real_photo_pair():
    a1 = ROOT/'field_handoff/20261222/a1'
    empty, full = (cv2.imread(str(a1/n)) for n in ('empty.png', 'full.png'))
    view = C.View(VIEW)
    assert C.placed_error(empty, full, view, C.pocket_xy(TRAYS, 'SLOT_A', 0)) < .003
    assert C.placed_error(empty, full, view, C.pocket_xy(TRAYS, 'SLOT_A', 1)) is None


@pytest.mark.parametrize('slot,idx', POCKETS)
def test_every_pocket_has_a_checked_path(fit, slot, idx):
    park, steps = C.plan(fit, TRAYS, PICK, slot, idx)
    assert steps[-1][1] == park
    release = next(q for s, q in steps if s == 'RELEASE')
    p, tilt = fit.tcp(release)
    assert np.linalg.norm(p[:2]-C.pocket_xy(TRAYS, slot, idx)) < .001 and tilt < 1.5


def test_simulated_cycle_stays_in_budget(fit):
    park, steps = C.plan(fit, TRAYS, PICK, 'SLOT_B', 3)
    arm = C.sim_arm(fit, park, lambda: True)
    arm._estop = False
    phases, start = [], monotonic()
    C.run(arm, steps, lambda p, _: phases.append(p), start+15)
    print('seconds', monotonic()-start)
    assert phases == ['APPROACH_PICK', 'GRASP', 'MOVE_PLACE', 'RELEASE']


def test_lost_permit_stops_the_sequence(fit):
    park, steps = C.plan(fit, TRAYS, PICK, 'SLOT_A', 0)
    end = monotonic()+1
    arm = C.sim_arm(fit, park, lambda: monotonic() < end)
    arm._estop = False
    with pytest.raises(ArmFault):
        C.run(arm, steps, lambda *_: None, monotonic()+15)
    assert arm.interrupted and arm.hold_verified is not None


def test_fit_recovers_zeros_and_base(fit):
    fit.zero = np.array([2010., 2100., 1990., 2075., 2048.])
    fit.base = np.array([.222, .160])
    rng, poses = np.random.default_rng(1), {}
    for n in ('CAL_A1', 'CAL_A3', 'CAL_A5', 'CAL_B2', 'CAL_B4', 'CAL_B6'):
        q = fit.solve(*C.pocket_xy(TRAYS, 'SLOT_'+n[4], int(n[5])-1), C.SEAT_Z+C.GRIP_H, 2160)
        poses[n] = [int(t+e) for t, e in zip(q, rng.integers(-5, 6, 6))]
    poses['CONV_PICK'] = fit.solve(*PICK, C.BELT_Z+C.GRIP_H, 2160)
    out = C.fit_poses(poses, TRAYS, PICK, (.215, .165))
    assert max(out['held_out_mm'].values()) < 5


def test_taught_table_matches_controller_order(fit):
    """A reversed row would leave a 48 mm mean error. No rotation or shift can hide a mirror."""
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    a = np.array([fit.tcp(t.pockets[s][i]['seat'])[0][:2] for s, i in POCKETS])*1000
    b = np.array([C.pocket_xy(TRAYS, s, i) for s, i in POCKETS])*1000
    a, b = a-a.mean(0), b-b.mean(0)
    u, _, v = np.linalg.svd(a.T @ b)
    turn = v.T @ np.diag([1, np.linalg.det(v.T @ u.T)]) @ u.T
    assert np.linalg.norm(a @ turn.T-b, axis=1).max() < 6


@pytest.mark.parametrize('slot,idx', POCKETS)
def test_taught_path_is_clear_when_axes_arrive_together(fit, slot, idx):
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    previous = t.park
    seat = fit.tcp(t.pockets[slot][idx]['seat'])[0]
    for stage, q, *_ in t.plan(slot, idx):
        assert all(a.min_tick <= v <= a.max_tick for a, v in zip(fit.axes, q))
        path = [fit.tcp(np.array(previous)+(np.array(q)-previous)*f)[0] for f in np.linspace(0, 1, 40)]
        if stage == 'TRANSFER' or stage == 'CLEAR' and q != t.park:
            # Tray wall top is 13 mm above the seat; the held part hangs 3 mm below the TCP.
            assert min(p[2] for p in path)-seat[2] > .030
        if stage == 'RAISE' or stage == 'LOWER' and q != [*t.pockets[slot][idx]['above'], t.jaw['hold']]:
            assert max(np.hypot(*(p[:2]-seat[:2])) for p in path) < .004
        previous = q


def test_axes_arrive_together(fit):
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    arm = C.sim_arm(fit, t.park, lambda: True)
    arm._estop = False
    t.widen(arm)
    goal = t.plan('SLOT_A', 0)[0][1]
    arm.move([a.angle(v) for a, v in zip(fit.axes, goal)], deadline=monotonic()+5, speed=700)
    times = [abs(g-s)/v for g, s, v in zip(goal, t.park, arm._bus.speed) if v > 20]
    assert max(times)-min(times) < .05
    with pytest.raises(ArmFault):
        arm.move([a.angle(v) for a, v in zip(fit.axes, t.park)], deadline=monotonic()+5, speed=1000)


def test_real_arm_refuses_still_images():
    base = ['serve', 'x', '--servo', 'x', '--camera-model', 'x', '--taught', 'x', '--real', '--camera']
    for cameras in (['a.jpg', '--belt-camera', 'c.json'], ['/dev/video0', '--belt-camera', 'b.png']):
        with pytest.raises(SystemExit):
            C.main(base+cameras)


@pytest.mark.parametrize('spot', range(4))
def test_reject_path_is_clear_and_lands_in_the_drawn_area(fit, spot):
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    with pytest.raises(C.CellError):
        t.plan('NG_ZONE', spot)                 # nothing until the spots are calculated
    t.reach_ng(fit)
    walls = np.array([fit.tcp(t.pockets[s][i]['seat'])[0] for s, i in POCKETS])
    previous = t.park
    for n, (stage, q, *_) in enumerate(t.plan('NG_ZONE', spot)):
        assert all(a.min_tick <= v <= a.max_tick for a, v in zip(fit.axes, q))
        assert max(abs(np.array(q)-previous)) <= 1400
        path = np.array([fit.tcp(np.array(previous)+(np.array(q)-previous)*f)[0] for f in np.linspace(0, 1, 40)])
        if n >= 6:                              # after the pick: over a tray only well above its walls
            near = np.min(np.linalg.norm(path[:, None, :2]-walls[None, :, :2], axis=2), axis=1) < .045
            assert np.all(path[near, 2] > walls[:, 2].max()+.030)
        if stage in ('LOWER', 'RAISE') and q != [*t.reject[spot]['high'], t.jaw['release']]:
            assert max(np.hypot(*(path[:, :2]-path[-1, :2]).T)) < .006
        previous = q
    # Distances survive the frame change: the drawing has ng_zone this far from both trays.
    drawn = np.array([C.pocket_xy(TRAYS, s, i) for s, i in POCKETS])
    want = np.linalg.norm(drawn-(np.array(C.OFFSETS['ng_zone'][:2])+C.NG_SPOTS[spot]), axis=1)
    got = np.linalg.norm(walls[:, :2]-fit.tcp(t.reject[spot]['seat'])[0][:2], axis=1)
    assert np.max(np.abs(got-want)) < .012
    with pytest.raises(C.CellError):
        t.plan('NG_ZONE', 4)                    # full: never stack


def test_reject_motion_completes(fit):
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    t.reach_ng(fit)
    arm = C.sim_arm(fit, t.park, lambda: True, friction=12, part=2208)
    arm._estop = False
    t.widen(arm)
    phases = []
    C.run(arm, t.plan('NG_ZONE', 0, (-1.4, 0.)), lambda p, _: phases.append(p), float('inf'), 700)
    assert phases == ['APPROACH_PICK', 'GRASP', 'MOVE_PLACE', 'RELEASE'] and not arm.interrupted


def test_no_total_limit_but_a_stuck_axis_still_stops(fit, monkeypatch):
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    monkeypatch.setattr(C, 'timeout', lambda _: 6.)
    arm = C.sim_arm(fit, t.park, lambda: True)
    arm._estop = False
    t.widen(arm)
    start = monotonic()                 # fifteen segments, longer in total than one segment's limit
    C.run(arm, t.plan('SLOT_A', 2), lambda *_: None, float('inf'), 700)
    assert monotonic()-start > 6
    monkeypatch.setattr(arm._bus, '_now', lambda: list(t.park))
    with pytest.raises(ArmFault, match='COM_TIMEOUT'):
        C.run(arm, t.plan('SLOT_A', 2), lambda *_: None, float('inf'), 700)
    assert arm.interrupted


@pytest.mark.parametrize('friction', [0, 4, 12, 15])
def test_trim_removes_friction_error_at_the_pocket(fit, friction):
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    p = t.pockets['SLOT_B'][3]
    out = []
    for trim in (False, True):
        arm = C.sim_arm(fit, [*p['high'], 2208], lambda: True, friction=friction, part=2208)
        arm._estop = False
        t.widen(arm)
        arm._bus.goal[5] = 2160            # jaw already pressing on the part
        steps = [s if trim else s[:2] for s in t.plan('SLOT_B', 3)[8:10]]
        C.run(arm, steps, lambda *_: None, float('inf'), 700)
        got = [s.tick for s in arm._bus.sample(arm.ids, 0)]
        out.append(max(abs(a-b) for a, b in zip(got[:5], p['seat'])))
        assert got[5] == 2208
    print('ticks without/with trim', friction, out)
    assert out[1] <= max(1, friction-10+1) and out[1] <= out[0]


def test_trim_stops_with_the_permit(fit):
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    p, end = t.pockets['SLOT_A'][0], monotonic()+.9
    arm = C.sim_arm(fit, [*p['high'], 2280], lambda: monotonic() < end, friction=30)
    arm._estop = False
    t.widen(arm)
    with pytest.raises(ArmFault):
        C.run(arm, [('LOWER', [*p['above'], 2280], (6, 24))], lambda *_: None, float('inf'), 700)
    assert monotonic()-end < .3 and arm.interrupted


def test_wrist_limit_is_wider_only_for_the_taught_wrist(fit):
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    arm = C.sim_arm(fit, t.park, lambda: True)
    before = arm.bounds
    t.widen(arm)
    assert [a == b for a, b in zip(before, arm.bounds)] == [True, False, True, False, True, True]
    highest = max(q[3] for s, i in POCKETS for _, q, *_ in t.plan(s, i))
    assert fit.axes[3].max_tick-highest >= 30
    fit.axes[3].encode(fit.axes[3].angle(highest+30), arm.bounds[3])
    with pytest.raises(ArmFault):
        fit.axes[3].encode(fit.axes[3].angle(3196)+.002, arm.bounds[3])


def test_belt_bearing_found_like_the_team_program(fit):
    """Bench photo after the verified stop. The team program reads u=982.0, v=334.5 from it."""
    img = cv2.imread(str(Path(__file__).parent/'data/belt_d435i.jpg'))
    u, v, _, glare = C.find_ring(img)
    assert abs(u-982) < .6 and abs(v-334.5) < .6 and glare < .05
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    off, width, _ = t.find(img)
    assert np.allclose(off, (-1.38, 0), atol=.15) and abs(width-22) < .5
    assert t.find(np.zeros((720, 1280, 3), np.uint8)) is None
    with pytest.raises(C.CellError):            # 40 mm short of the pick point
        t.find(np.roll(img, -174, axis=1))


# Ticks from the team's own solve_ik for (dx, dy, dz) mm.
TEAM_IK = [
    ((0, 0, 0), [996, 2111, 2084, 2972, 1996]),
    ((0, 0, 22), [996, 2107, 1983, 3078, 1996]),
    ((0, 0, 36), [996, 2116, 1904, 3148, 1996]),
    ((-1.4, 0, 0), [992, 2112, 2084, 2972, 1991]),
    ((18, 18, 36), [1051, 2239, 1734, 3194, 2051]),
    ((-18, -18, 0), [931, 2020, 2197, 2951, 1931]),
    ((18, -18, 22), [1057, 2002, 2111, 3055, 2056]),
    ((-18, 18, 36), [946, 2250, 1719, 3196, 1945]),
]


@pytest.mark.parametrize('move,ticks', TEAM_IK)
def test_shifted_pick_equals_the_team_solution(fit, move, ticks):
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    assert np.max(np.abs(np.array(t.shifted(*move))-ticks)) <= 2


def test_folded_park_leaves_the_belt_and_trays_clear(fit):
    t = C.Taught(ROOT/'so101_field/data/pockets12.json', fit.axes)
    belt = fit.tcp(t.belt)[0]

    def path(a, b):
        return [fit.tcp(np.array(a)+(np.array(b)-a)*f)[0] for f in np.linspace(0, 1, 60)]
    steps = t.plan('SLOT_A', 0)
    for p in path(t.park, steps[0][1]):         # up before going over the belt, whose end is 27 mm away
        assert p[1] > belt[1]+.030 or p[2] > belt[2]+.010
    for p in path(steps[-2][1], t.park):        # tray walls end at y = 0.03 on the belt side
        assert p[2] > .036 or p[0] > .125 or p[1] < .030


def test_pick_point_from_the_team_inspection(fit):
    t = C.Taught(TABLE, fit.axes)
    x, y, z = t.pick['at_m']
    # Same formula as d435i_inspect_service.py, for the photo our own detector reads too.
    (dx, dy), *_ = t.find(cv2.imread(str(ROOT/'test/data/belt_d435i.jpg')))
    assert np.allclose(t.offset_to(x+dx/1000, y+dy/1000, z), (dx, dy), atol=1e-6)
    for bad in ((x+.018, y, z), (x, y-.018, z), (0., 0., 0.), (.195, -.010, .060), (x, y, float('nan')),
                (float('nan'), y, z)):
        with pytest.raises(C.CellError):
            t.offset_to(*bad)


@pytest.mark.parametrize('part, ok', [(2181, True), (None, False)])     # lowest tick expected on a 607ZZ
def test_empty_jaws_stop_above_the_belt(fit, part, ok):
    t = C.Taught(TABLE, fit.axes)
    arm = C.sim_arm(fit, t.park, lambda: True, speed=700, part=part)
    arm._estop = False
    t.widen(arm)
    phases = []

    def go():
        C.run(arm, t.plan('SLOT_A', 0, part='607ZZ'), lambda p, _: phases.append(p), monotonic()+40, 700,
              t.hold('607ZZ'))
    if ok:
        go()
        assert phases[-1] == 'RELEASE'
    else:
        with pytest.raises(C.CellError, match='empty'):
            go()
        assert phases == ['APPROACH_PICK', 'GRASP']
    assert [t.hold(k) for k in ('607ZZ', '608ZZ')] == [2135, 2160]


def test_only_one_program_inspects():
    base = ['serve', 'x', '--servo', 'x', '--camera-model', 'x', '--camera', 'x']
    for extra in (['--external-inspect'], ['--external-inspect', '--taught', 'x', '--belt-camera', 'x'], ['--taught', 'x']):
        with pytest.raises(SystemExit):
            C.main(base+extra)
