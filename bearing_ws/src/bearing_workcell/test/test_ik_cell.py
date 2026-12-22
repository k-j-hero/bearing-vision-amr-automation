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
