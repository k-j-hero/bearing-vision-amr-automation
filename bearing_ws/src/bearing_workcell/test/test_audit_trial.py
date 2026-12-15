"""Cross-check independent replay, Jetson targets and simulated handover datums."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from bearing_workcell.dobot_hil import DECK, SLOT, handover_targets
from bearing_workcell.settings import BENCH, OFFSETS
from bearing_workcell.tray import pockets


@pytest.fixture(scope='module')
def review():
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
        import audit_jetson_trial
        yield audit_jetson_trial


@pytest.mark.parametrize('field,invalid', [('accepted', False), ('radial_mm', .55), ('dz_mm', .301),
                                          ('part_type', '606ZZ'), ('reference_z_mm', 0.),
                                          ('gap_mm', .60), ('idx', 1), ('radial_mm', np.nan)])
def test_replay_rejects_invalid_entry_even_for_successful_action(review, field, invalid):
    from audit_trial import audit_fit
    row = dict(idx=0, part_type='608ZZ', stage='before_detach', accepted=True,
               radial_mm=.1, gap_mm=.55, dz_mm=.02, reference_z_mm=1.5)
    audit_fit(row, BENCH, '608ZZ', 0, 'before_detach')
    row[field] = invalid
    with pytest.raises(ValueError, match='Pocket clearance'):
        audit_fit(row, BENCH, '608ZZ', 0, 'before_detach')


@pytest.mark.parametrize('legacy', [False, True])
def test_recorded_grid_matches_plan_and_optical_centres(review, legacy):
    from verify_seating import pocket

    bench = deepcopy(BENCH)
    if legacy:
        bench['tray'].update(suction_col_pitch_m=.036, suction_row_pitch_m=.058, pad_diameter_m=.028)
        bench['handoff']['lift_m'] = .055
    archived = review.check_fixture(bench)
    layout = review.recorded_layout(bench)
    assert layout.legacy is legacy
    assert layout.contact_m == pytest.approx(.018 if legacy else .030)
    assert layout.pockets[0] == pytest.approx((-.036, -.029) if legacy else (-.032, -.016))
    if not legacy:
        assert layout.pockets == tuple(pockets())
    obs = dict(part_type='608ZZ', pick_x_m=.195, pick_y_m=-.01, pick_z_m=.0669)
    info = SimpleNamespace(width=512, height=512)
    pose = SimpleNamespace(project=lambda xyz: (xyz[:2] - SLOT[:2])*3000 + 256,
                           scale_at=lambda xyz: 3000,
                           intersect=lambda uv, z: np.r_[(uv-256)/3000 + SLOT[:2], z])
    hsv = np.zeros((512, 512, 3), np.uint8)
    for dx, dy in layout.pockets:
        centre = tuple(np.rint(256 + 3000*np.array([dx, dy])).astype(int))
        cv2.circle(hsv, centre, 33, (0, 0, 150), -1)
        cv2.circle(hsv, centre, 12, (0, 0, 0), -1)
    for i, xy in enumerate(layout.pockets):
        _, goal = review.expected_targets(obs, i, archive_bench=archived)
        xyz = np.array(OFFSETS['slot_a_origin']) + [*xy, bench['tray']['floor_m'] + .0069/2]
        assert goal == pytest.approx(xyz)
        result = pocket(hsv, info, i, pose, xy=xy if legacy else None, bench=bench)
        candidate, = result['candidates']
        assert candidate['offset_mm'] < .01


def test_audit_does_not_accept_changed_pitch_or_nominal_body_contact(review):
    from audit_trial import check_handover_poses

    bad = dict(BENCH, pocket_pitch_m=.036)
    with pytest.raises(ValueError, match='pitch mismatch'):
        review.check_fixture(bad)
    stages = ('park', 'approach', 'touch_pad', 'lift', 'above_deck', 'deck_contact', 'retreat')
    targets = (SLOT, *handover_targets(SLOT, DECK))
    poses = [dict(stage=stage, goal_m=xyz.tolist(), cup_m=xyz.tolist(),
                  tray_m=(xyz-[0, 0, .030]).tolist()) for stage, xyz in zip(stages, targets)]
    check_handover_poses(poses, BENCH, SLOT, DECK, SLOT)
    poses[2]['goal_m'][2] = poses[2]['cup_m'][2] = SLOT[2] + BENCH['tray']['height_m']
    with pytest.raises(ValueError, match='waypoint'):
        check_handover_poses(poses, BENCH, SLOT, DECK, SLOT)
