"""Static camera visibility and height screens for the isolated route fixture."""
from pathlib import Path

import numpy as np
import pytest


CANDIDATE = [-1.87, -.35, -.10, 1.43, -1.50, .31]


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import check_route_park
    return check_route_park


def test_static_clearances_and_partial_field_of_view(tool):
    report = tool.compare(CANDIDATE)
    assert report['passed'] and not report['full_belt_in_frame']
    original, pose = report['reference'], report['candidate']
    assert pose['tcp_mm'] == pytest.approx([240.579, -54.951, 158.118], abs=.01)
    assert pose['min_wrist_jaw_z_mm'] > original['min_wrist_jaw_z_mm']
    assert pose['projected_gap_mm']['inspection'] > original['projected_gap_mm']['inspection']
    assert {k: sum(key == k for key, *_ in tool.regions()) for k in ('slot_a', 'slot_b')} == {
        'slot_a': 6, 'slot_b': 6}
    assert min(pose['projected_gap_mm'].values()) > 0


@pytest.mark.parametrize('candidate, reason', [
    ([np.nan]*6, 'finite'), ([0.]*5, 'finite'), ([4., *CANDIDATE[1:]], 'Joint limit'),
    ([-1.68, *CANDIDATE[1:]], 'obscures inspection'),
    ([1.8, -.1, .32, 1.35, 1.85, .31], 'tool height'),
    ([*CANDIDATE[:-1], 0.], 'Closed'),
])
def test_reject_invalid_pose(tool, candidate, reason):
    with pytest.raises(ValueError, match=reason):
        tool.evaluate(candidate)


def test_projected_separation_checks_oblique_edges_and_contact(tool):
    triangle = np.array([[0., 3.], [3., 0.], [3., 3.]])
    assert tool.separation(triangle, [0., 0.], 2.) == pytest.approx(1/np.sqrt(2))
    assert tool.separation(triangle, [0., 0.], 3.) == pytest.approx(0.)
    assert tool.separation(triangle, [0., 0.], 4.) < 0
