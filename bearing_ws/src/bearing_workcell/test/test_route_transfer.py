"""Fixed-plate carry clearance. No action server, Gazebo process or remote board."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    import check_route_transfer
    return check_route_transfer


def test_transfer_and_sweep_against_fixture(tool):
    result = tool.audit(sweep=True)
    before, after = result['before'], result['after']
    assert result['starts'] == 9 and before['cases'] == after['cases'] == 9*4*13
    assert before['nonpositive'] > 0 and before['min_vertical_gap_mm'] < 0
    assert before['worst']['obstacle'] == 'test_cell/guard-1_2'
    assert after['nonpositive'] == 0 and result['passed']
    assert after['min_vertical_gap_mm'] > 1000*tool.BENCH['pick_tolerance_m']


def test_original_planner_cannot_pass_as_new(tool, monkeypatch):
    monkeypatch.setattr(tool.RouteArm, 'planned_transfer', tool.RouteArm.planned_move)
    result = tool.audit()
    assert result['before'] == result['after'] and not result['passed']


def test_cubic_interpolation_and_time_validation(tool):
    def point(t, q, v):
        return SimpleNamespace(time_from_start=SimpleNamespace(sec=t, nanosec=0),
                               positions=[q]*6, velocities=[v]*6)
    # p(t)=t^3 on [0, 1], p(t)=1+3(t-1) on [1, 2].
    command = SimpleNamespace(joint_names=list(tool.ARM),
                              points=[point(0, 0., 0.), point(1, 1., 3.), point(2, 4., 3.)])
    stamps = np.union1d(np.linspace(0., 2., 6), [1.])
    pos = tool.interpolate(command, 6)
    assert np.allclose(pos, np.where(stamps < 1, stamps**3, 3*stamps-2)[:, None])
    command.points[2].time_from_start.sec = 1
    with pytest.raises(ValueError, match='times'):
        tool.interpolate(command, 6)


def test_batched_fk_matches_calibrated_tcp(tool):
    from bearing_workcell.kinematics import forward
    q = np.array([tool.BENCH['park_rad'], tool.BENCH['approach_rad']])
    points, axes = tool.path(q)
    basis = tool._rotation(0., 0., tool.BENCH['base_yaw_rad'])
    for row, xyz, axis in zip(q, points, axes):
        position, attitude = forward(row[:-1])
        assert xyz == pytest.approx(tool.OFFSETS['so101_base']+basis@position)
        assert axis == pytest.approx(basis@attitude[:, 2])


def test_footprint_must_overlap_before_height_can_block(tool):
    points = np.array([[0., 0., .050]])
    axes = np.array([[0., 0., 1.]])
    base = ('table', np.array([0., 0., -.05]), np.array([.1, .1, .05]), 0.)
    # An obstacle 10 mm away only intersects the larger 608 and dummy.
    side = ('gate', np.array([.011, 0., .046]), np.array([.02, .001, .001]), np.pi/2)
    for part in tool.PARTS:
        clearance, item = tool.clearance(points, axes, part, [base, side])
        if part in ('608ZZ', 'DUMMY_608'):
            assert item == 'gate' and clearance == pytest.approx(-.45)
        else:
            assert item == 'table' and clearance > 0
