"""Regression checks for pre-motion validation of a Jetson Gazebo plan."""
import json
from io import BytesIO
from types import SimpleNamespace

import pytest

from bearing_workcell.arm import joint_limits
from bearing_workcell.hil_plan import SeatVerifier, verify_solution
from bearing_workcell.kinematics import solve


def test_wrong_reachable_solution_and_wrong_jaw_are_rejected():
    target = (.195, -.010, .079, .12)
    angles = solve(*target)
    targets = [target] * 8
    poses = [angles.copy() for _ in targets]
    limits = joint_limits()
    assert verify_solution(targets, poses, limits) < .3
    poses[4] = solve(target[0] + .002, *target[1:])
    with pytest.raises(ValueError, match='misses'):
        verify_solution(targets, poses, limits)
    poses[4] = [*angles[:-1], angles[-1] + .001]
    with pytest.raises(ValueError, match='misses'):
        verify_solution(targets, poses, limits)


def test_online_seat_requires_a_new_simulated_camera_stamp():
    row = dict(passed=True, expected_filled=1, pockets=[
        dict(idx=i, candidates=[dict(offset_mm=.1)] if i == 0 else []) for i in range(6)
    ], sim_stamp_ns=2)
    reply = dict(saved='logs/dev/trial-test-seats/pocket-1', result=dict(passed=True, frames=[row]))
    message = json.dumps(reply).encode() + b'\n'
    link = SimpleNamespace(settimeout=lambda seconds: None, sendall=lambda request: None)
    verifier = SeatVerifier(link, BytesIO(message*2), 'test-board')
    first = verifier.measure(1, 'trial-test', 1, float('inf'))
    assert first['place_err_mm'] == .1
    with pytest.raises(ValueError, match='stale'):
        verifier.measure(1, 'trial-test', 1, float('inf'))
