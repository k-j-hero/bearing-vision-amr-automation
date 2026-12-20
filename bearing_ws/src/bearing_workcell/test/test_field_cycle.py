"""Synthetic encoder positions for interlock tests. Never connect to an arm."""
from dataclasses import replace
from math import tau
from types import SimpleNamespace

import pytest

from bearing_interfaces.action import PickPlace
from bearing_workcell import field_cycle as cycle
from bearing_workcell.field_arm import Axis
from bearing_workcell.field_place import Placement
from bearing_workcell.hil_action import PARTS, part_height
from bearing_workcell.pick_action import PICK_PHASES, PickFailure, failure_code
from bearing_workcell.settings import OFFSETS, timeout


def pose(n, jaw=22):
    return (n*tau/4096, 0., 0., 0., 0., jaw*tau/4096)


class FakeArm:
    def __init__(self, sign):
        self.axes = [Axis(i, 2000, sign, 1500, 2500, 0, 40, 20, 1, 80) for i in range(1, 7)]
        self.bounds = [(-.75, .75)] * 6
        self.clear = pose(0)
        self.interrupted = False
        self.estop = False
        self.sent = []
        self.on_move = lambda _: None

    def read(self):
        return self.sent[-1][0] if self.sent else self.clear

    def move(self, target, *, deadline):
        self.sent.append((target, deadline))
        self.on_move(len(self.sent))
        return target

    def interrupt(self):
        self.interrupted = True


@pytest.fixture
def trial(monkeypatch):
    t = SimpleNamespace(clock=10., deadline=20., arm=FakeArm(1), feedbacks=[], checks=[], ok=True)
    monkeypatch.setattr(cycle, 'monotonic', lambda: t.clock)
    monkeypatch.setattr(cycle, 'sleep', lambda delay: setattr(t, 'clock', t.clock+delay))
    x, y, z = OFFSETS['conveyor_pick_zone']
    t.goal = PickPlace.Goal(part_type='608ZZ', target_slot='SLOT_A', pocket_idx=0,
                            pick_mode='DETERMINISTIC', verdict='OK',
                            pick_x_m=x, pick_y_m=y, pick_z_m=z+part_height('608ZZ'))
    steps = [pose(12), pose(12, 27), pose(22, 27), pose(22, 10), pose(12, 10),
             pose(44, 10), pose(60, 10), pose(60), pose(44), pose(0)]
    t.route = cycle.Route('608ZZ', 'SLOT_A', 0, (x, y, z+part_height('608ZZ')), .001,
                          t.arm.clear, tuple(zip(cycle.STAGES, steps)))

    def verify(g, end):
        assert g is t.goal and t.arm.sent[-1][0] == t.route.clear_rad
        t.checks.append((len(t.arm.sent), end))
        return Placement(True, .1, 'NONE')

    t.verify = verify
    t.permit = lambda: t.ok
    t.feedback = lambda k, p: t.feedbacks.append((k, p))
    t.run = lambda: cycle.run_route(t.arm, t.route, t.goal, t.feedback, t.verify, t.permit, t.deadline)
    return t


@pytest.mark.parametrize('part', PARTS)
@pytest.mark.parametrize('slot,index,verdict', [('SLOT_A', 0, 'OK'), ('SLOT_B', 5, 'OK'),
                                               ('NG_ZONE', -1, 'NG'), ('NG_ZONE', -1, 'OK')])
def test_frozen_action_contract_and_verification_after_clear(trial, part, slot, index, verdict):
    t = trial
    t.arm = FakeArm(-1)
    t.goal.part_type, t.goal.target_slot, t.goal.pocket_idx, t.goal.verdict = part, slot, index, verdict
    t.goal.pick_z_m = OFFSETS['conveyor_pick_zone'][2] + part_height(part)
    t.route = replace(t.route, part=part, slot=slot, index=index, pick_m=(*t.route.pick_m[:2], t.goal.pick_z_m))
    assert t.run() == (0. if slot == 'NG_ZONE' else .1)
    assert t.arm.sent == [(target, t.deadline) for _, target in t.route.steps]
    assert tuple(k for k, _ in t.feedbacks) == PICK_PHASES
    assert t.clock == pytest.approx(10. if slot == 'NG_ZONE' else 10.050, abs=1e-9)
    assert t.checks == ([] if slot == 'NG_ZONE' else [(10, t.clock+timeout('workcell_verify_place'))])
    assert not t.arm.interrupted


@pytest.mark.parametrize('fault', ['radius', 'far_goal', 'wrong_pocket', 'bad_mode', 'wrong_slot',
                                    'bad_clear', 'missing_stage', 'jaw_moves_arm', 'jaw_moves_early',
                                    'jaw_inverted', 'no_descent', 'huge_step', 'wrong_final', 'no_verifier'])
def test_preflight_rejects_entire_route_before_dispatch(trial, fault):
    t = trial
    steps = list(t.route.steps)
    if fault == 'radius':
        t.route = replace(t.route, pick_radius_m=float('nan'))
    elif fault == 'far_goal':
        t.goal.pick_x_m += .002
    elif fault == 'wrong_pocket':
        t.goal.pocket_idx = 3
    elif fault == 'bad_mode':
        t.goal.pick_mode = 'PAI_STATIC'
    elif fault == 'wrong_slot':
        t.goal.target_slot = 'SLOT_B'
    elif fault == 'bad_clear':
        t.arm.clear = pose(15)
    elif fault == 'missing_stage':
        steps.pop(8)
    elif fault == 'jaw_moves_arm':
        steps[7] = ('RELEASE', pose(35))
    elif fault == 'jaw_moves_early':
        steps[5] = ('TRANSFER', pose(44, 22))
    elif fault == 'jaw_inverted':
        steps[3] = ('GRASP', pose(22, 33))
    elif fault == 'no_descent':
        steps[2] = ('DESCEND', steps[1][1])
    elif fault == 'huge_step':
        steps[8] = ('RAISE', pose(200))
    elif fault == 'wrong_final':
        steps[-1] = ('RETRACT_CLEAR', pose(5))
    else:
        t.verify = None
    t.route = replace(t.route, steps=steps)
    with pytest.raises(ValueError):
        t.run()
    assert t.arm.interrupted and not t.arm.sent and not t.checks


@pytest.mark.parametrize('stage', range(1, 11))
@pytest.mark.parametrize('condition', ['stop', 'cancel', 'timeout', 'permission', 'usb'])
def test_abort_at_every_stage_never_issues_the_next_segment(trial, stage, condition):
    t = trial

    def inject(i):
        if i == stage:
            if condition == 'stop':
                t.arm.estop = True
            elif condition == 'cancel':
                t.arm.interrupt()
            elif condition == 'timeout':
                t.clock = t.deadline
            elif condition == 'permission':
                t.ok = False
            else:
                raise ConnectionError('link lost')
    t.arm.on_move = inject
    with pytest.raises((RuntimeError, TimeoutError, ConnectionError)):
        t.run()
    assert t.arm.interrupted and len(t.arm.sent) == stage and not t.checks
    t.arm.estop = False
    with pytest.raises((RuntimeError, TimeoutError)):
        t.run()
    assert len(t.arm.sent) == stage


@pytest.mark.parametrize('reason', ['CAL_MARKER_MISS', 'VIS_GLARE_FAIL', 'COM_TIMEOUT',
                                     'JIG_GRASP_FAIL', 'NONE'])
def test_verification_failure_does_not_count_as_a_placement(trial, reason):
    trial.verify = lambda goal, end: Placement(False, 0., reason)
    with pytest.raises((PickFailure, TimeoutError)) as exc:
        trial.run()
    assert failure_code(exc.value) == (reason if reason != 'NONE' else 'JIG_GRASP_FAIL')
    assert trial.arm.interrupted


@pytest.mark.parametrize('gap', [float('nan'), float('inf'), -.2, 1., False])
def test_invalid_camera_result_is_never_success(trial, gap):
    trial.verify = lambda goal, end: Placement(True, gap, 'NONE')
    with pytest.raises(PickFailure):
        trial.run()
    assert trial.arm.interrupted


def test_late_verify_while_action_still_in_budget_is_timeout(trial):
    def delayed(goal, end):
        trial.clock = end
        return Placement(True, 0., 'NONE')
    trial.verify = delayed
    with pytest.raises(TimeoutError):
        trial.run()
    assert trial.clock < trial.deadline and trial.arm.interrupted


def test_measured_pose_must_match_even_during_withdrawal(trial):
    move = trial.arm.move

    def inaccurate(target, *, deadline):
        q = move(target, deadline=deadline)
        return pose(10) if len(trial.arm.sent) == 10 else q
    trial.arm.move = inaccurate
    with pytest.raises(RuntimeError, match='RETRACT_CLEAR'):
        trial.run()
    assert not trial.checks and trial.arm.interrupted


def test_mutated_goal_is_not_dispatched(trial):
    trial.feedback = lambda phase, ratio: setattr(trial.goal, 'pocket_idx', 5)
    with pytest.raises(ValueError, match='changed'):
        trial.run()
    assert not trial.arm.sent


def test_nested_json_route_immutable_after_admission(trial):
    source = [[k, list(q)] for k, q in trial.route.steps]
    trial.route = replace(trial.route, steps=source)
    trial.feedback = lambda phase, progress: source[-1][1].clear()
    assert trial.run() == .1
    assert trial.arm.sent[-1][0] == pose(0)


def test_deadline_expiring_inside_permit_prevents_move(trial):
    def permit():
        trial.clock = trial.deadline
        return True
    trial.permit = permit
    with pytest.raises(TimeoutError):
        trial.run()
    assert not trial.arm.sent and trial.arm.interrupted


def test_hold_is_after_lower_and_before_release_feedback_and_command(trial):
    times = {}
    trial.arm.on_move = lambda n: times.update({cycle.STAGES[n-1]: trial.clock})
    trial.feedback = lambda phase, _: times.update({'feedback_'+phase: trial.clock})
    assert trial.run() == .1
    assert times['LOWER'] == 10.
    assert times['feedback_RELEASE']-times['LOWER'] == pytest.approx(.050, abs=1e-9)
    assert times['RELEASE'] == times['feedback_RELEASE']


@pytest.mark.parametrize('reason', ['stop', 'cancel', 'permit', 'timeout', 'goal'])
def test_interlock_during_hold_never_opens_or_reports_release(trial, monkeypatch, reason):
    def during_hold(delay):
        assert len(trial.arm.sent) == 7 and 0 < delay < .050
        trial.clock += delay
        if reason == 'stop':
            trial.arm.estop = True
        elif reason == 'cancel':
            trial.arm.interrupt()
        elif reason == 'permit':
            trial.ok = False
        elif reason == 'timeout':
            trial.clock = trial.deadline
        else:
            trial.goal.pocket_idx = 5

    monkeypatch.setattr(cycle, 'sleep', during_hold)
    with pytest.raises((RuntimeError, TimeoutError, ValueError)):
        trial.run()
    assert trial.arm.interrupted and not trial.checks and len(trial.arm.sent) == 7
    if reason != 'timeout':
        assert trial.clock < 10.050
    assert all(phase != 'RELEASE' for phase, _ in trial.feedbacks)


def test_deadline_cannot_be_extended_to_complete_hold(trial):
    trial.deadline = trial.clock+.049
    with pytest.raises(TimeoutError):
        trial.run()
    assert len(trial.arm.sent) == 7 and trial.arm.interrupted
    assert not trial.checks and all(phase != 'RELEASE' for phase, _ in trial.feedbacks)


def test_pose_drift_during_hold_blocks_release(trial):
    trial.arm.read = lambda: pose(55, 10) if trial.arm.sent else trial.arm.clear
    with pytest.raises(RuntimeError, match='LOWER'):
        trial.run()
    assert trial.clock == pytest.approx(10.050, abs=1e-9)
    assert len(trial.arm.sent) == 7 and trial.arm.interrupted
    assert not trial.checks and all(phase != 'RELEASE' for phase, _ in trial.feedbacks)
