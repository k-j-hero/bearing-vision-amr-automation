"""Dispatch a commissioned, stopped-belt route only. No built-in hardware coordinates."""
from dataclasses import dataclass
from math import dist, isfinite
from numbers import Real
from time import monotonic, sleep

from .hil_action import stopped_belt_goal
from .pick_action import PickFailure
from .settings import ARM, BENCH, timeout
from .tray_policy import wait_for_release

# The clearance leg is internal. The master's feedback vocabulary stays frozen.
STAGES = ('ABOVE', 'OPEN', 'DESCEND', 'GRASP', 'LIFT', 'TRANSFER',
          'LOWER', 'RELEASE', 'RAISE', 'RETRACT_CLEAR')
# Optional pair of *taught* waypoints. Never synthesize a motor command from FK.
INSERT_STAGES = STAGES[:6]+('INSERT', 'LOWER', 'RELEASE', 'WITHDRAW')+STAGES[8:]
PHASE = {'ABOVE': 'APPROACH_PICK', 'GRASP': 'GRASP',
         'LIFT': 'MOVE_PLACE', 'RELEASE': 'RELEASE'}


@dataclass(frozen=True)
class Route:
    part: str
    slot: str
    index: int
    pick_m: tuple
    pick_radius_m: float
    clear_rad: tuple
    steps: tuple

    def __post_init__(self):
        # A JSON route contains nested lists. Freeze it before checking or sending.
        object.__setattr__(self, 'pick_m', tuple(self.pick_m))
        object.__setattr__(self, 'clear_rad', tuple(self.clear_rad))
        object.__setattr__(self, 'steps', tuple((k, tuple(q)) for k, q in self.steps))

    def check(self, goal, arm):
        """Check the complete route and measured start before the first write."""
        if (type(self.index) is not int or not stopped_belt_goal(goal)
                or (goal.part_type, goal.target_slot, goal.pocket_idx) != (self.part, self.slot, self.index)
                or not 0 < self.pick_radius_m <= BENCH['pick_tolerance_m']
                or len(self.pick_m) != 3
                or not all(isinstance(v, Real) and not isinstance(v, bool)
                           and isfinite(v) for v in self.pick_m)
                or dist(self.pick_m, (goal.pick_x_m, goal.pick_y_m, goal.pick_z_m)) > self.pick_radius_m
                or tuple(k for k, q in self.steps) not in (
                    (STAGES,) if self.slot == 'NG_ZONE' else (STAGES, INSERT_STAGES))
                or tuple(self.steps[-1][1]) != tuple(self.clear_rad)):
            raise ValueError('Goal outside the taught route or missing clearance')
        axes, bounds = arm.axes, arm.bounds
        if len(axes) != len(ARM) or len(bounds) != len(ARM):
            raise ValueError('Incomplete arm profile')

        def ticks(q):
            return tuple(a.encode(v, b) for a, b, v in zip(axes, bounds, q, strict=True))

        previous = ticks(arm.read())
        if any(abs(v-w) > a.tolerance_tick for a, v, w in zip(axes, previous, ticks(self.clear_rad))):
            raise ValueError('Confirm measured clear pose before dispatch')
        previous = ticks(self.clear_rad)
        for name, q in self.steps:
            target = ticks(q)
            if any(abs(v-w) > a.max_step_tick for a, v, w in zip(axes, previous, target)):
                raise ValueError('Unsafe segment at '+name)
            if name in ('OPEN', 'GRASP', 'RELEASE') and target[:-1] != previous[:-1]:
                raise ValueError('Jaw change must be stationary')
            if name in ('GRASP', 'RELEASE'):
                # URDF angles increase when opening. Encoder polarity is per joint.
                change = (target[-1]-previous[-1])*axes[-1].sign
                expected = -1 if name == 'GRASP' else 1
                if expected*change <= 2*axes[-1].tolerance_tick:
                    raise ValueError('Wrong or unresolvable jaw change at '+name)
            if name in ('DESCEND', 'LIFT', 'TRANSFER', 'INSERT', 'LOWER', 'WITHDRAW', 'RAISE') and all(
                    abs(v-w) <= 2*a.tolerance_tick for a, v, w in zip(
                        axes[:-1], previous[:-1], target[:-1], strict=True)):
                raise ValueError('Missing distinct taught position at '+name)
            if name not in ('GRASP', 'RELEASE', 'OPEN') and target[-1] != previous[-1]:
                raise ValueError('Unexpected jaw movement')
            previous = target


def run_route(arm, route, goal, feedback, verify, permit, deadline):
    """The caller provides a live external interlock, never a cached simulation flag."""
    def check():
        if monotonic() >= deadline or permit() is not True or monotonic() >= deadline:
            raise TimeoutError('No live permission or action timed out')
        if arm.interrupted or arm.estop:
            raise RuntimeError('Stopped')
        if any(getattr(goal, key) != value for key, value in admitted.items()):
            raise ValueError('Goal changed during execution')

    def confirm(stage, target, measured):
        for a, b, ref, value in zip(arm.axes, arm.bounds, target, measured, strict=True):
            if abs(a.encode(ref, b)-a.encode(value, b)) > a.tolerance_tick:
                raise RuntimeError('Pose was not confirmed at '+stage)

    try:
        if not isfinite(deadline):
            raise TimeoutError('Missing finite action deadline')
        deadline = min(deadline, monotonic()+timeout('pick_place_action'))
        if not callable(feedback) or (goal.target_slot != 'NG_ZONE' and not callable(verify)):
            raise ValueError('Missing feedback or verification callback')
        admitted = {k: getattr(goal, k) for k in ('part_type', 'verdict', 'target_slot', 'pocket_idx',
                                                   'pick_mode', 'pick_x_m', 'pick_y_m', 'pick_z_m')}
        check()
        route.check(goal, arm)
        for idx, (stage, target) in enumerate(route.steps):
            check()
            if stage in PHASE:
                feedback(PHASE[stage], idx/len(route.steps))
            check()
            measured = arm.move(target, deadline=deadline)
            check()
            confirm(stage, target, measured)
            if stage == 'LOWER' and route.slot != 'NG_ZONE':
                # Hold the confirmed closed pose. Neither release feedback nor
                # a jaw command may precede this second encoder check.
                wait_for_release(check, deadline, clock=monotonic, pause=sleep)
                check()
                confirm(stage, target, arm.read())
        check()
        if goal.target_slot == 'NG_ZONE':
            return 0.0  # No tray measurement for reject routes.
        verify_end = min(deadline, monotonic()+timeout('workcell_verify_place'))
        result = verify(goal, verify_end)
        check()
        if monotonic() >= verify_end or result.fail_code == 'COM_TIMEOUT':
            raise TimeoutError('Placement verification timed out')
        if result.placed is not True or result.fail_code != 'NONE':
            code = result.fail_code if result.fail_code in ('CAL_MARKER_MISS', 'VIS_GLARE_FAIL') else 'JIG_GRASP_FAIL'
            raise PickFailure(code, 'Placement not confirmed')
        part = '608ZZ' if route.part == 'DUMMY_608' else route.part
        gap_mm = 500 * (BENCH['tray']['pocket_diameter_m'] - BENCH['bearings'][part][1])
        if (not isinstance(result.place_err_mm, Real) or isinstance(result.place_err_mm, bool)
                or not isfinite(result.place_err_mm) or not 0 <= result.place_err_mm < gap_mm):
            raise PickFailure('JIG_GRASP_FAIL', 'Invalid or implausible placement measurement')
        return float(result.place_err_mm)
    except BaseException:
        arm.interrupt()
        raise
