"""Shared trajectory calculations for the Gazebo arm and offline tray screening."""
from itertools import pairwise
from math import ceil, sqrt

import numpy as np
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .arm import SO101, motion_limits, trajectory
from .settings import ARM, BENCH


def _profile(delta, speeds, acceleration):
    """Time to peak speed and time at peak for a synchronized joint group."""
    distance = np.abs(delta)
    active = distance > 0
    minimum = BENCH['poll_ms']/1000
    if not active.any():
        return minimum/2, 0.
    rate = min(np.asarray(speeds)[active] / distance[active])
    accel = acceleration / max(distance)
    peak = min(rate, sqrt(accel))
    ramp = peak / accel
    cruise = max(0., 1/peak - ramp)
    stretch = max(1., minimum/(2*ramp + cruise))
    return ramp*stretch, cruise*stretch


def _sample(t, ramp, cruise):
    """Normalized displacement and velocity of a bounded rest-to-rest motion."""
    peak = 1/(ramp+cruise)
    if t <= 0:
        return 0., 0.
    if t < ramp:
        return .5*peak*t*t/ramp, peak*t/ramp
    if t < ramp+cruise:
        return peak*(t-ramp/2), peak
    left = max(0., 2*ramp+cruise-t)
    return 1-.5*peak*left*left/ramp, peak*left/ramp


def _knots_ns(groups):
    return sorted({round((delay+t)*1e9) for _, delay, ramp, cruise in groups
                   for t in (0., ramp, ramp+cruise, 2*ramp+cruise)})


def _command(start, groups):
    # Sample at every change of acceleration, including a delayed start. Cubic
    # Hermite interpolation reproduces the quadratic motion between knots.
    stamps = _knots_ns(groups)
    if any(b-a < 1_000_000 for a, b in pairwise(stamps)):
        # Near-coincident knots amplify position roundoff by 1/dt². Replan
        # only these profiles on the fixture's 1 ms grid. Rounding both
        # ramp and cruise up cannot increase peak speed or acceleration.
        # The turn can grow by <3 ticks, so reserve one extra for its first third.
        groups = [(delta, (ceil(delay*1000)+1)/1000 if delay else 0.,
                   ceil(ramp*1000)/1000, ceil(cruise*1000)/1000)
                  for delta, delay, ramp, cruise in groups]
        stamps = _knots_ns(groups)
    command = JointTrajectory(joint_names=list(ARM))
    for ns in stamps:
        q = np.array(start, dtype=float)
        dq = np.zeros_like(q)
        for delta, delay, ramp, cruise in groups:
            fraction, rate = _sample(ns/1e9-delay, ramp, cruise)
            q += delta*fraction
            dq += delta*rate
        command.points.append(JointTrajectoryPoint(
            positions=q.tolist(), velocities=dq.tolist(),
            time_from_start=Duration(nanoseconds=ns).to_msg()))
    return command, stamps[-1]/1e9


class RouteArm(SO101):
    """Synchronized rest-to-rest segments for the stopped-belt fixture only."""

    def planned_move(self, target):
        speeds, acceleration = motion_limits(self.position, target, self.limits)
        delta = np.asarray(target) - self.position
        if not delta.any():
            minimum = BENCH['poll_ms']/1000
            return trajectory(target, minimum), minimum
        return _command(self.position, [(delta, 0., *_profile(delta, speeds, acceleration))])

    def planned_transfer(self, target):
        """Sweep the lifted part past the conveyor guides before lowering it."""
        speeds, acceleration = motion_limits(self.position, target, self.limits)
        delta = np.asarray(target) - self.position
        if abs(delta[-1]) > BENCH['joint_tolerance_rad']:
            raise ValueError('Keep the gripper closed during transfer')
        turn = np.zeros_like(delta)
        # Rotate the base and counter-rotate the wrist together to preserve yaw.
        turn[[0, 4]] = delta[[0, 4]]
        reach = delta - turn
        a, b = _profile(turn, speeds, acceleration)
        c, d = _profile(reach, speeds, acceleration)
        sweep = 2*a+b
        # Keep full lift for at least the first third of the sweep. When the
        # reach is long, allow it to finish after the turn instead of speeding up.
        delay = max(sweep/3, sweep-(2*c+d))
        return _command(self.position, [(turn, 0., a, b), (reach, delay, c, d)])

    def planned_descent(self, middle, target):
        """Two cubic segments through the vertical IK midpoint, without a stop."""
        speeds, accel = motion_limits(self.position, target, self.limits)
        motion_limits(self.position, middle, self.limits)
        start = np.asarray(self.position)
        delta = np.asarray(target)-start
        offset = np.asarray(middle)-start-delta/2
        if max(abs(start[-1]-q[-1]) for q in (middle, target)) > BENCH['joint_tolerance_rad']:
            raise ValueError('Keep the gripper closed during descent')
        # Per half, u in [0,1]. First half q=q0+d*u²/2+e*(3u²-2u³);
        # reverse the second half. Bound speed and acceleration analytically.
        half = max(BENCH['poll_ms']/2000, max((abs(delta)+1.5*abs(offset))/speeds),
                   sqrt(max(abs(delta)+6*abs(offset))/accel))
        half_ns = int(np.ceil(half*1e9))
        velocity = delta/(half_ns*1e-9)
        command = JointTrajectory(joint_names=list(ARM))
        for i, q in enumerate((start, middle, target)):
            command.points.append(JointTrajectoryPoint(
                positions=list(map(float, q)), velocities=velocity.tolist() if i == 1 else [0.]*len(ARM),
                time_from_start=Duration(nanoseconds=i*half_ns).to_msg()))
        return command, 2*half_ns*1e-9
