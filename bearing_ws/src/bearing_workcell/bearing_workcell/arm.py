"""Joint-space adapter for the simulated and mock SO-101 controllers."""
from math import isfinite, sqrt
from threading import Condition
from time import monotonic

from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .hardware import servo_speed
from .settings import ARM, BENCH, CFG, STATES, TRAJECTORY, model, timeout


def joint_limits():
    root = model()
    return [root.find(f"joint[@name='{name}']/limit").attrib for name in ARM]


def motion_limits(start, target, limits):
    if len(start) != len(ARM) or len(target) != len(ARM) or len(limits) != len(ARM):
        raise ValueError('Expected five joints and gripper')
    safety = CFG['safety_limits']
    acceleration = BENCH['joint_acc_rad_s2'] * safety['so101_max_acc_scale']
    speeds = []
    for a, b, limit in zip(start, target, limits):
        if not (isfinite(a) and isfinite(b) and float(limit['lower']) <= b <= float(limit['upper'])):
            raise ValueError('Non-finite or out-of-range joint target')
        speeds.append(min(float(limit['velocity']), servo_speed()) * safety['so101_max_vel_scale'])
    return speeds, acceleration


def motion_seconds(start, target, limits):
    speeds, acceleration = motion_limits(start, target, limits)
    duration = BENCH['poll_ms'] / 1000
    for a, b, speed in zip(start, target, speeds):
        # Cubic, zero endpoint velocities. Peak |dq/dt|=1.5*d/T, |d2q/dt2|=6*d/T².
        distance = abs(b - a)
        duration = max(duration, 1.5 * distance / speed, sqrt(6 * distance / acceleration))
    return duration


def trajectory(target, seconds):
    point = JointTrajectoryPoint(positions=list(map(float, target)), velocities=[0.0] * len(ARM),
                                 time_from_start=Duration(seconds=seconds).to_msg())
    return JointTrajectory(joint_names=list(ARM), points=[point])


class SO101:
    """Use a single motion owner. Never open serial ports from the local bench."""
    def __init__(self, node):
        self.limits = joint_limits()
        self.condition = Condition()
        self.position = None
        self.received = 0.0
        self.estop = False
        self.deadline = float('inf')
        self.interrupted = False
        self.moving = False
        self.publisher = node.create_publisher(JointTrajectory, TRAJECTORY, 1)
        node.create_subscription(JointState, STATES, self.feedback, 1)
        node.create_subscription(Bool, '/cell/emergency_stop', self.emergency,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def feedback(self, msg):
        try:
            angles = tuple(msg.position[msg.name.index(j)] for j in ARM)
        except (ValueError, IndexError):
            return
        if all(map(isfinite, angles)):
            with self.condition:
                self.position = angles
                self.received = monotonic()
                self.condition.notify_all()

    def emergency(self, msg):
        with self.condition:
            self.estop = msg.data
            if self.estop:
                # A True -> False pulse must also stop bench-only joint changes
                # between moves, even when there is no active ROS action.
                self.interrupted = True
                self.stop()

    def interrupt(self):
        # End this isolated run. Reset only by starting a fresh fixture.
        with self.condition:
            self.interrupted = True
            self.stop()

    def stop(self):
        with self.condition:
            if self.position is not None:
                self.publisher.publish(trajectory(self.position, BENCH['poll_ms'] / 1000))
            self.moving = False
            self.condition.notify_all()

    def ready(self):
        with self.condition:
            if not self.condition.wait_for(
                    lambda: (self.position is not None and monotonic()-self.received < timeout('modbus_io')
                             and self.publisher.get_subscription_count() == 1),
                    timeout('pick_place_action')):
                raise TimeoutError('COM_TIMEOUT')
            return self.position

    def planned_move(self, target):
        duration = motion_seconds(self.position, target, self.limits)
        return trajectory(target, duration), duration

    def move(self, target, *, settle=False, planner=None):
        """Call outside the executor. Stop on cancellation, timeout or E-stop."""
        with self.condition:
            if self.estop or self.moving or self.interrupted:
                raise RuntimeError('SO-101 stopped or busy')
            if self.position is None or monotonic()-self.received >= timeout('modbus_io'):
                raise TimeoutError('COM_TIMEOUT')
            command, duration = (planner or self.planned_move)(target)
            if duration >= min(timeout('pick_place_action'), self.deadline-monotonic()):
                raise TimeoutError('COM_TIMEOUT')
            self.moving = True
            try:
                sent = monotonic()
                in_band_since = None
                self.publisher.publish(command)
                while self.moving and not self.estop:
                    remaining = min(self.deadline, sent + timeout('pick_place_action'),
                                    self.received + timeout('modbus_io')) - monotonic()
                    if remaining <= 0:
                        raise TimeoutError('COM_TIMEOUT')
                    if self.received > sent and all(abs(a-b) <= BENCH['joint_tolerance_rad']
                                                    for a, b in zip(self.position, target)):
                        if in_band_since is None:
                            in_band_since = self.received
                        if not settle or self.received - in_band_since >= BENCH['poll_ms']/1000:
                            self.moving = False
                            return self.position
                    else:
                        in_band_since = None
                    self.condition.wait(remaining)
                raise RuntimeError('SO-101 motion interrupted')
            finally:
                if self.moving:
                    self.stop()

    def planned_transfer(self, target):
        return self.planned_move(target)
