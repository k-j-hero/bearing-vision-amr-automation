"""Read-only model cross-checks and constraints for the isolated test rig."""
from math import atan2, degrees, hypot, pi
import yaml

from .settings import BENCH, CFG, SHARE, OFFSETS

SPEC = yaml.safe_load((SHARE/'config/hardware.yaml').read_text())
SERVO = SPEC['so101']
MAGICIAN = SPEC['magician']


def servo_speed():
    return pi / 3 / SERVO['no_load_s_per_60_deg']


def handoff_check(target, mass_kg, base=None, yaw_deg=None):
    """A necessary horizontal reach screen. Does not solve the B robot's IK."""
    x, y, _ = OFFSETS['dobot_base'] if base is None else base
    yaw = MAGICIAN['assumed_base_yaw_deg'] if yaw_deg is None else yaw_deg
    dx, dy = target[0]-x, target[1]-y
    r = hypot(dx, dy)
    angle = (degrees(atan2(dy, dx))-yaw+180) % 360-180
    lo, hi = MAGICIAN['joint_deg'][0]
    if not (0 < mass_kg <= MAGICIAN['payload_kg'] and 0 < r <= MAGICIAN['reach_m']
            and lo <= angle <= hi and BENCH['tray']['cup_diameter_m'] == MAGICIAN['cup_od_m']):
        raise ValueError('Check arm reach, assumed yaw, cup diameter and gross load')
    return r, angle


def cup_seconds(distance):
    safety = CFG['safety_limits']
    velocity = MAGICIAN['fixture_speed_m_s']*safety['dobot_max_vel_scale']
    acceleration = MAGICIAN['fixture_acc_m_s2']*safety['dobot_max_acc_scale']
    return max(1.5*distance/velocity, (6*distance/acceleration)**0.5)
