"""SO-101 bounded top-down kinematics, all distances in metres."""

import math
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np

SOURCE = Path(__file__).resolve().parent / "so101"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
TCP = np.array([0.0031, -0.0002, -0.1040])
OPEN = 0.31
# P, D and static feedforward torque in N m. Biases approximate the URDF
# link weight about each joint in the tabletop working posture.
SERVO_GAINS = {
    "shoulder_pan": (14.0, 0.53, 0),
    "shoulder_lift": (39.0, 1.1, -0.29),
    "elbow_flex": (13.0, 0.45, -0.333),
    "wrist_flex": (3.0, 0.095, -0.0035),
    "wrist_roll": (0.7, 0.012, 0),
    "gripper": (3.0, 0.008, 0),
}


def _rotation(roll, pitch, yaw):
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


@lru_cache(maxsize=1)
def _robot():
    return ET.parse(SOURCE / "so101_new_calib.urdf").getroot()


@lru_cache(maxsize=1)
def _frames():
    frames, limits = [], []
    for name in JOINTS[:-1]:
        joint = _robot().find(f"joint[@name='{name}']")
        origin = joint.find("origin")
        t = np.eye(4)
        t[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
        t[:3, :3] = _rotation(*map(float, origin.get("rpy").split()))
        frames.append(t)
        limits.append([float(joint.find("limit").get(s)) for s in ("lower", "upper")])
    return frames, np.array(limits).T


def _fk(q):
    t = np.eye(4)
    for frame, angle in zip(_frames()[0], q):
        ct, st = math.cos(angle), math.sin(angle)
        turn = np.array([[ct, -st, 0, 0], [st, ct, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        t = t @ frame @ turn
    return t[:3, 3] + t[:3, :3] @ TCP, t[:3, :3]


def joints_for_tcp(x, y, z, grip=OPEN):
    """Solve URDF FK for a vertical grasp with pinch along base +X."""
    if not np.all(np.isfinite([x, y, z, grip])) or not -0.174533 <= grip <= 1.74533:
        raise ValueError("Non-finite target or jaw command outside URDF limits")
    goal = np.array([x, y, z])
    low, high = _frames()[1]
    q = np.deg2rad([0.0, -20.0, 30.0, 80.0, 3.0])

    def residual(angles):
        p, r = _fk(angles)
        # 10 cm per radian keeps the orientation and position scales comparable.
        return np.r_[p - goal, 0.1 * (r[:, 2] - [0, 0, 1]), 0.1 * (r[:, 0] - [1, 0, 0])]

    for _ in range(75):
        v = residual(q)
        if np.max(np.abs(v)) < 1.0e-6:
            break
        jac = np.column_stack([(residual(q + dq) - v) / 1.0e-6 for dq in np.eye(5) * 1.0e-6])
        step = np.linalg.lstsq(jac, v, rcond=1.0e-8)[0]
        q = np.clip(q - np.clip(step, -0.24, 0.24), low, high)
    pos, rot = _fk(q)
    error = np.linalg.norm(pos - goal)
    tilt = math.acos(np.clip((np.trace(rot) - 1) * 0.5, -1.0, 1.0))
    if error > 0.0003 or tilt > math.radians(0.3):
        raise ValueError(
            f"Unreachable vertical TCP {goal.tolist()}: {error * 1000:.2f} mm, {math.degrees(tilt):.2f} deg"
        )
    return {name: float(a) for name, a in zip(JOINTS, [*q, grip])}
