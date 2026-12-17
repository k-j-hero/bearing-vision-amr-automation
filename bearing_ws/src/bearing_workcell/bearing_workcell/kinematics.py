"""Bench IK derived from the Windows pick_lab/arm.py experiment, in metres."""
from functools import lru_cache
import math
import numpy as np
from .hardware import SERVO
from .settings import ARM as JOINTS, BENCH, OFFSETS, model

TCP = np.array(BENCH['handoff']['tcp_m'])
OPEN = BENCH['handoff']['open_rad']


def solve(x, y, z, grip=OPEN):
    bx, by, bz = OFFSETS['so101_base']
    yaw = BENCH['base_yaw_rad']
    dx, dy = x-bx, y-by
    near, far = SERVO['radial_window_m']
    if not near <= math.hypot(dx, dy) <= far:
        raise ValueError('JIG_GRASP_FAIL: radial reach')
    tcp = (math.cos(yaw)*dx + math.sin(yaw)*dy, -math.sin(yaw)*dx + math.cos(yaw)*dy, z-bz)
    angles = joints_for_tcp(*tcp, grip)
    return [angles[name] for name in JOINTS]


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
    return model()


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


def forward(q):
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
        p, r = forward(angles)
        # 10 cm per radian keeps the orientation and position scales comparable.
        return np.r_[p - goal, 0.1 * (r[:, 2] - [0, 0, 1]), 0.1 * (r[:, 0] - [1, 0, 0])]

    for _ in range(75):
        v = residual(q)
        if np.max(np.abs(v)) < 1.0e-6:
            break
        jac = np.column_stack([(residual(q + dq) - v) / 1.0e-6 for dq in np.eye(5) * 1.0e-6])
        step = np.linalg.lstsq(jac, v, rcond=1.0e-8)[0]
        q = np.clip(q - np.clip(step, -0.24, 0.24), low, high)
    pos, rot = forward(q)
    error = np.linalg.norm(pos - goal)
    tilt = math.acos(np.clip((np.trace(rot) - 1) * 0.5, -1.0, 1.0))
    if error > 0.0003 or tilt > math.radians(0.3):
        raise ValueError(
            f"Unreachable vertical TCP {goal.tolist()}: {error * 1000:.2f} mm, {math.degrees(tilt):.2f} deg"
        )
    return {name: float(a) for name, a in zip(JOINTS, [*q, grip])}
