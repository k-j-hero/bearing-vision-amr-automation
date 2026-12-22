#!/usr/bin/env python3
"""imp1 Precision Tuning A/B Experiment (isolated in ~/bearing_tb3/).

Baseline (task-3837): PASS 5/5 | err_ref mean=2.10mm max=4.64mm | err_zero mean=1.60mm | yaw mean=0.86° | time=17.67s
imp1 changes (3 targeted tweaks):
  1. Stage 2 live camera lateral tracking: uses wheel_lat_err (std ±0.04mm) + mild heading damping
     clamped to ±0.045 rad/s (ZERO in-place rotation inside guides!).
  2. PRE_GUIDE_DX_M: 0.220 -> 0.180 m (18% shorter lever arm, still +14mm clear at ±25°!).
  3. turn_rel stop deadband: 0.45° -> 0.25° with gentler minimum speed (0.05 rad/s).
"""

from __future__ import annotations

import json
import math
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

L_CAM_M = 0.076
TARGET_DX_M = 0.19808
REF_DY_M = -0.00300
REF_DYAW_DEG = -0.83
SLOPE = 0.02830
ALPHA = math.asin(SLOPE)

UNDOCK_BACK_M = 0.220        # Extra-safe straight reverse distance out of guides
PRE_GUIDE_DX_M = 0.180       # Tweak 2: shorter lever arm (+14mm clear at ±25°!)
STAGE_DX_TOL_MM = 12.0
STAGE_DY_TOL_MM = 4.0
STAGE_YAW_TOL_DEG = 1.5
FINAL_POS_TOL_MM = 10.0
FINAL_YAW_TOL_DEG = 3.0
MAX_STAGE_PASSES = 4
LIN_SPEED = 0.06
ANG_SPEED = 0.22

TRIALS = [
    ("center_1",   0.340,  0.000,   0.0),
    ("left_40",    0.340, +0.040,   0.0),
    ("right_40",   0.340, -0.040,   0.0),
    ("yaw_plus8",  0.340,  0.000,  +8.0),
    ("yaw_minus8", 0.340,  0.000,  -8.0),
]


def _norm_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wheel_lat_err_m(dx_m: float, dy_cam_m: float) -> float:
    return dy_cam_m - (REF_DY_M - dx_m * SLOPE)


def compute_goal_axle_pose(
    dx_m: float, dy_cam_m: float, dyaw_cam_deg: float, goal_dx: float
) -> Tuple[float, float, float]:
    psi = math.radians(dyaw_cam_deg - REF_DYAW_DEG)
    ca, sa = math.cos(ALPHA), math.sin(ALPHA)
    tz = TARGET_DX_M + dx_m
    mx_w = L_CAM_M + tz * ca - dy_cam_m * sa
    my_w = tz * sa + dy_cam_m * ca

    goal_tz = TARGET_DX_M + goal_dx
    goal_dy_cam = REF_DY_M - goal_dx * SLOPE
    g_mx_w = L_CAM_M + goal_tz * ca - goal_dy_cam * sa
    g_my_w = goal_tz * sa + goal_dy_cam * ca

    gx = mx_w - (g_mx_w * math.cos(psi) - g_my_w * math.sin(psi))
    gy = my_w - (g_mx_w * math.sin(psi) + g_my_w * math.cos(psi))
    return gx, gy, psi


class Imp1TwoStageNode(Node):
    def __init__(self) -> None:
        super().__init__("today_imp1_verify")
        self.samples: List[Tuple[float, float, float]] = []
        self.latest_marker: Optional[Tuple[float, float, float]] = None
        self.latest_marker_t = 0.0
        self.odom_pose: Optional[Tuple[float, float, float]] = None
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel_dock", 10)
        self.create_subscription(PoseStamped, "/amr/marker_pose", self._on_marker, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self._collect = False

    def _on_marker(self, msg: PoseStamped) -> None:
        qz, qw = msg.pose.orientation.z, msg.pose.orientation.w
        dyaw = math.degrees(2.0 * math.atan2(qz, qw))
        tup = (msg.pose.position.x, msg.pose.position.y, dyaw)
        self.latest_marker = tup
        self.latest_marker_t = time.monotonic()
        if self._collect:
            self.samples.append(tup)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.odom_pose = (float(p.x), float(p.y), float(_quat_to_yaw(msg.pose.pose.orientation)))

    def stop(self, settle_s: float = 0.35) -> None:
        z = Twist()
        t0 = time.monotonic()
        while time.monotonic() - t0 < settle_s:
            self.cmd_pub.publish(z)
            rclpy.spin_once(self, timeout_sec=0.05)

    def measure(self, n_target: int = 12, timeout_s: float = 5.5) -> Optional[Tuple[float, float, float]]:
        self.samples.clear()
        self._collect = True
        t0 = time.monotonic()
        while len(self.samples) < n_target and (time.monotonic() - t0) < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
        self._collect = False
        if len(self.samples) < 4:
            print(f"    [WARN] measure got only {len(self.samples)} samples", flush=True)
            return None
        xs = sorted(s[0] for s in self.samples)
        ys = sorted(s[1] for s in self.samples)
        as_ = sorted(s[2] for s in self.samples)
        m = len(xs) // 2
        return (xs[m], ys[m], as_[m])

    def turn_rel(self, delta_rad: float, timeout_s: float = 14.0) -> float:
        # Tweak 3: tighter stop deadband (0.25°) + gentler min speed (0.05 rad/s)
        if abs(delta_rad) < math.radians(0.25):
            return 0.0
        assert self.odom_pose is not None
        yaw0 = self.odom_pose[2]
        target = _norm_angle(yaw0 + delta_rad)
        t0 = time.monotonic()
        tw = Twist()
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.03)
            rem = _norm_angle(target - self.odom_pose[2])
            if abs(rem) <= math.radians(0.25):
                break
            spd = max(0.05, min(ANG_SPEED, 1.8 * abs(rem)))
            tw.linear.x = 0.0
            tw.angular.z = spd if rem > 0 else -spd
            self.cmd_pub.publish(tw)
        self.stop(0.32)
        return _norm_angle(self.odom_pose[2] - yaw0)

    def drive_dist(self, dist_m: float, hold_heading: bool = True, timeout_s: float = 20.0) -> float:
        if abs(dist_m) < 0.002:
            return 0.0
        assert self.odom_pose is not None
        x0, y0, yaw0 = self.odom_pose
        sgn = 1.0 if dist_m >= 0 else -1.0
        goal_d = abs(dist_m)
        t0 = time.monotonic()
        tw = Twist()
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.03)
            rem = goal_d - math.hypot(self.odom_pose[0] - x0, self.odom_pose[1] - y0)
            if rem <= 0.0012:
                break
            tw.linear.x = sgn * max(0.016, min(LIN_SPEED, 1.2 * rem))
            tw.angular.z = (
                max(-0.05, min(0.05, 1.5 * _norm_angle(yaw0 - self.odom_pose[2])))
                if hold_heading else 0.0
            )
            self.cmd_pub.publish(tw)
        self.stop(0.4)
        return sgn * math.hypot(self.odom_pose[0] - x0, self.odom_pose[1] - y0)

    def drive_in_visual_trim(self, dist_m: float, timeout_s: float = 20.0) -> float:
        """Tweak 1: Straight-in guide entry with gentle live wheel_lat_err tracking!
        - Always drives forward (ZERO in-place rotation).
        - Clamps angular trim to ±0.045 rad/s (never swings into guide).
        - Falls back smoothly to odom heading hold if marker frame > 0.5s old.
        """
        if abs(dist_m) < 0.002:
            return 0.0
        assert self.odom_pose is not None
        x0, y0, yaw0 = self.odom_pose
        t0 = time.monotonic()
        tw = Twist()
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.03)
            done = math.hypot(self.odom_pose[0] - x0, self.odom_pose[1] - y0)
            rem_odom = dist_m - done
            # Use live camera dx when fresh for sub-mm longitudinal stop!
            if self.latest_marker is not None and (time.monotonic() - self.latest_marker_t) < 0.45:
                dx_cam, dy_cam, _ = self.latest_marker
                rem = min(rem_odom + 0.010, dx_cam)  # safety bounded by odom+10mm
                lat_err = wheel_lat_err_m(dx_cam, dy_cam)
                hdg_err = _norm_angle(yaw0 - self.odom_pose[2])
                # lat_err > 0 => marker LEFT => robot is RIGHT => steer slightly LEFT (+w)
                w = 4.0 * lat_err + 0.8 * hdg_err
                w = max(-0.045, min(0.045, w))
            else:
                rem = rem_odom
                w = max(-0.045, min(0.045, 1.5 * _norm_angle(yaw0 - self.odom_pose[2])))

            if rem <= 0.0008:
                break
            tw.linear.x = max(0.015, min(0.055, 1.1 * rem))
            tw.angular.z = w
            self.cmd_pub.publish(tw)
        self.stop(0.45)
        return math.hypot(self.odom_pose[0] - x0, self.odom_pose[1] - y0)

    def safe_undock_and_stage(self, back_m: float, lat_m: float, yaw_deg: float) -> None:
        self.drive_dist(-UNDOCK_BACK_M, hold_heading=True)
        extra_back = max(0.0, back_m - UNDOCK_BACK_M)
        if abs(lat_m) < 0.003:
            if extra_back > 0.002:
                self.drive_dist(-extra_back, hold_heading=True)
            if abs(yaw_deg) >= 0.5:
                self.turn_rel(math.radians(yaw_deg))
        else:
            d = math.hypot(extra_back, lat_m)
            tb = math.atan2(-lat_m, extra_back)
            self.turn_rel(tb)
            self.drive_dist(-d, hold_heading=True)
            self.turn_rel(_norm_angle(math.radians(yaw_deg) - tb))

    def dock_two_stage(self) -> Dict:
        t0 = time.monotonic()
        stage_ok = False
        stage_m = None
        for p in range(1, MAX_STAGE_PASSES + 1):
            m = self.measure(n_target=12, timeout_s=5.5)
            if m is None:
                print(f"    PASS {p}: MARKER_LOST", flush=True)
                break
            stage_m = m
            dx_m, dy_m, dyaw_deg = m
            dx_err = (dx_m - PRE_GUIDE_DX_M) * 1000.0
            lat_err = wheel_lat_err_m(dx_m, dy_m) * 1000.0
            yaw_err = dyaw_deg - REF_DYAW_DEG
            print(
                f"    STAGE P{p}: raw(dx={dx_m*1000:+.1f} dy={dy_m*1000:+.2f} yaw={dyaw_deg:+.2f}°) "
                f"| err(dx={dx_err:+.1f} lat={lat_err:+.2f} yaw={yaw_err:+.2f}°)",
                flush=True,
            )
            if abs(dx_err) <= STAGE_DX_TOL_MM and abs(lat_err) <= STAGE_DY_TOL_MM and abs(yaw_err) <= STAGE_YAW_TOL_DEG:
                stage_ok = True
                break
            gx, gy, g_yaw = compute_goal_axle_pose(dx_m, dy_m, dyaw_deg, PRE_GUIDE_DX_M)
            if gx < 0.050 and abs(gy) > 0.002:
                print(f"    STAGE P{p}: gx={gx*1000:.1f}mm too close -> backup 100mm", flush=True)
                self.drive_dist(-0.100, hold_heading=True)
                continue
            d = math.hypot(gx, gy)
            t1 = math.atan2(gy, gx)
            if abs(math.degrees(t1)) > 45.0 and d < 0.060:
                print(f"    STAGE P{p}: sharp spin {math.degrees(t1):+.1f}deg for {d*1000:.1f}mm -> backup 100mm", flush=True)
                self.drive_dist(-0.100, hold_heading=True)
                continue
            t2 = _norm_angle(g_yaw - t1)
            print(
                f"    STAGE P{p} PLAN: T1={math.degrees(t1):+.2f}° -> D={d*1000:.1f}mm -> T2={math.degrees(t2):+.2f}°",
                flush=True,
            )
            a1 = self.turn_rel(t1)
            dd = self.drive_dist(d, hold_heading=True)
            a2 = self.turn_rel(t2)
            print(
                f"    STAGE P{p} EXEC: T1={math.degrees(a1):+.2f}° -> D={dd*1000:.1f}mm -> T2={math.degrees(a2):+.2f}°",
                flush=True,
            )

        if not stage_ok:
            m_chk = self.measure(n_target=12, timeout_s=5.5)
            if m_chk is not None:
                stage_m = m_chk
                dx_err = (m_chk[0] - PRE_GUIDE_DX_M) * 1000.0
                lat_err = wheel_lat_err_m(m_chk[0], m_chk[1]) * 1000.0
                yaw_err = m_chk[2] - REF_DYAW_DEG
                print(
                    f"    STAGE VERIFY: raw(dx={m_chk[0]*1000:+.1f} dy={m_chk[1]*1000:+.2f} yaw={m_chk[2]:+.2f}°) "
                    f"| err(dx={dx_err:+.1f} lat={lat_err:+.2f} yaw={yaw_err:+.2f}°)",
                    flush=True,
                )
                if abs(dx_err) <= STAGE_DX_TOL_MM and abs(lat_err) <= STAGE_DY_TOL_MM and abs(yaw_err) <= STAGE_YAW_TOL_DEG:
                    stage_ok = True

        final_m = None
        if stage_ok and stage_m is not None:
            print(f"    STAGE 2 (VISUAL TRIM): STRAIGHT IN {stage_m[0]*1000:.1f}mm", flush=True)
            self.drive_in_visual_trim(max(0.0, stage_m[0]))
            final_m = self.measure(n_target=12, timeout_s=5.5)

        ms = int((time.monotonic() - t0) * 1000)
        ok = False
        fin = None
        if final_m is not None:
            dx_mm = final_m[0] * 1000.0
            dy_mm = final_m[1] * 1000.0
            dyaw = final_m[2]
            err_ref_mm = math.hypot(dx_mm, dy_mm - REF_DY_M * 1000.0)
            err_zero_mm = math.hypot(dx_mm, dy_mm)
            ok = err_ref_mm <= FINAL_POS_TOL_MM and abs(dyaw - REF_DYAW_DEG) <= FINAL_YAW_TOL_DEG
            fin = {
                "dx_mm": round(dx_mm, 2),
                "dy_mm": round(dy_mm, 2),
                "dyaw_deg": round(dyaw, 2),
                "err_ref_mm": round(err_ref_mm, 2),
                "err_zero_mm": round(err_zero_mm, 2),
                "yaw_err_ref_deg": round(abs(dyaw - REF_DYAW_DEG), 2),
            }
        return {
            "success": ok,
            "stage_ok": stage_ok,
            "step_ms": ms,
            "final": fin,
        }


def main() -> int:
    rclpy.init()
    n = Imp1TwoStageNode()
    results = []
    try:
        t0 = time.monotonic()
        while n.odom_pose is None and (time.monotonic() - t0) < 25.0:
            rclpy.spin_once(n, timeout_sec=0.1)
        if n.odom_pose is None:
            print("ABORT: no /odom", flush=True)
            return 2

        for idx, (name, back_m, lat_m, yaw_deg) in enumerate(TRIALS, 1):
            print(f"\n=== [{idx}/{len(TRIALS)}] {name} (back={back_m*1000:.0f} lat={lat_m*1000:+.0f} yaw={yaw_deg:+.1f}°) ===", flush=True)
            n.safe_undock_and_stage(back_m, lat_m, yaw_deg)
            res = n.dock_two_stage()
            res["name"] = name
            results.append(res)
            fn = res["final"]
            if fn:
                print(
                    f"  >>> RESULT [{name}]: success={res['success']} err_ref={fn['err_ref_mm']:.2f}mm "
                    f"(err_zero={fn['err_zero_mm']:.2f}mm, dx={fn['dx_mm']:+.2f}, dy={fn['dy_mm']:+.2f}) "
                    f"yaw={fn['dyaw_deg']:+.2f}° (|Δ|={fn['yaw_err_ref_deg']:.2f}°) time={res['step_ms']/1000:.2f}s",
                    flush=True,
                )
                if fn["err_ref_mm"] > 15.0:
                    print("ABORT: err_ref > 15mm safety limit", flush=True)
                    break
            else:
                print(f"  >>> RESULT [{name}]: success=False stage_ok={res['stage_ok']}", flush=True)
                break

        ok_cnt = sum(1 for r in results if r["success"])
        ers = [r["final"]["err_ref_mm"] for r in results if r["final"]]
        ezs = [r["final"]["err_zero_mm"] for r in results if r["final"]]
        dys = [r["final"]["dy_mm"] for r in results if r["final"]]
        yes = [r["final"]["yaw_err_ref_deg"] for r in results if r["final"]]
        tms = [r["step_ms"] / 1000.0 for r in results if r["success"]]
        print("\n=== IMP1 SUMMARY ===", flush=True)
        if ers:
            dm = sum(dys) / len(dys)
            ds = math.sqrt(sum((v - dm) ** 2 for v in dys) / len(dys))
            print(
                f"PASS: {ok_cnt}/{len(results)} | "
                f"err_ref mean={sum(ers)/len(ers):.2f}mm max={max(ers):.2f}mm | "
                f"err_zero mean={sum(ezs)/len(ezs):.2f}mm max={max(ezs):.2f}mm | "
                f"dy mean={dm:+.2f}mm std=±{ds:.2f}mm | "
                f"yaw_err mean={sum(yes)/len(yes):.2f}° max={max(yes):.2f}° | "
                f"time mean={(sum(tms)/len(tms)) if tms else 0:.2f}s",
                flush=True,
            )
        with open("/tmp/today_imp1_results.json", "w", encoding="utf-8") as f:
            json.dump(results, f, indent=2)
    finally:
        n.stop(0.25)
        n.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
