#!/usr/bin/env python3
"""ROS 2 4-Stage Precision Docking Action Server (/amr/precision_dock, F-B18/F-B19)."""

from __future__ import annotations

import math
import threading
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from bearing_logistics.action import PrecisionDock
from bearing_logistics_py.config_loader import load_config
from bearing_logistics_py.precision_dock_core import (
    DockPoseProvider,
    MarkerObservation,
    PrecisionDockController,
)

_VALID_STATIONS = frozenset({"HANDOVER_LOAD", "HANDOVER_RETURN"})


def _quat_to_yaw_deg(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


class _RosDockProvider(DockPoseProvider):
    """Bridges /amr/marker_pose (sim/real) or scripted convergence (mock) with /cmd_vel_dock."""

    def __init__(self, node: "PrecisionDockNode", mode: str) -> None:
        self._node = node
        self._mode = mode
        self._mock_step = 0
        self._mock_seq = (
            MarkerObservation(True, 200.0, 10.0, 3.5),
            MarkerObservation(True, 100.0, 6.0, 2.2),
            MarkerObservation(True, 14.0, 4.0, 1.5),
            MarkerObservation(True, 4.2, 1.8, 0.7),
        )

    def reset_mock(self) -> None:
        self._mock_step = 0

    def read_marker(self) -> Optional[MarkerObservation]:
        if self._mode == "mock":
            idx = min(self._mock_step, len(self._mock_seq) - 1)
            obs = self._mock_seq[idx]
            self._mock_step += 1
            return obs
        return self._node.get_fresh_marker()

    def send_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        self._node.publish_dock_vel(linear_x, angular_z)

    def stop(self) -> None:
        self._node.publish_dock_vel(0.0, 0.0)


class PrecisionDockNode(Node):
    """Executes /amr/precision_dock goals and publishes velocity to /cmd_vel_dock."""

    def __init__(self) -> None:
        super().__init__("tb3_precision_dock")
        self.declare_parameter("config_path", "")
        self.declare_parameter("mode", "")
        self.declare_parameter("target_dx_m", 0.30)

        cfg_path = self.get_parameter("config_path").get_parameter_value().string_value
        cfg = load_config(cfg_path or None)
        mode_override = self.get_parameter("mode").get_parameter_value().string_value
        self._mode = mode_override or str(cfg["system"]["mode"])
        self._target_dx_m = float(self.get_parameter("target_dx_m").get_parameter_value().double_value)

        self._dock_cfg = cfg.get("docking", {})
        self._tmo_cfg = cfg.get("timeouts_ms", {})

        self._cb_group = ReentrantCallbackGroup()
        self._busy_lock = threading.Lock()
        self._marker_lock = threading.Lock()
        self._estop_active = False
        self._active_ctrl: Optional[PrecisionDockController] = None
        self._last_marker: Optional[MarkerObservation] = None
        self._last_marker_ts: float = 0.0

        estop_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool,
            "/cell/emergency_stop",
            self._on_estop,
            estop_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            PoseStamped,
            "/amr/marker_pose",
            self._on_marker_pose,
            10,
            callback_group=self._cb_group,
        )
        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel_dock", 10)
        self._provider = _RosDockProvider(self, self._mode)

        self._action_server = ActionServer(
            self,
            PrecisionDock,
            "/amr/precision_dock",
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )
        self.get_logger().info(f"tb3_precision_dock ready (mode={self._mode})")

    def _on_estop(self, msg: Bool) -> None:
        active = bool(msg.data)
        self._estop_active = active
        if active:
            if self._active_ctrl is not None:
                self._active_ctrl.request_cancel()
            self.publish_dock_vel(0.0, 0.0)
            self.get_logger().warn("E-Stop active: precision dock aborted and /cmd_vel_dock=0")

    def _on_marker_pose(self, msg: PoseStamped) -> None:
        obs = MarkerObservation(
            visible=True,
            dx_mm=float(msg.pose.position.x) * 1000.0,
            dy_mm=float(msg.pose.position.y) * 1000.0,
            dyaw_deg=_quat_to_yaw_deg(
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ),
        )
        with self._marker_lock:
            self._last_marker = obs
            self._last_marker_ts = time.monotonic()

    def get_fresh_marker(self, max_age_s: float = 0.5) -> Optional[MarkerObservation]:
        with self._marker_lock:
            if self._last_marker is None:
                return None
            if (time.monotonic() - self._last_marker_ts) > max_age_s:
                return MarkerObservation(visible=False, dx_mm=999.0, dy_mm=999.0, dyaw_deg=180.0)
            return self._last_marker

    def publish_dock_vel(self, linear_x: float, angular_z: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self._cmd_pub.publish(msg)

    def _goal_callback(self, goal_request: PrecisionDock.Goal) -> GoalResponse:
        if self._estop_active:
            self.get_logger().warn("Rejected precision dock goal: E-Stop is active")
            return GoalResponse.REJECT
        if goal_request.station_id not in _VALID_STATIONS:
            self.get_logger().warn(f"Rejected invalid station_id: {goal_request.station_id}")
            return GoalResponse.REJECT
        if not self._busy_lock.acquire(blocking=False):
            self.get_logger().warn("Rejected precision dock goal: docking already in progress")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle) -> CancelResponse:
        del goal_handle
        if self._active_ctrl is not None:
            self._active_ctrl.request_cancel()
        self.publish_dock_vel(0.0, 0.0)
        return CancelResponse.ACCEPT

    def _execute_callback(self, goal_handle) -> PrecisionDock.Result:
        req = goal_handle.request
        feedback_msg = PrecisionDock.Feedback()
        result = PrecisionDock.Result()

        max_retries = req.max_retries if req.max_retries > 0 else int(self._dock_cfg.get("dock_max_retries", 3))
        pos_tol_mm = req.pos_tol_mm if req.pos_tol_mm > 0.0 else float(self._dock_cfg.get("dock_pos_tol_mm", 10.0))
        yaw_tol_deg = req.yaw_tol_deg if req.yaw_tol_deg > 0.0 else float(self._dock_cfg.get("dock_yaw_tol_deg", 3.0))
        settle_ms = req.settle_ms if req.settle_ms > 0 else int(self._dock_cfg.get("settle_ms", 800))

        ctrl = PrecisionDockController(
            approach_vel_mps=float(self._dock_cfg.get("dock_approach_vel", 0.08)),
            max_retries=max_retries,
            pos_tol_mm=pos_tol_mm,
            yaw_tol_deg=yaw_tol_deg,
            settle_ms=settle_ms,
            timeout_s=float(self._tmo_cfg.get("docking_action", 30000)) / 1000.0,
            target_dx_m=self._target_dx_m,
            align_timeout_s=14.0 if self._mode != "mock" else 0.5,
        )
        self._active_ctrl = ctrl
        if self._mode == "mock":
            self._provider.reset_mock()

        def _on_feedback(stage: str, dx_mm: float, dy_mm: float, dyaw_deg: float) -> None:
            feedback_msg.stage = stage
            feedback_msg.dx_mm = float(dx_mm)
            feedback_msg.dy_mm = float(dy_mm)
            feedback_msg.dyaw_deg = float(dyaw_deg)
            goal_handle.publish_feedback(feedback_msg)

        try:
            outcome = ctrl.execute(self._provider, feedback_cb=_on_feedback)
            result.success = outcome.success
            result.dock_pos_err_mm = float(outcome.dock_pos_err_mm)
            result.dock_yaw_err_deg = float(outcome.dock_yaw_err_deg)
            result.retries_used = int(outcome.retries_used)
            result.step_ms = int(outcome.step_ms)
            result.fail_code = outcome.fail_code

            if goal_handle.is_cancel_requested or self._estop_active:
                goal_handle.canceled()
            elif outcome.success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
            return result
        finally:
            self._active_ctrl = None
            self.publish_dock_vel(0.0, 0.0)
            self._busy_lock.release()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PrecisionDockNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_dock_vel(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
