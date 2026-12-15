#!/usr/bin/env python3
"""ROS 2 Dobot Handover Action Server (/cell/handover_tray, F-B13) on Master RPi (③)."""

from __future__ import annotations

import threading

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from bearing_interfaces.action import HandoverTray
from bearing_logistics_py.config_loader import load_config
from bearing_logistics_py.dobot_adapter import DobotHandoverController

_STAGE_TO_PHASE = {
    "APPROACH_PICK": "APPROACH_TRAY",
    "GRASP_TRAY": "GRASP_TRAY",
    "LIFT_TRAY": "TRANSFER",
    "MOVE_TO_PLACE": "TRANSFER",
    "RELEASE_TRAY": "RELEASE_TRAY",
    "RETRACT": "RELEASE_TRAY",
    "DONE": "RELEASE_TRAY",
}

_VALID_COMMANDS = frozenset({"LOAD_TO_AMR", "RETURN_TO_SLOT"})
_VALID_SLOTS = frozenset({"SLOT_A", "SLOT_B"})


class DobotHandoverNode(Node):
    """Executes /cell/handover_tray goals using DobotHandoverController."""

    def __init__(self) -> None:
        super().__init__("dobot_handover")
        self.declare_parameter("config_path", "")
        self.declare_parameter("mode", "")

        cfg_path = self.get_parameter("config_path").get_parameter_value().string_value
        cfg = load_config(cfg_path or None)
        mode_override = self.get_parameter("mode").get_parameter_value().string_value
        mode = mode_override or str(cfg["system"]["mode"])

        limits = cfg.get("safety_limits", {})
        tmo = cfg.get("timeouts_ms", {})
        ports = cfg.get("hardware_ports", {})

        self._ctrl = DobotHandoverController(
            mode=mode,
            port=str(ports.get("dobot_serial", "/dev/dobot")),
            vel_scale=float(limits.get("dobot_max_vel_scale", 0.3)),
            acc_scale=float(limits.get("dobot_max_acc_scale", 0.3)),
            handover_timeout_s=float(tmo.get("handover_action", 20000)) / 1000.0,
        )
        self._ctrl.initialize()

        self._cb_group = ReentrantCallbackGroup()
        self._busy_lock = threading.Lock()
        self._estop_active = False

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

        self._action_server = ActionServer(
            self,
            HandoverTray,
            "/cell/handover_tray",
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )
        self.get_logger().info(f"dobot_handover ready (mode={mode})")

    def _on_estop(self, msg: Bool) -> None:
        active = bool(msg.data)
        self._estop_active = active
        if active:
            self._ctrl.set_estop(True)
            self.get_logger().warn("E-Stop active: Dobot queue force-stopped (grip preserved)")
        else:
            self._ctrl.set_estop(False)
            self._ctrl._transport.clear_alarms()
            self.get_logger().info("E-Stop cleared: alarms cleared (no auto-home)")

    def _goal_callback(self, goal_request: HandoverTray.Goal) -> GoalResponse:
        if self._estop_active:
            self.get_logger().warn("Rejected handover goal: E-Stop is active")
            return GoalResponse.REJECT
        if goal_request.command not in _VALID_COMMANDS or goal_request.target_slot not in _VALID_SLOTS:
            self.get_logger().warn(
                f"Rejected invalid handover goal: command={goal_request.command}, slot={goal_request.target_slot}"
            )
            return GoalResponse.REJECT
        if not self._busy_lock.acquire(blocking=False):
            self.get_logger().warn("Rejected handover goal: another handover is already in progress")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle) -> CancelResponse:
        del goal_handle
        self._ctrl.request_cancel()
        return CancelResponse.ACCEPT

    def _execute_callback(self, goal_handle) -> HandoverTray.Result:
        req = goal_handle.request
        feedback_msg = HandoverTray.Feedback()
        result = HandoverTray.Result()

        def _on_feedback(stage: str, ratio: float) -> None:
            feedback_msg.phase = _STAGE_TO_PHASE.get(stage, "TRANSFER")
            feedback_msg.progress_ratio = float(ratio)
            goal_handle.publish_feedback(feedback_msg)

        try:
            exec_res = self._ctrl.execute_handover(
                command=req.command,
                target_slot=req.target_slot,
                feedback_cb=_on_feedback,
            )
            result.success = exec_res.success
            result.step_ms = int(exec_res.step_ms)
            result.fail_code = exec_res.fail_code

            if exec_res.cancelled or goal_handle.is_cancel_requested:
                goal_handle.canceled()
            elif exec_res.success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
            return result
        finally:
            self._busy_lock.release()

    def destroy_node(self) -> bool:
        self._ctrl.shutdown()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DobotHandoverNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
