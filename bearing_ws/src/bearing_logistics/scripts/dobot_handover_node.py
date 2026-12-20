#!/usr/bin/env python3
"""ROS 2 Dobot Handover Action Server (/cell/handover_tray, F-B13) on Master RPi (③)."""

from __future__ import annotations

import threading
from typing import Callable, Optional, Sequence

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectoryPoint

from bearing_interfaces.action import HandoverTray
from bearing_logistics_py.config_loader import load_config
from bearing_logistics_py.dobot_adapter import (
    DobotHandoverController,
    GazeboTrajectoryDobotTransport,
    MockDobotTransport,
    load_dobot_teach_config,
)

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
_DOBOT_JOINT_NAMES = (
    "dobot_joint_1",
    "dobot_joint_2",
    "dobot_joint_3",
    "dobot_joint_4",
)


class _Ros2GazeboTrajBridge:
    """Dispatches FollowJointTrajectory goals to Gazebo /dobot/joint_trajectory_controller."""

    def __init__(self, node: Node, cb_group: ReentrantCallbackGroup) -> None:
        self._node = node
        self._cli = ActionClient(
            node,
            FollowJointTrajectory,
            "/dobot/joint_trajectory_controller/follow_joint_trajectory",
            callback_group=cb_group,
        )
        self._grip_pub = node.create_publisher(Bool, "/dobot/grip_closed", 10)
        self._suction_pub = node.create_publisher(Bool, "/dobot/suction_active", 10)
        self._goal_lock = threading.Lock()
        self._active_handle = None

    def wait_for_controller(self, timeout_s: float = 2.0) -> bool:
        return bool(self._cli.wait_for_server(timeout_sec=timeout_s))

    def send_trajectory(
        self,
        positions: Sequence[float],
        duration_s: float,
        on_done: Callable[[bool], None],
    ) -> None:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(_DOBOT_JOINT_NAMES)
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        sec = int(duration_s)
        nsec = int(round((duration_s - sec) * 1e9))
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        goal.trajectory.points = [pt]

        send_future = self._cli.send_goal_async(goal)

        def _on_goal_response(fut) -> None:
            try:
                handle = fut.result()
            except Exception:
                on_done(False)
                return
            if not handle.accepted:
                on_done(False)
                return
            with self._goal_lock:
                self._active_handle = handle
            res_future = handle.get_result_async()
            res_future.add_done_callback(lambda rf: self._on_result(rf, on_done))

        send_future.add_done_callback(_on_goal_response)

    def _on_result(self, res_future, on_done: Callable[[bool], None]) -> None:
        with self._goal_lock:
            self._active_handle = None
        try:
            wrapped = res_future.result()
            # action_msgs/GoalStatus.STATUS_SUCCEEDED == 4 and error_code == 0
            ok = (wrapped.status == 4) and (int(wrapped.result.error_code) == 0)
        except Exception:
            ok = False
        on_done(ok)

    def cancel_active(self) -> None:
        with self._goal_lock:
            handle = self._active_handle
        if handle is not None:
            handle.cancel_goal_async()

    def publish_grip(self, closed: bool) -> None:
        msg = Bool()
        msg.data = bool(closed)
        self._grip_pub.publish(msg)
        self._suction_pub.publish(msg)


class DobotHandoverNode(Node):
    """Executes /cell/handover_tray goals using DobotHandoverController."""

    def __init__(self) -> None:
        super().__init__("dobot_handover")
        self.declare_parameter("config_path", "")
        self.declare_parameter("teach_config_path", "")
        self.declare_parameter("mode", "")
        self.declare_parameter("sim_backend", "auto")
        self.declare_parameter("end_effector", "")

        cfg_path = self.get_parameter("config_path").get_parameter_value().string_value
        teach_path = self.get_parameter("teach_config_path").get_parameter_value().string_value
        cfg = load_config(cfg_path or None)
        teach_cfg = load_dobot_teach_config(teach_path or None)
        mode_override = self.get_parameter("mode").get_parameter_value().string_value
        mode = mode_override or str(cfg["system"]["mode"])
        sim_backend = (
            self.get_parameter("sim_backend").get_parameter_value().string_value or "auto"
        ).strip().lower()
        limits = cfg.get("safety_limits", {})
        ee_override = self.get_parameter("end_effector").get_parameter_value().string_value
        end_effector = (ee_override or str(limits.get("dobot_end_effector", "suction"))).strip().lower()

        tmo = cfg.get("timeouts_ms", {})
        ports = cfg.get("hardware_ports", {})

        self._cb_group = ReentrantCallbackGroup()
        transport = None
        self._gz_bridge: Optional[_Ros2GazeboTrajBridge] = None
        skip_init_home = False

        if mode == "sim" and sim_backend in ("auto", "gazebo"):
            bridge = _Ros2GazeboTrajBridge(self, self._cb_group)
            wait_s = 15.0 if sim_backend == "gazebo" else 2.0
            if bridge.wait_for_controller(timeout_s=wait_s):
                self._gz_bridge = bridge
                transport = GazeboTrajectoryDobotTransport(
                    send_traj_fn=bridge.send_trajectory,
                    cancel_traj_fn=bridge.cancel_active,
                    on_grip_fn=bridge.publish_grip,
                )
                # Startup home requires rclpy executor callbacks; execute first goal safely after spin.
                skip_init_home = True
                self.get_logger().info("Dobot Gazebo trajectory controller connected (/dobot/joint_trajectory_controller)")
            elif sim_backend == "gazebo":
                raise RuntimeError(
                    "sim_backend='gazebo' requested, but /dobot/joint_trajectory_controller/follow_joint_trajectory is unavailable"
                )
            else:
                transport = MockDobotTransport()
                self.get_logger().info("Gazebo Dobot controller not active; falling back to MockDobotTransport")

        self._ctrl = DobotHandoverController(
            mode=mode,
            port=str(ports.get("dobot_serial", "/dev/dobot")),
            vel_scale=float(limits.get("dobot_max_vel_scale", 0.3)),
            acc_scale=float(limits.get("dobot_max_acc_scale", 0.3)),
            handover_timeout_s=float(tmo.get("handover_action", 20000)) / 1000.0,
            end_effector=end_effector,
            table_height_abs_mm=float(teach_cfg["table_height_abs_mm"]),
            slot_coords_mm=teach_cfg["slots_mm"],
            tb3_dock_coords_mm=teach_cfg["tb3_dock_mm"],
            transport=transport,
        )
        if skip_init_home:
            self._ctrl._transport.connect(self._ctrl.port, self._ctrl.vel_scale, self._ctrl.acc_scale)
            self._ctrl._transport.clear_alarms()
        else:
            self._ctrl.initialize()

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
        self.get_logger().info(f"dobot_handover ready (mode={mode}, end_effector={end_effector})")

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
