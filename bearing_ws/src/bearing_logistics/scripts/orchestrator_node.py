#!/usr/bin/env python3
"""ROS 2 Central Orchestrator Node (F-B01, F-B02, F-B05, F-B08a) on Master RPi (③)."""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Callable, Optional

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from bearing_interfaces.action import HandoverTray, PickPlace
from bearing_interfaces.srv import InspectPart, SetWorkOrder
from bearing_logistics.action import PrecisionDock
from bearing_logistics.srv import OperatorCmd
from bearing_logistics_py.batch_fsm import (
    BatchTransferFSM,
    DockResult,
    HandoverResult,
    NavResult,
)
from bearing_logistics_py.config_loader import load_config
from bearing_logistics_py.cycle_fsm import (
    CycleOrchestrator,
    InspectResult,
    MockWorkcellAdapter,
    PickPlaceGoal,
    PickPlaceResult,
    WorkcellAdapterBase,
    WorkOrder,
)
from bearing_logistics_py.edge_logger import EdgeLogger
from bearing_logistics_py.modbus_client import (
    ConveyorClientBase,
    MockConveyorClient,
    ModbusTcpConveyorClient,
)
from bearing_logistics_py.slot_mutex import (
    CORRIDOR_SLOTS,
    IN_TRANSIT_SLOT_STATES,
    CorridorMutex,
    SlotManager,
    SlotState,
)


def _ensure_runtime_locks(obj: object) -> None:
    if not hasattr(obj, "_cycle_exec_lock"):
        setattr(obj, "_cycle_exec_lock", threading.Lock())
    if not hasattr(obj, "_batch_exec_lock"):
        setattr(obj, "_batch_exec_lock", threading.Lock())
    if not hasattr(obj, "_batch_cmd_lock"):
        setattr(obj, "_batch_cmd_lock", threading.Lock())
    if not hasattr(obj, "_pending_return_slot"):
        setattr(obj, "_pending_return_slot", None)


def _get_slot_manager(obj: object) -> SlotManager:
    slots = getattr(obj, "_slots", None)
    if slots is not None:
        return slots
    return getattr(obj, "_orchestrator")._slots


class Ros2WorkcellAdapter(WorkcellAdapterBase):
    """ROS 2 Service/Action adapter for Part A workcell (/cell/inspect, /cell/pick_place)."""

    def __init__(self, node: Node, cb_group: ReentrantCallbackGroup) -> None:
        self._node = node
        self._inspect_cli = node.create_client(InspectPart, "/cell/inspect", callback_group=cb_group)
        self._pick_cli = ActionClient(node, PickPlace, "/cell/pick_place", callback_group=cb_group)
        self._active_goal_handle = None
        self._goal_lock = threading.Lock()

    def inspect(self, timeout_ms: int) -> InspectResult:
        timeout_s = timeout_ms / 1000.0
        if not self._inspect_cli.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError("/cell/inspect service unavailable")
        req = InspectPart.Request()
        req.trigger = True
        future = self._inspect_cli.call_async(req)
        if not self._wait_future(future, timeout_s):
            raise TimeoutError(f"/cell/inspect timed out after {timeout_ms}ms")
        res = future.result()
        return InspectResult(
            part_type=res.part_type,
            verdict=res.verdict,
            glare_pixel_ratio=float(res.glare_pixel_ratio),
            pick_x_m=float(res.pick_x_m),
            pick_y_m=float(res.pick_y_m),
            pick_z_m=float(res.pick_z_m),
            step_ms=int(res.step_ms),
            fail_code=res.fail_code,
        )

    def pick_place(
        self,
        goal: PickPlaceGoal,
        timeout_ms: int,
        on_feedback: Optional[Callable[[str, float], None]] = None,
    ) -> PickPlaceResult:
        timeout_s = timeout_ms / 1000.0
        if not self._pick_cli.wait_for_server(timeout_sec=min(timeout_s, 3.0)):
            raise TimeoutError("/cell/pick_place action server unavailable")

        msg = PickPlace.Goal()
        msg.part_type = goal.part_type
        msg.verdict = goal.verdict
        msg.target_slot = goal.target_slot
        msg.pocket_idx = int(goal.pocket_idx)
        msg.pick_x_m = float(goal.pick_x_m)
        msg.pick_y_m = float(goal.pick_y_m)
        msg.pick_z_m = float(goal.pick_z_m)
        msg.pick_mode = goal.pick_mode

        def _fb_cb(feedback_msg) -> None:
            if on_feedback is not None:
                fb = feedback_msg.feedback
                on_feedback(str(fb.phase), float(fb.progress_ratio))

        send_future = self._pick_cli.send_goal_async(msg, feedback_callback=_fb_cb)
        if not self._wait_future(send_future, min(timeout_s, 3.0)):
            raise TimeoutError("/cell/pick_place goal send timed out")

        goal_handle = send_future.result()
        if not goal_handle.accepted:
            return PickPlaceResult(success=False, place_err_mm=0.0, step_ms=0, fail_code="JIG_GRASP_FAIL")

        with self._goal_lock:
            self._active_goal_handle = goal_handle

        try:
            result_future = goal_handle.get_result_async()
            if not self._wait_future(result_future, timeout_s):
                goal_handle.cancel_goal_async()
                raise TimeoutError(f"/cell/pick_place result timed out after {timeout_ms}ms")
            res = result_future.result().result
            return PickPlaceResult(
                success=bool(res.success),
                place_err_mm=float(res.place_err_mm),
                step_ms=int(res.step_ms),
                fail_code=str(res.fail_code),
            )
        finally:
            with self._goal_lock:
                self._active_goal_handle = None

    def cancel_active(self) -> None:
        with self._goal_lock:
            if self._active_goal_handle is not None:
                self._active_goal_handle.cancel_goal_async()

    @staticmethod
    def _wait_future(future, timeout_s: float) -> bool:
        done_event = threading.Event()
        future.add_done_callback(lambda _: done_event.set())
        return done_event.wait(timeout=timeout_s)


class Ros2BatchGateway:
    """ROS 2 Action gateway for BatchTransferFSM (/amr/precision_dock, /cell/handover_tray, Nav2)."""

    def __init__(
        self,
        node: Node,
        cb_group: ReentrantCallbackGroup,
        cfg: dict,
        mode: str,
        sim_nav_bypass: bool = False,
    ) -> None:
        self._node = node
        self._cfg = cfg
        self._mode = mode
        self._sim_nav_bypass = bool(sim_nav_bypass) and mode == "sim"
        self._dock_cli = ActionClient(node, PrecisionDock, "/amr/precision_dock", callback_group=cb_group)
        self._handover_cli = ActionClient(node, HandoverTray, "/cell/handover_tray", callback_group=cb_group)
        self._nav_cli = ActionClient(node, NavigateToPose, "/navigate_to_pose", callback_group=cb_group)
        self._sim_nav_pub = node.create_publisher(Twist, "/cmd_vel_nav", 10) if self._sim_nav_bypass else None
        self._sim_unload_pub = node.create_publisher(Bool, "/amr/unload_done", 10) if self._sim_nav_bypass else None
        self.last_retries_used: int = 0

    def precision_dock(self, station_id: str) -> DockResult:
        dock_cfg = self._cfg.get("docking", {})
        tmo_ms = int(self._cfg.get("timeouts_ms", {}).get("docking_action", 30000))
        timeout_s = tmo_ms / 1000.0
        if not self._dock_cli.wait_for_server(timeout_sec=min(timeout_s, 3.0)):
            return DockResult(False, 999.0, 180.0, 0, 0, "COM_TIMEOUT")

        goal = PrecisionDock.Goal()
        goal.station_id = station_id
        goal.max_retries = int(dock_cfg.get("dock_max_retries", 3))
        goal.pos_tol_mm = float(dock_cfg.get("dock_pos_tol_mm", 10.0))
        goal.yaw_tol_deg = float(dock_cfg.get("dock_yaw_tol_deg", 3.0))
        goal.settle_ms = int(dock_cfg.get("settle_ms", 800))

        send_future = self._dock_cli.send_goal_async(goal)
        if not Ros2WorkcellAdapter._wait_future(send_future, min(timeout_s, 3.0)):
            return DockResult(False, 999.0, 180.0, 0, 0, "COM_TIMEOUT")
        handle = send_future.result()
        if not handle.accepted:
            return DockResult(False, 999.0, 180.0, 0, 0, "DOCK_TOL_EXCEED")

        res_future = handle.get_result_async()
        if not Ros2WorkcellAdapter._wait_future(res_future, timeout_s):
            handle.cancel_goal_async()
            return DockResult(False, 999.0, 180.0, 0, tmo_ms, "COM_TIMEOUT")
        res = res_future.result().result
        self.last_retries_used = int(res.retries_used)
        return DockResult(
            success=bool(res.success),
            dock_pos_err_mm=float(res.dock_pos_err_mm),
            dock_yaw_err_deg=float(res.dock_yaw_err_deg),
            retries_used=int(res.retries_used),
            step_ms=int(res.step_ms),
            fail_code=str(res.fail_code),
        )

    def handover_tray(self, command: str, target_slot: str) -> HandoverResult:
        tmo_ms = int(self._cfg.get("timeouts_ms", {}).get("handover_action", 20000))
        timeout_s = tmo_ms / 1000.0
        if not self._handover_cli.wait_for_server(timeout_sec=min(timeout_s, 3.0)):
            return HandoverResult(False, 0, "COM_TIMEOUT")

        goal = HandoverTray.Goal()
        goal.command = command
        goal.target_slot = target_slot
        send_future = self._handover_cli.send_goal_async(goal)
        if not Ros2WorkcellAdapter._wait_future(send_future, min(timeout_s, 3.0)):
            return HandoverResult(False, 0, "COM_TIMEOUT")
        handle = send_future.result()
        if not handle.accepted:
            return HandoverResult(False, 0, "JIG_GRASP_FAIL")

        res_future = handle.get_result_async()
        if not Ros2WorkcellAdapter._wait_future(res_future, timeout_s):
            handle.cancel_goal_async()
            return HandoverResult(False, tmo_ms, "COM_TIMEOUT")
        res = res_future.result().result
        return HandoverResult(bool(res.success), int(res.step_ms), str(res.fail_code))

    def navigate_to(self, waypoint_name: str) -> NavResult:
        if self._mode == "mock":
            time.sleep(0.2)
            return NavResult(True, 200, "NONE")
        if self._sim_nav_bypass and self._sim_nav_pub is not None:
            started = time.monotonic()
            twist = Twist()
            if waypoint_name == "drop_off":
                # Drive TB3 back ~0.77m onto the yellow dropoff_pad (x ~ -0.97m), then signal tray unload
                twist.linear.x = -0.14
                for _ in range(55):
                    self._sim_nav_pub.publish(twist)
                    time.sleep(0.1)
                self._sim_nav_pub.publish(Twist())
                if self._sim_unload_pub is not None:
                    unload_msg = Bool()
                    unload_msg.data = True
                    self._sim_unload_pub.publish(unload_msg)
            elif waypoint_name == "handover_pre_dock":
                # Drive TB3 forward ~0.50m back into docking bay facing ArUco ID=10 (x ~ -0.47m)
                twist.linear.x = 0.14
                for _ in range(36):
                    self._sim_nav_pub.publish(twist)
                    time.sleep(0.1)
                self._sim_nav_pub.publish(Twist())
            else:
                time.sleep(0.4)
            elapsed = max(0, int(round((time.monotonic() - started) * 1000.0)))
            return NavResult(True, elapsed, "NONE")

        wps = self._cfg.get("amr_waypoints", {})
        coords = wps.get(waypoint_name, [0.0, 0.0, 0.0])
        tmo_ms = int(self._cfg.get("timeouts_ms", {}).get("nav2_action", 45000))
        timeout_s = tmo_ms / 1000.0
        if not self._nav_cli.wait_for_server(timeout_sec=min(timeout_s, 3.0)):
            return NavResult(False, 0, "COM_TIMEOUT")

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self._node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(coords[0])
        goal.pose.pose.position.y = float(coords[1])
        yaw = float(coords[2])
        goal.pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(yaw * 0.5)

        started = time.monotonic()
        send_future = self._nav_cli.send_goal_async(goal)
        if not Ros2WorkcellAdapter._wait_future(send_future, min(timeout_s, 3.0)):
            return NavResult(False, 0, "COM_TIMEOUT")
        handle = send_future.result()
        if not handle.accepted:
            return NavResult(False, 0, "COM_TIMEOUT")

        res_future = handle.get_result_async()
        if not Ros2WorkcellAdapter._wait_future(res_future, timeout_s):
            handle.cancel_goal_async()
            return NavResult(False, tmo_ms, "COM_TIMEOUT")
        elapsed = max(0, int(round((time.monotonic() - started) * 1000.0)))
        status = res_future.result().status
        # action_msgs/GoalStatus.STATUS_SUCCEEDED == 4
        return NavResult(status == 4, elapsed, "NONE" if status == 4 else "COM_TIMEOUT")


class OrchestratorNode(Node):
    """Master RPi ROS 2 node owning CYCLE FSM, Slot Mutex, and Edge SSOT logger."""

    def __init__(self) -> None:
        super().__init__("bearing_orchestrator")
        self.declare_parameter("config_path", "")
        self.declare_parameter("mode", "")
        self.declare_parameter("auto_start", False)
        self.declare_parameter("mock_step_delay_ms", 0)
        self.declare_parameter("sim_workcell_mock", False)
        self.declare_parameter("sim_nav_bypass", False)

        cfg_param = self.get_parameter("config_path").get_parameter_value().string_value
        self._cfg = load_config(cfg_param or None)
        mode_override = self.get_parameter("mode").get_parameter_value().string_value
        mode = mode_override or self._cfg["system"]["mode"]
        mock_step_delay_ms = max(0, int(self.get_parameter("mock_step_delay_ms").get_parameter_value().integer_value))
        sim_workcell_mock = bool(self.get_parameter("sim_workcell_mock").get_parameter_value().bool_value)
        sim_nav_bypass = bool(self.get_parameter("sim_nav_bypass").get_parameter_value().bool_value)
        if mode == "real" and (sim_workcell_mock or sim_nav_bypass):
            raise ValueError("sim_workcell_mock and sim_nav_bypass are forbidden in mode='real'")

        self._cb_group = ReentrantCallbackGroup()

        state_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._state_pub = self.create_publisher(String, "/cell/state", state_qos)
        self._estop_pub = self.create_publisher(Bool, "/cell/emergency_stop", state_qos)

        sys_cfg = self._cfg["system"]
        run_id = f"{time.strftime('%Y%m%d')}_{mode}_01"
        work_order = WorkOrder(
            run_id=run_id,
            target_part_type="608ZZ",
            tray_capacity=int(sys_cfg.get("tray_capacity", 6)),
            exp_tag=str(sys_cfg.get("exp_tag", "dev_test")),
            jig_ver=str(sys_cfg.get("jig_ver", "v0_raw")),
        )

        self._edge_logger = EdgeLogger(
            log_dir=str(sys_cfg.get("log_dir", "logs/dev")),
            run_id=work_order.run_id,
            exp_tag=work_order.exp_tag,
            jig_ver=work_order.jig_ver,
            mode=mode,
        )
        self._slots = SlotManager(tray_capacity=work_order.tray_capacity)
        self._corridor = CorridorMutex()

        conveyor: ConveyorClientBase
        workcell: WorkcellAdapterBase
        if mode == "mock" or (mode == "sim" and sim_workcell_mock):
            conveyor = MockConveyorClient(step_delay_ms=max(20, mock_step_delay_ms or 80))
            workcell = MockWorkcellAdapter(step_delay_ms=mock_step_delay_ms or 120)
        else:
            net = self._cfg["network"]
            tmo = self._cfg["timeouts_ms"]
            conveyor = ModbusTcpConveyorClient(
                host=str(net["conveyor_modbus_host"]),
                port=int(net["conveyor_modbus_port"]),
                unit_id=int(net.get("conveyor_modbus_unit_id", 1)),
                io_timeout_ms=int(tmo.get("modbus_io", 1000)),
                step_timeout_ms=int(tmo.get("conveyor_step", 5000)),
            )
            workcell = Ros2WorkcellAdapter(self, self._cb_group)

        self._orchestrator = CycleOrchestrator(
            config=self._cfg,
            logger=self._edge_logger,
            slot_manager=self._slots,
            corridor_mutex=self._corridor,
            conveyor=conveyor,
            workcell=workcell,
            work_order=work_order,
            on_state_change=self._publish_state,
            on_global_estop=self._publish_estop,
        )

        wps_cfg = self._cfg.get("amr_waypoints", {})
        tmo_cfg = self._cfg.get("timeouts_ms", {})
        self._batches_done = 0
        self._batch_gateway = Ros2BatchGateway(
            self,
            self._cb_group,
            self._cfg,
            mode,
            sim_nav_bypass=(mode == "sim" and sim_nav_bypass),
        )
        self._batch_fsm = BatchTransferFSM(
            slot_manager=self._slots,
            corridor_mutex=self._corridor,
            logger=self._edge_logger,
            gateway=self._batch_gateway,
            target_part_type=work_order.target_part_type,
            dropoff_mode=str(wps_cfg.get("dropoff_mode", "timer")),
            dropoff_dwell_ms=int(wps_cfg.get("dropoff_dwell_ms", 5000)) if mode != "mock" else max(200, mock_step_delay_ms * 2),
            corridor_timeout_s=float(tmo_cfg.get("handover_action", 20000)) / 1000.0,
        )

        self.create_service(
            SetWorkOrder,
            "/mes/set_work_order",
            self._handle_set_work_order,
            callback_group=self._cb_group,
        )
        self.create_service(
            OperatorCmd,
            "/cell/operator_cmd",
            self._handle_operator_cmd,
            callback_group=self._cb_group,
        )

        # 1 Hz state snapshot heartbeat
        self.create_timer(1.0, self._on_heartbeat_timer, callback_group=self._cb_group)

        self._stop_event = threading.Event()
        self._cycle_exec_lock = threading.Lock()
        self._batch_exec_lock = threading.Lock()
        self._batch_cmd_lock = threading.Lock()
        self._pending_return_slot: Optional[str] = None
        if self.get_parameter("auto_start").get_parameter_value().bool_value:
            self._orchestrator.handle_operator_cmd("START")

        self._worker = threading.Thread(target=self._cycle_loop, daemon=True)
        self._worker.start()
        self._batch_worker = threading.Thread(target=self._batch_loop, daemon=True)
        self._batch_worker.start()
        self.get_logger().info(f"bearing_orchestrator ready (mode={mode}, run_id={run_id})")

    def _merge_snapshot(self, snapshot: dict) -> dict:
        _ensure_runtime_locks(self)
        merged = dict(snapshot)
        merged["amr_state"] = self._batch_fsm.state.value
        batch_busy = self._batch_exec_lock.locked()
        with self._batch_cmd_lock:
            pending_return = self._pending_return_slot
        merged["batch_active"] = bool(batch_busy or pending_return is not None)
        if batch_busy or pending_return is not None:
            merged["interrupted_slots"] = []
        else:
            in_transit = _get_slot_manager(self).in_transit_slots()
            merged["interrupted_slots"] = [
                {"slot": name, "fsm": st.value}
                for name, st in in_transit.items()
            ]
        counters = dict(merged.get("counters", {}))
        counters["batches_done"] = self._batches_done
        merged["counters"] = counters
        merged["amr_dock"] = {
            "dock_pos_err_mm": self._batch_fsm.last_dock_pos_err_mm if self._batches_done > 0 else None,
            "dock_yaw_err_deg": self._batch_fsm.last_dock_yaw_err_deg if self._batches_done > 0 else None,
            "retries_used": self._batch_gateway.last_retries_used,
        }
        return merged

    def _publish_state(self, snapshot: dict) -> None:
        msg = String()
        msg.data = json.dumps(self._merge_snapshot(snapshot), ensure_ascii=False)
        self._state_pub.publish(msg)

    def _publish_estop(self, active: bool) -> None:
        msg = Bool()
        msg.data = bool(active)
        self._estop_pub.publish(msg)

    def _on_heartbeat_timer(self) -> None:
        self._publish_state(self._orchestrator.state_snapshot())

    def _handle_set_work_order(self, request, response):
        order = WorkOrder(
            run_id=request.run_id,
            target_part_type=request.target_part_type,
            tray_capacity=int(request.tray_capacity),
            exp_tag=request.exp_tag,
            jig_ver=request.jig_ver,
        )
        accepted, message = self._orchestrator.apply_work_order(order)
        if accepted:
            self._batch_fsm.target_part_type = order.target_part_type
        response.accepted = accepted
        response.message = message
        return response

    def _handle_operator_cmd(self, request, response):
        _ensure_runtime_locks(self)
        cmd = (request.command or "").upper().strip()
        target = (request.target_fsm or "ALL").upper().strip()
        note = request.operator_note or ""

        if cmd == "RESET_SLOT":
            accepted, message = OrchestratorNode._handle_reset_slot_cmd(self, target, note)
        elif cmd == "RESUME_RETURN":
            accepted, message = OrchestratorNode._handle_resume_return_cmd(self, target, note)
        else:
            if cmd == "ESTOP":
                with self._batch_cmd_lock:
                    self._pending_return_slot = None
                self._batch_fsm.abort(note or "OPERATOR_ESTOP")
            elif cmd in ("CLEAR_ESTOP", "START"):
                self._batch_fsm.reset_abort()

            accepted, message = self._orchestrator.handle_operator_cmd(
                command=request.command,
                target_fsm=request.target_fsm or "ALL",
                operator_note=note,
            )
            if (
                cmd == "CONFIRM_RECOVERY"
                and not self._orchestrator.estop_latched
                and self._batch_fsm.confirm_recovery(note)
            ):
                accepted = True
                message = f"{message}; batch recovery confirmed"
            elif cmd == "CONFIRM_UNLOAD":
                self._batch_fsm.confirm_unload(note)

        response.accepted = accepted
        response.current_cell_state = self._orchestrator.cell_state
        response.current_amr_state = self._batch_fsm.state.value
        response.message = message
        return response

    def _handle_reset_slot_cmd(self, target: str, note: str) -> tuple[bool, str]:
        _ensure_runtime_locks(self)
        slots = _get_slot_manager(self)
        if target not in CORRIDOR_SLOTS:
            return False, "RESET_SLOT requires target_fsm='SLOT_A' or 'SLOT_B'"
        if self._orchestrator.estop_latched:
            return False, "Clear E-Stop first via CLEAR_ESTOP"

        cur_state = slots.get_slot_state(target)
        if cur_state in IN_TRANSIT_SLOT_STATES:
            if not self._batch_exec_lock.acquire(timeout=0.5):
                return False, "Batch transfer is actively executing; wait or stop before RESET_SLOT"
            try:
                cur_state = slots.get_slot_state(target)
                with self._batch_cmd_lock:
                    if self._pending_return_slot == target:
                        self._pending_return_slot = None
                prev_state = slots.operator_reset_slot(target)
                self._batch_fsm.reset_to_wait_tray(note or f"Manual reset {target}")
            finally:
                self._batch_exec_lock.release()
        else:
            if self._orchestrator.running and not self._orchestrator.paused:
                return False, "Pause or stop cell before resetting LOADING/FULL_WAIT slot"
            if not self._cycle_exec_lock.acquire(timeout=0.5):
                return False, "Cell cycle is actively executing; wait before RESET_SLOT"
            batch_locked = False
            try:
                if cur_state == SlotState.FULL_WAIT:
                    batch_locked = self._batch_exec_lock.acquire(timeout=0.5)
                    if not batch_locked:
                        return False, "Batch transfer is claiming FULL_WAIT slot"
                prev_state = slots.operator_reset_slot(target)
            finally:
                if batch_locked:
                    self._batch_exec_lock.release()
                self._cycle_exec_lock.release()

        self._orchestrator.log_operator_slot_event("SLOT_MANUAL_RESET", target, prev_state.value, note)
        return True, f"{target} manually reset ({prev_state.value} -> READY_EMPTY)"

    def _handle_resume_return_cmd(self, target: str, note: str) -> tuple[bool, str]:
        _ensure_runtime_locks(self)
        slots = _get_slot_manager(self)
        if self._orchestrator.estop_latched:
            return False, "Clear E-Stop first via CLEAR_ESTOP"
        if not self._orchestrator.running or self._orchestrator.batch_paused:
            return False, "Start cell (START) before RESUME_RETURN, or use RESET_SLOT after manual tray removal"

        in_transit = slots.in_transit_slots()
        if any(st in (SlotState.HANDOVER_LOCKED, SlotState.RETURNING_LOCKED) for st in in_transit.values()):
            return False, "Dobot handover was interrupted; clear tray manually and use RESET_SLOT"

        req_slot = target if target in CORRIDOR_SLOTS else None
        on_amr_slot = slots.find_on_amr_slot(req_slot)
        if on_amr_slot is None:
            return False, "No ON_AMR slot awaiting TB3 return"
        if self._batch_exec_lock.locked():
            return False, "Batch transfer is already active"

        self._batch_fsm.reset_abort()
        with self._batch_cmd_lock:
            self._pending_return_slot = on_amr_slot
        self._orchestrator.log_operator_slot_event(
            "SLOT_RETURN_RESUME_REQUESTED",
            on_amr_slot,
            SlotState.ON_AMR.value,
            note,
        )
        return True, f"Scheduled TB3 return recovery for {on_amr_slot}"

    def _cycle_loop(self) -> None:
        _ensure_runtime_locks(self)
        while rclpy.ok() and not self._stop_event.is_set():
            if self._orchestrator.running and not self._orchestrator.paused:
                with self._cycle_exec_lock:
                    outcome = self._orchestrator.run_one_cycle()
                if outcome.startswith("WAIT_AVAILABLE_SLOT") or outcome.startswith("BLOCKED"):
                    time.sleep(0.2)
            else:
                time.sleep(0.1)

    def _batch_loop(self) -> None:
        _ensure_runtime_locks(self)
        while rclpy.ok() and not self._stop_event.is_set():
            if (
                self._orchestrator.running
                and not self._orchestrator.estop_latched
                and not self._orchestrator.batch_paused
            ):
                with self._batch_exec_lock:
                    with self._batch_cmd_lock:
                        pending_slot = self._pending_return_slot
                        self._pending_return_slot = None
                    if pending_slot is not None:
                        completed = self._batch_fsm.resume_on_amr_return(pending_slot)
                    else:
                        completed = self._batch_fsm.run_single_batch()
                if completed:
                    self._batches_done += 1
                    self._publish_state(self._orchestrator.state_snapshot())
                elif pending_slot is None:
                    time.sleep(0.2)
            else:
                time.sleep(0.1)

    def destroy_node(self) -> bool:
        self._stop_event.set()
        self._batch_fsm.abort("NODE_SHUTDOWN")
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OrchestratorNode()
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
