#!/usr/bin/env python3
"""ROS 2 Central Orchestrator Node (F-B01, F-B02, F-B05, F-B08a) on Master RPi (③)."""

from __future__ import annotations

import json
import threading
import time
from typing import Callable, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from bearing_interfaces.action import PickPlace
from bearing_interfaces.srv import InspectPart, SetWorkOrder
from bearing_logistics.srv import OperatorCmd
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
from bearing_logistics_py.slot_mutex import CorridorMutex, SlotManager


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


class OrchestratorNode(Node):
    """Master RPi ROS 2 node owning CYCLE FSM, Slot Mutex, and Edge SSOT logger."""

    def __init__(self) -> None:
        super().__init__("bearing_orchestrator")
        self.declare_parameter("config_path", "")
        self.declare_parameter("mode", "")
        self.declare_parameter("auto_start", False)

        cfg_param = self.get_parameter("config_path").get_parameter_value().string_value
        self._cfg = load_config(cfg_param or None)
        mode_override = self.get_parameter("mode").get_parameter_value().string_value
        mode = mode_override or self._cfg["system"]["mode"]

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
        if mode == "mock":
            conveyor = MockConveyorClient(step_delay_ms=20)
            workcell = MockWorkcellAdapter()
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
        if self.get_parameter("auto_start").get_parameter_value().bool_value:
            self._orchestrator.handle_operator_cmd("START")

        self._worker = threading.Thread(target=self._cycle_loop, daemon=True)
        self._worker.start()
        self.get_logger().info(f"bearing_orchestrator ready (mode={mode}, run_id={run_id})")

    def _publish_state(self, snapshot: dict) -> None:
        msg = String()
        msg.data = json.dumps(snapshot, ensure_ascii=False)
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
        response.accepted = accepted
        response.message = message
        return response

    def _handle_operator_cmd(self, request, response):
        accepted, message = self._orchestrator.handle_operator_cmd(
            command=request.command,
            target_fsm=request.target_fsm or "ALL",
            operator_note=request.operator_note or "",
        )
        response.accepted = accepted
        response.current_cell_state = self._orchestrator.cell_state
        response.current_amr_state = self._orchestrator.amr_state
        response.message = message
        return response

    def _cycle_loop(self) -> None:
        while rclpy.ok() and not self._stop_event.is_set():
            if self._orchestrator.running and not self._orchestrator.paused:
                outcome = self._orchestrator.run_one_cycle()
                if outcome.startswith("WAIT_AVAILABLE_SLOT") or outcome.startswith("BLOCKED"):
                    time.sleep(0.2)
            else:
                time.sleep(0.1)

    def destroy_node(self) -> bool:
        self._stop_event.set()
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
