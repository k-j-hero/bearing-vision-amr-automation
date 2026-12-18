#!/usr/bin/env python3
"""ROS 2 OT HTTP <-> ROS 2 Bridge Node (F-B07a mes_workorder_bridge + F-B07b telemetry_bridge)."""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path
from typing import Any, Dict

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from bearing_interfaces.srv import SetWorkOrder
from bearing_logistics.srv import OperatorCmd
from bearing_logistics_py.config_loader import load_config
from bearing_logistics_py.mes_bridge import (
    ActiveOrderPoller,
    MesBridgeServer,
    TelemetryPusher,
    compute_shipper_backlog_bytes,
    env_ot_token,
    is_clock_valid,
    parse_host_port,
)


class MesBridgeNode(Node):
    """Exposes :8081 HTTP bridge (BRG-01~03) and forwards /cell/state to FastAPI SSE (API-08)."""

    def __init__(self) -> None:
        super().__init__("mes_bridge")
        self.declare_parameter("config_path", "")
        self.declare_parameter("bind_host", "0.0.0.0")
        self.declare_parameter("bind_port", 0)
        self.declare_parameter("mes_api_url", "")
        self.declare_parameter("ot_token", "")

        cfg_param = self.get_parameter("config_path").get_parameter_value().string_value
        cfg = load_config(cfg_param or None)
        net = cfg.get("network", {})
        sys_cfg = cfg.get("system", {})
        tmo = cfg.get("timeouts_ms", {})

        _, default_port = parse_host_port(str(net.get("rpi_bridge_url", "http://127.0.0.1:8081")))
        bind_host = self.get_parameter("bind_host").get_parameter_value().string_value or "0.0.0.0"
        bind_port_param = int(self.get_parameter("bind_port").get_parameter_value().integer_value)
        bind_port = bind_port_param if bind_port_param > 0 else default_port

        mes_url = (
            self.get_parameter("mes_api_url").get_parameter_value().string_value
            or str(net.get("mes_api_url", "http://127.0.0.1:8000"))
        )
        token = env_ot_token(self.get_parameter("ot_token").get_parameter_value().string_value)

        self._log_root = Path(str(sys_cfg.get("log_dir", "logs/dev")))
        self._cursor_path = self._log_root / ".shipper_cursor.json"
        self._wo_timeout_s = float(tmo.get("work_order_service", 2000)) / 1000.0
        self._op_timeout_s = float(tmo.get("operator_cmd_service", 2000)) / 1000.0

        self._cb_group = ReentrantCallbackGroup()
        self._wo_cli = self.create_client(SetWorkOrder, "/mes/set_work_order", callback_group=self._cb_group)
        self._op_cli = self.create_client(OperatorCmd, "/cell/operator_cmd", callback_group=self._cb_group)

        self._state_lock = threading.Lock()
        self._latest_cell_state = "UNKNOWN"
        self._last_state_ts = 0.0

        self._pusher = TelemetryPusher(mes_api_url=mes_url, ot_token=token, timeout_s=1.0)
        state_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, "/cell/state", self._on_cell_state, state_qos, callback_group=self._cb_group)

        self._server = MesBridgeServer(
            host=bind_host,
            port=bind_port,
            on_work_order=self._relay_work_order,
            on_command=self._relay_command,
            on_health=self._build_health,
            ot_token=token,
        )
        self._server.start()
        self._order_poller = ActiveOrderPoller(
            mes_api_url=mes_url,
            on_work_order=self._relay_work_order,
            ot_token=token,
            interval_s=5.0,
        )
        self._order_poller.start()
        self.get_logger().info(
            f"mes_bridge ready: HTTP {bind_host}:{self._server.port} -> ROS2, telemetry -> {mes_url}"
        )

    def _on_cell_state(self, msg: String) -> None:
        try:
            snap = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(snap, dict):
            return
        with self._state_lock:
            self._latest_cell_state = str(snap.get("cell_state", "UNKNOWN"))
            self._last_state_ts = time.monotonic()
        self._pusher.submit(snap)

    @staticmethod
    def _call_service(client, request, timeout_s: float, label: str):
        if not client.wait_for_service(timeout_sec=min(timeout_s, 1.5)):
            raise TimeoutError(f"{label} service unavailable")
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout=timeout_s):
            raise TimeoutError(f"{label} timed out after {int(timeout_s * 1000)}ms")
        return future.result()

    def _relay_work_order(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        req = SetWorkOrder.Request()
        req.target_part_type = str(payload["target_part_type"])
        req.tray_capacity = int(payload["tray_capacity"])
        req.exp_tag = str(payload["exp_tag"])
        req.jig_ver = str(payload["jig_ver"])
        req.run_id = str(payload["run_id"])
        res = self._call_service(self._wo_cli, req, self._wo_timeout_s, "/mes/set_work_order")
        if res.accepted:
            self._order_poller.mark_applied(req.run_id)
        return {"accepted": bool(res.accepted), "message": str(res.message)}

    def _relay_command(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        req = OperatorCmd.Request()
        req.command = str(payload["command"])
        req.target_fsm = str(payload.get("target_fsm", "ALL"))
        req.operator_note = str(payload.get("operator_note", ""))
        res = self._call_service(self._op_cli, req, self._op_timeout_s, "/cell/operator_cmd")
        return {
            "accepted": bool(res.accepted),
            "current_cell_state": str(res.current_cell_state),
            "current_amr_state": str(res.current_amr_state),
            "message": str(res.message),
        }

    def _build_health(self) -> Dict[str, Any]:
        with self._state_lock:
            cell_state = self._latest_cell_state
            last_ts = self._last_state_ts
        master_alive = self._op_cli.service_is_ready() or (last_ts > 0.0 and (time.monotonic() - last_ts) < 5.0)
        return {
            "ros_master_alive": bool(master_alive),
            "clock_valid": is_clock_valid(),
            "shipper_backlog_bytes": compute_shipper_backlog_bytes(self._log_root, self._cursor_path),
            "cell_state": cell_state,
        }

    def destroy_node(self) -> bool:
        self._order_poller.stop()
        self._server.stop()
        self._pusher.stop()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MesBridgeNode()
    executor = MultiThreadedExecutor(num_threads=3)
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
