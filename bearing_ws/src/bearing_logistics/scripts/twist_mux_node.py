#!/usr/bin/env python3
"""ROS 2 twist_mux node (F-B15b) arbitrating /cell/emergency_stop > /cmd_vel_dock > /cmd_vel_nav -> /cmd_vel."""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from bearing_logistics_py.config_loader import load_config
from bearing_logistics_py.twist_mux_core import TwistMuxCore


class TwistMuxNode(Node):
    """Single publisher to /cmd_vel on Waffle Pi (⑤) with central safety clamping."""

    def __init__(self) -> None:
        super().__init__("tb3_twist_mux")
        self.declare_parameter("config_path", "")
        self.declare_parameter("publish_hz", 20.0)
        self.declare_parameter("source_timeout_s", 0.5)

        cfg_path = self.get_parameter("config_path").get_parameter_value().string_value
        cfg = load_config(cfg_path or None)
        limits = cfg.get("safety_limits", {})

        self._core = TwistMuxCore(
            max_linear_vel=float(limits.get("tb3_max_linear_vel", 0.15)),
            max_angular_vel=float(limits.get("tb3_max_angular_vel", 0.50)),
            source_timeout_s=float(
                self.get_parameter("source_timeout_s").get_parameter_value().double_value
            ),
        )

        estop_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Bool, "/cell/emergency_stop", self._on_estop, estop_qos)
        self.create_subscription(Twist, "/cmd_vel_dock", self._on_dock, 10)
        self.create_subscription(Twist, "/cmd_vel_nav", self._on_nav, 10)
        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        hz = max(5.0, float(self.get_parameter("publish_hz").get_parameter_value().double_value))
        self.create_timer(1.0 / hz, self._on_tick)
        self.get_logger().info(
            f"tb3_twist_mux active (max_lin={limits.get('tb3_max_linear_vel', 0.15)} m/s, "
            f"max_ang={limits.get('tb3_max_angular_vel', 0.50)} rad/s, hz={hz})"
        )

    def _on_estop(self, msg: Bool) -> None:
        self._core.set_estop(bool(msg.data))

    def _on_dock(self, msg: Twist) -> None:
        self._core.update_dock_cmd(msg.linear.x, msg.angular.z)

    def _on_nav(self, msg: Twist) -> None:
        self._core.update_nav_cmd(msg.linear.x, msg.angular.z)

    def _on_tick(self) -> None:
        cmd, _ = self._core.compute_output()
        out = Twist()
        out.linear.x = cmd.linear_x
        out.angular.z = cmd.angular_z
        self._cmd_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TwistMuxNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Always publish zero velocity on shutdown when context is still valid
        if rclpy.ok():
            node._cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
