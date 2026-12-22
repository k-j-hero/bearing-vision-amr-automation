#!/usr/bin/env python3
"""ROS 2 Front-Camera ArUco Docking Marker Detector Node (F-B17)."""

from __future__ import annotations

import math
import threading
from typing import Optional

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from bearing_logistics_py.aruco_pose_core import (
    estimate_marker_pose,
    load_camera_calibration_yaml,
)


class ArucoDockDetectorNode(Node):
    """Subscribes to front camera (raw Image or CompressedImage) + camera_info and publishes /amr/marker_pose."""

    def __init__(self) -> None:
        super().__init__("tb3_aruco_dock_detector")
        self.declare_parameter("image_topic", "/tb3/front_camera/image_raw/compressed")
        self.declare_parameter("camera_info_topic", "/tb3/front_camera/camera_info")
        self.declare_parameter("calibration_yaml", "")
        self.declare_parameter("marker_id", 10)
        self.declare_parameter("marker_size_m", 0.06)
        self.declare_parameter("target_dx_m", 0.30)
        self.declare_parameter("pnp_mode", "iterative")

        image_topic = self.get_parameter("image_topic").get_parameter_value().string_value
        info_topic = self.get_parameter("camera_info_topic").get_parameter_value().string_value
        calib_yaml = self.get_parameter("calibration_yaml").get_parameter_value().string_value
        self._marker_id = int(self.get_parameter("marker_id").get_parameter_value().integer_value)
        self._marker_size_m = float(self.get_parameter("marker_size_m").get_parameter_value().double_value)
        self._target_dx_m = float(self.get_parameter("target_dx_m").get_parameter_value().double_value)
        self._pnp_mode = self.get_parameter("pnp_mode").get_parameter_value().string_value or "iterative"

        self._calib_lock = threading.Lock()
        self._K: Optional[np.ndarray] = None
        self._D: Optional[np.ndarray] = None
        if calib_yaml:
            try:
                self._K, self._D = load_camera_calibration_yaml(calib_yaml)
                self.get_logger().info(f"Loaded fallback camera calibration YAML: {calib_yaml}")
            except Exception as exc:
                self.get_logger().warn(f"Failed loading calibration_yaml '{calib_yaml}': {exc}")

        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, info_topic, self._on_camera_info, sensor_qos)
        if image_topic.endswith("/compressed"):
            self.create_subscription(CompressedImage, image_topic, self._on_compressed_image, sensor_qos)
        else:
            self.create_subscription(Image, image_topic, self._on_raw_image, sensor_qos)
        self._pose_pub = self.create_publisher(PoseStamped, "/amr/marker_pose", 10)

        self.get_logger().info(
            f"tb3_aruco_dock_detector ready (image={image_topic}, id={self._marker_id}, "
            f"size={self._marker_size_m}m, target_dx={self._target_dx_m}m)"
        )

    def _on_camera_info(self, msg: CameraInfo) -> None:
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if float(K[0, 0]) <= 0.0 or float(K[1, 1]) <= 0.0:
            # Ignore uncalibrated CameraInfo so valid calibration_yaml is preserved
            return
        D = np.array(msg.d, dtype=np.float64).reshape(-1, 1) if msg.d else np.zeros((5, 1), dtype=np.float64)
        with self._calib_lock:
            self._K = K
            self._D = D

    def _on_compressed_image(self, msg: CompressedImage) -> None:
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if bgr is not None:
            self._process_bgr(bgr, msg.header.stamp)

    def _on_raw_image(self, msg: Image) -> None:
        enc = (msg.encoding or "rgb8").lower()
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if enc in ("rgb8", "bgr8"):
            img = arr.reshape((msg.height, msg.width, 3))
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img
        elif enc == "mono8":
            bgr = arr.reshape((msg.height, msg.width))
        elif enc in ("nv21", "nv12"):
            # camera_ros on real TB3 Waffle Pi publishes 640x480 nv21/nv12
            yuv = arr.reshape((msg.height * 3 // 2, msg.width))
            code = cv2.COLOR_YUV2BGR_NV21 if enc == "nv21" else cv2.COLOR_YUV2BGR_NV12
            bgr = cv2.cvtColor(yuv, code)
        else:
            return
        self._process_bgr(bgr, msg.header.stamp)

    def _process_bgr(self, bgr: np.ndarray, stamp) -> None:
        with self._calib_lock:
            K = self._K
            D = self._D
        if K is None or D is None:
            return

        est = estimate_marker_pose(
            bgr_image=bgr,
            camera_matrix=K,
            dist_coeffs=D,
            marker_id=self._marker_id,
            marker_size_m=self._marker_size_m,
            target_dx_m=self._target_dx_m,
            pnp_mode=self._pnp_mode,
        )
        if est is None:
            return

        out = PoseStamped()
        out.header.stamp = stamp
        out.header.frame_id = "base_link"
        out.pose.position.x = float(est.dx_m)
        out.pose.position.y = float(est.dy_m)
        out.pose.position.z = 0.0
        yaw_rad = math.radians(est.dyaw_deg)
        out.pose.orientation.z = math.sin(yaw_rad * 0.5)
        out.pose.orientation.w = math.cos(yaw_rad * 0.5)
        self._pose_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArucoDockDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
