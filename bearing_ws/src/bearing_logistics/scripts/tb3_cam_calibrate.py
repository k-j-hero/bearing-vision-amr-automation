#!/usr/bin/env python3
"""TB3 Front-Camera Checkerboard Intrinsic Calibration CLI (F-B15a).

Supports calibrating from a directory of PNG/JPG images (--image-dir) or live ROS 2 topic
(--image-topic) and writing ROS camera_calibration YAML (< 0.5 px reprojection target).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from bearing_logistics_py.aruco_pose_core import save_camera_calibration_yaml  # noqa: E402


def calibrate_from_images(
    images: Sequence[np.ndarray],
    cols: int = 8,
    rows: int = 6,
    square_size_m: float = 0.025,
) -> Tuple[float, np.ndarray, np.ndarray, Tuple[int, int], int]:
    """Run OpenCV checkerboard calibration on a sequence of BGR images."""
    if not images:
        raise ValueError("No calibration images provided")

    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square_size_m)
    obj_points: List[np.ndarray] = []
    img_points: List[np.ndarray] = []
    img_size: Optional[Tuple[int, int]] = None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    for bgr in images:
        if bgr is None or bgr.size == 0:
            continue
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
        h, w = gray.shape[:2]
        if img_size is None:
            img_size = (w, h)
        elif img_size != (w, h):
            raise ValueError(f"Mismatched image dimensions {(w, h)} vs {img_size}")

        found, corners = cv2.findChessboardCorners(gray, (cols, rows), None)
        if not found:
            continue
        refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        obj_points.append(objp)
        img_points.append(refined)

    if img_size is None or len(obj_points) < 3:
        raise RuntimeError(
            f"Need at least 3 valid checkerboard views ({cols}x{rows}); detected {len(obj_points)}"
        )

    rms, K, D, _rvecs, _tvecs = cv2.calibrateCamera(obj_points, img_points, img_size, None, None)
    return float(rms), K, D, img_size, len(obj_points)


def _capture_ros_images(image_topic: str, target_samples: int, timeout_s: float) -> List[np.ndarray]:
    import time

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image

    frames: List[np.ndarray] = []
    rclpy.init()
    node = Node("tb3_cam_calibrate")
    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    last_capture = [0.0]

    def _on_msg(bgr: Optional[np.ndarray]) -> None:
        if bgr is None or len(frames) >= target_samples:
            return
        now = time.monotonic()
        if (now - last_capture[0]) >= 0.6:
            frames.append(bgr)
            last_capture[0] = now
            node.get_logger().info(f"Captured frame {len(frames)}/{target_samples}")

    if image_topic.endswith("/compressed"):
        def _cb_c(msg: CompressedImage) -> None:
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            _on_msg(cv2.imdecode(buf, cv2.IMREAD_COLOR))
        node.create_subscription(CompressedImage, image_topic, _cb_c, qos)
    else:
        def _cb_r(msg: Image) -> None:
            enc = (msg.encoding or "rgb8").lower()
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if enc in ("rgb8", "bgr8"):
                img = arr.reshape((msg.height, msg.width, 3))
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img
                _on_msg(bgr)
        node.create_subscription(Image, image_topic, _cb_r, qos)

    deadline = time.monotonic() + timeout_s
    try:
        while rclpy.ok() and len(frames) < target_samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return frames


def run_cli(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="TB3 Front-Camera Checkerboard Calibrator (F-B15a)")
    parser.add_argument("--image-dir", default="", help="Calibrate from existing folder of PNG/JPG images")
    parser.add_argument("--image-topic", default="/image_raw/compressed", help="Live ROS 2 image topic")
    parser.add_argument("--samples", type=int, default=15)
    parser.add_argument("--timeout-s", type=float, default=30.0)
    parser.add_argument("--cols", type=int, default=8, help="Inner checkerboard corners horizontally")
    parser.add_argument("--rows", type=int, default=6, help="Inner checkerboard corners vertically")
    parser.add_argument("--square-size-m", type=float, default=0.025)
    parser.add_argument(
        "--output-yaml",
        default=str(_PKG_ROOT / "config" / "tb3_front_camera_calib.yaml"),
    )
    args = parser.parse_args(argv)

    images: List[np.ndarray] = []
    if args.image_dir:
        folder = Path(args.image_dir).expanduser().resolve()
        for ext in ("*.png", "*.jpg", "*.jpeg", "*.bmp"):
            for img_path in sorted(folder.glob(ext)):
                img = cv2.imread(str(img_path))
                if img is not None:
                    images.append(img)
    else:
        images = _capture_ros_images(args.image_topic, args.samples, args.timeout_s)

    rms, K, D, (w, h), used = calibrate_from_images(
        images,
        cols=args.cols,
        rows=args.rows,
        square_size_m=args.square_size_m,
    )
    out = save_camera_calibration_yaml(args.output_yaml, K, D, image_width=w, image_height=h)
    print(f"Calibrated {used} views ({w}x{h}) | reproj_rms={rms:.4f} px -> {out}")
    return 0


def main() -> None:
    raise SystemExit(run_cli())


if __name__ == "__main__":
    main()
