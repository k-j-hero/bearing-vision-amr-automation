#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Isolated real D435i /cell/inspect ROS 2 Service node (Jetson <-> RPi5 135 over USB-C).

Contract (bearing_interfaces/srv/InspectPart):
  Request : bool trigger
  Response: part_type, verdict, glare_pixel_ratio, pick_x_m, pick_y_m, pick_z_m, step_ms, fail_code

Does NOT modify Part A bearing_workcell/ or ~/part-a-20261212/.
Uses verified locked exposure (camera_config.json) and parallax-calibrated (u_top_ref=982, v_top_ref=328.5).
"""

from __future__ import annotations

import json
import os
import time

import cv2
import numpy as np
import rclpy
from bearing_interfaces.srv import InspectPart
from rclpy.node import Node

HERE = os.path.dirname(os.path.abspath(__file__))
CAM_CFG_PATH = os.path.join(HERE, "camera_config.json")
BELT_CALIB_PATH = os.path.join(HERE, "belt_calib.json")

# Verified SO-101 base_link CONV_PICK anchor (m) from so101_12pockets_ik.json
CONV_PICK_BASE_M = (0.0298, 0.1953, 0.0513)
BELT_POLY = np.array([[180, 225], [1065, 215], [1200, 535], [80, 540]], dtype=np.int32)
GLARE_FAIL_THRESHOLD = 0.25


class D435iInspectService(Node):
    def __init__(self) -> None:
        super().__init__("d435i_inspect_service")
        self.cam_cfg = json.load(open(CAM_CFG_PATH, encoding="utf-8"))["d435i_rgb"]
        bc = json.load(open(BELT_CALIB_PATH, encoding="utf-8"))
        self.u_pick = float(bc.get("u_pick_target", 982.0))
        self.v_pick = float(bc.get("v_pick_target", 328.5))
        self.mm_per_px = 0.230
        self.glare_thresh = GLARE_FAIL_THRESHOLD

        # Precompute static belt ROI mask
        self._mask = np.zeros((int(self.cam_cfg["height"]), int(self.cam_cfg["width"])), dtype=np.uint8)
        cv2.fillPoly(self._mask, [BELT_POLY], 255)
        self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

        self.srv = self.create_service(InspectPart, "/cell/inspect", self._on_inspect)
        self.get_logger().info(
            f"/cell/inspect READY (u_pick={self.u_pick}, v_pick={self.v_pick}, "
            f"exp={self.cam_cfg.get('exposure')}, gain={self.cam_cfg.get('gain')})"
        )

    def _capture_frame(self) -> np.ndarray | None:
        c = self.cam_cfg
        dev = os.path.realpath(c["device_path"])
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            return None
        try:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(c["width"]))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(c["height"]))
            cap.set(cv2.CAP_PROP_FPS, int(c["fps"]))
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, int(c.get("auto_exposure", 1)))
            if "exposure" in c:
                cap.set(cv2.CAP_PROP_EXPOSURE, int(c["exposure"]))
            if "gain" in c:
                cap.set(cv2.CAP_PROP_GAIN, int(c["gain"]))
            if "auto_wb" in c:
                cap.set(cv2.CAP_PROP_AUTO_WB, int(c["auto_wb"]))
            if c.get("auto_wb") == 0 and "wb_temperature" in c:
                cap.set(cv2.CAP_PROP_WB_TEMPERATURE, int(c["wb_temperature"]))
            # Flush stale buffers
            for _ in range(8):
                cap.read()
            ok, img = cap.read()
            return img if ok else None
        finally:
            cap.release()

    def _detect_bearing(self, img: np.ndarray) -> dict | None:
        h, w = img.shape[:2]
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        _, bw = cv2.threshold(blur, 75, 255, cv2.THRESH_BINARY)
        bw = cv2.bitwise_and(bw, self._mask)
        bw = cv2.morphologyEx(bw, cv2.MORPH_OPEN, self._kernel)
        bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, self._kernel)
        cnts, hier = cv2.findContours(bw, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        if hier is not None:
            for i, cnt in enumerate(cnts):
                area = cv2.contourArea(cnt)
                if not (1500 <= area <= 25000) or hier[0][i][3] != -1:
                    continue
                perim = cv2.arcLength(cnt, True)
                circ = 4.0 * np.pi * area / (perim * perim + 1e-6)
                if circ < 0.65:
                    continue
                (cx, cy), r_out = cv2.minEnclosingCircle(cnt)
                hole = hier[0][i][2]
                ux, uy = cx, cy
                if hole != -1 and cv2.contourArea(cnts[hole]) > 150:
                    (ux, uy), _ = cv2.minEnclosingCircle(cnts[hole])
                rm = np.zeros((h, w), dtype=np.uint8)
                cv2.drawContours(rm, [cnt], -1, 255, -1)
                glare = float((gray[rm > 0] >= 250).mean())
                cand = (float(ux), {"u": float(ux), "v": float(uy), "r_out": float(r_out), "glare": glare})
                if best is None or cand[0] > best[0]:
                    best = cand
        return best[1] if best else None

    def _on_inspect(self, req: InspectPart.Request, res: InspectPart.Response) -> InspectPart.Response:
        t0 = time.monotonic()
        if not req.trigger:
            res.part_type = "UNKNOWN"
            res.verdict = "NG"
            res.glare_pixel_ratio = 0.0
            res.fail_code = "NONE"
            res.step_ms = int((time.monotonic() - t0) * 1000)
            return res

        img = self._capture_frame()
        if img is None:
            res.part_type = "UNKNOWN"
            res.verdict = "NG"
            res.glare_pixel_ratio = 0.0
            res.fail_code = "COM_TIMEOUT"
            res.step_ms = int((time.monotonic() - t0) * 1000)
            self.get_logger().warning("D435i capture failed -> COM_TIMEOUT")
            return res

        det = self._detect_bearing(img)
        if det is None:
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            sat = float((gray[self._mask > 0] >= 250).mean())
            res.part_type = "UNKNOWN"
            res.verdict = "NG"
            res.glare_pixel_ratio = round(sat, 5)
            res.fail_code = "VIS_GLARE_FAIL" if sat >= self.glare_thresh else "CAL_MARKER_MISS"
            res.step_ms = int((time.monotonic() - t0) * 1000)
            self.get_logger().info(f"No bearing detected (sat={sat:.4f}, fail_code={res.fail_code}, {res.step_ms}ms)")
            return res

        dx_m = -(det["v"] - self.v_pick) * self.mm_per_px / 1000.0
        dy_m = -(det["u"] - self.u_pick) * self.mm_per_px / 1000.0
        dx_m = float(np.clip(dx_m, -0.018, 0.018))
        dy_m = float(np.clip(dy_m, -0.018, 0.018))

        res.part_type = "608ZZ"
        res.glare_pixel_ratio = float(round(det["glare"], 5))
        if det["glare"] >= self.glare_thresh:
            res.verdict = "NG"
            res.fail_code = "VIS_GLARE_FAIL"
        else:
            res.verdict = "OK"
            res.fail_code = "NONE"
        res.pick_x_m = float(CONV_PICK_BASE_M[0] + dx_m)
        res.pick_y_m = float(CONV_PICK_BASE_M[1] + dy_m)
        res.pick_z_m = float(CONV_PICK_BASE_M[2])
        res.step_ms = int((time.monotonic() - t0) * 1000)
        self.get_logger().info(
            f"INSPECT {res.part_type}/{res.verdict} u={det['u']:.1f} v={det['v']:.1f} "
            f"glare={res.glare_pixel_ratio:.4f} pick=({res.pick_x_m:.4f},{res.pick_y_m:.4f},{res.pick_z_m:.4f}) "
            f"({res.step_ms}ms)"
        )
        return res


def main() -> int:
    rclpy.init()
    node = D435iInspectService()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
