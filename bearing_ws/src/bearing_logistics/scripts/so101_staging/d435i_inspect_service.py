#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Isolated real D435i /cell/inspect ROS 2 Service node (Jetson <-> RPi5 135 over USB-C).

Contract (bearing_interfaces/srv/InspectPart):
  Request : bool trigger
  Response: part_type, verdict, glare_pixel_ratio, pick_x_m, pick_y_m, pick_z_m, step_ms, fail_code

Does NOT modify Part A bearing_workcell/ or ~/part-a-20261212/.
Uses verified locked exposure (camera_config.json), parallax-calibrated (u_top_ref=982, v_top_ref=328.5),
OpenCV perspective-compensated ellipse major-axis size classification (606ZZ/607ZZ/608ZZ, 607ZZ=OK),
and a persistent D435i V4L2 capture handle for low-latency inspection.
"""

from __future__ import annotations

import json
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from bearing_interfaces.srv import InspectPart
from rclpy.node import Node

from bearing_size_classifier import (
    BearingSizeClassifier,
    load_belt_scale_params,
    tight_crop_for_yolo,
)

# Optional non-blocking UDP JSON telemetry (single source of truth for Part A dashboard).
try:
    import sys as _sys
    _HERE_TMP = os.path.dirname(os.path.abspath(__file__))
    _PKG_ROOT = os.path.abspath(os.path.join(_HERE_TMP, "..", ".."))
    if _PKG_ROOT not in _sys.path:
        _sys.path.insert(0, _PKG_ROOT)
    from bearing_logistics_py.telemetry_udp import UdpTelemetryEmitter as _UdpTelemetryEmitter
except Exception:
    try:
        if _HERE_TMP not in _sys.path:
            _sys.path.insert(0, _HERE_TMP)
        from telemetry_udp import UdpTelemetryEmitter as _UdpTelemetryEmitter  # type: ignore
    except Exception:
        _UdpTelemetryEmitter = None  # type: ignore

HERE = os.path.dirname(os.path.abspath(__file__))
CAM_CFG_PATH = os.path.join(HERE, "camera_config.json")
BELT_CALIB_PATH = os.path.join(HERE, "belt_calib.json")
DEFAULT_DEFECT_MODEL = (
    os.path.join(HERE, "bearing_defect_v8s_v3_224.pt")
    if os.path.exists(os.path.join(HERE, "bearing_defect_v8s_v3_224.pt"))
    else os.path.join(HERE, "bearing_defect_v8s_v2_224.pt")
)

# Verified SO-101 base_link CONV_PICK anchor (m) from so101_12pockets_ik.json
CONV_PICK_BASE_M = (0.0298, 0.1953, 0.0513)
GLARE_FAIL_THRESHOLD = 0.25
DEFECT_THRESHOLD = float(os.environ.get("DEFECT_THR", "0.35"))
YOLO_VOTE_FRAMES = int(os.environ.get("YOLO_VOTE_FRAMES", "1"))
FRESH_GRABS = 2


class D435iInspectService(Node):
    def __init__(self) -> None:
        super().__init__("d435i_inspect_service")
        self.cam_cfg = json.load(open(CAM_CFG_PATH, encoding="utf-8"))["d435i_rgb"]
        bc = load_belt_scale_params(BELT_CALIB_PATH)
        self.u_pick = bc["u_pick_target"]
        self.v_pick = bc["v_pick_target"]
        self.glare_thresh = GLARE_FAIL_THRESHOLD
        self.defect_thresh = DEFECT_THRESHOLD
        self._telemetry = (
            _UdpTelemetryEmitter(os.environ.get("TELEMETRY_UDP_TARGET", ""))
            if _UdpTelemetryEmitter is not None
            else None
        )
        self._last_img_path = os.environ.get("LAST_INSPECT_IMG_PATH", os.path.join(HERE, "last_inspect.jpg"))

        self.classifier = BearingSizeClassifier(
            width=int(self.cam_cfg["width"]),
            height=int(self.cam_cfg["height"]),
            poly_a=bc["poly_a"],
            poly_b=bc["poly_b"],
            glare_thresh=self.glare_thresh,
        )

        # Stage 2: YOLOv8s-cls v3 (noise-robust GAIN=64) surface-defect classifier on Jetson GPU
        self._defect_model = None
        self._defect_idx = 0
        self._load_defect_model(os.environ.get("DEFECT_MODEL_PATH", DEFAULT_DEFECT_MODEL))

        self._cap_lock = threading.Lock()
        self._cap: cv2.VideoCapture | None = None
        self._open_camera(warmup=int(self.cam_cfg.get("warmup_frames", 8)))

        self.srv = self.create_service(InspectPart, "/cell/inspect", self._on_inspect)
        self.get_logger().info(
            f"/cell/inspect READY (u_pick={self.u_pick}, v_pick={self.v_pick}, "
            f"exp={self.cam_cfg.get('exposure')}, gain={self.cam_cfg.get('gain')}, "
            f"cam_open={self._cap is not None}, yolo_defect={self._defect_model is not None}, "
            f"def_thr={self.defect_thresh:.2f})"
        )

    def _load_defect_model(self, model_path: str) -> None:
        if not os.path.exists(model_path):
            self.get_logger().warning(f"Defect model not found at {model_path} -> Stage 1 (OpenCV) only")
            return
        try:
            import torch
            from ultralytics import YOLO

            m = YOLO(model_path)
            dev = 0 if torch.cuda.is_available() else "cpu"
            self._defect_device = dev
            self._defect_idx = [k for k, v in m.names.items() if v == "defect"][0]
            # Warmup once so first ROS 2 call is fast
            m.predict(np.zeros((224, 224, 3), dtype=np.uint8), imgsz=224, device=dev, verbose=False)
            self._defect_model = m
            self.get_logger().info(f"Loaded YOLOv8s-cls defect model: {model_path} (device={dev}, names={m.names})")
        except Exception as exc:
            self.get_logger().warning(f"Failed to load defect model ({exc}) -> Stage 1 (OpenCV) only")
            self._defect_model = None

    def _open_camera(self, warmup: int = 8) -> bool:
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None

        c = self.cam_cfg
        dev = os.path.realpath(c["device_path"])
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            self.get_logger().warning(f"Failed to open D435i at {dev}")
            return False

        cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(c["width"]))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(c["height"]))
        cap.set(cv2.CAP_PROP_FPS, int(c["fps"]))
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, int(c.get("auto_exposure", 1)))
        if "exposure" in c:
            cap.set(cv2.CAP_PROP_EXPOSURE, int(c["exposure"]))
        if "gain" in c:
            cap.set(cv2.CAP_PROP_GAIN, int(c["gain"]))
        if "auto_wb" in c:
            cap.set(cv2.CAP_PROP_AUTO_WB, int(c["auto_wb"]))
        if c.get("auto_wb") == 0 and "wb_temperature" in c:
            cap.set(cv2.CAP_PROP_WB_TEMPERATURE, int(c["wb_temperature"]))
        for _ in range(max(1, warmup)):
            cap.grab()
        self._cap = cap
        return True

    def _capture_frame(self) -> np.ndarray | None:
        with self._cap_lock:
            for attempt in range(2):
                if self._cap is None or not self._cap.isOpened():
                    if not self._open_camera(warmup=4):
                        return None
                cap = self._cap
                assert cap is not None
                # Discard stale queued frames quickly without full decode
                ok = True
                for _ in range(FRESH_GRABS):
                    if not cap.grab():
                        ok = False
                        break
                if ok:
                    ok, img = cap.retrieve()
                    if ok and img is not None:
                        return img
                self.get_logger().warning(f"D435i read failed (attempt {attempt + 1}), reopening")
                self._open_camera(warmup=4)
            return None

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

        items = self.classifier.detect_all(img, adaptive_thresh=True)
        det = items[-1] if items else None
        if det is None:
            sat = self.classifier.belt_glare_ratio(img)
            res.part_type = "UNKNOWN"
            res.glare_pixel_ratio = float(round(sat, 5))
            if sat >= self.glare_thresh:
                res.verdict = "NG"
                res.fail_code = "VIS_GLARE_FAIL"
            else:
                # docs/03 NO_PART contract: empty belt is not a fault
                res.verdict = "NONE"
                res.fail_code = "NONE"
            res.step_ms = int((time.monotonic() - t0) * 1000)
            self.get_logger().info(f"No bearing detected (sat={sat:.4f}, verdict={res.verdict}, fail_code={res.fail_code}, {res.step_ms}ms)")
            if self._telemetry is not None:
                self._telemetry.emit_inspect(
                    part_type=res.part_type,
                    verdict=res.verdict,
                    od_mm=0.0,
                    p_defect=None,
                    glare=float(res.glare_pixel_ratio),
                    fail_code=res.fail_code,
                    img="",
                )
            return res

        # Stage 2: Surface-defect YOLO multi-frame median consensus (suppresses 1-frame noise/flicker)
        p_def = -1.0
        p_defs: list[float] = []
        yolo_ms = 0.0
        if self._defect_model is not None and det["fail_code"] == "NONE":
            ty0 = time.monotonic()
            frames = [img]
            for _ in range(max(0, YOLO_VOTE_FRAMES - 1)):
                extra_img = self._capture_frame()
                if extra_img is not None:
                    frames.append(extra_img)
            tight_batch = [tight_crop_for_yolo(fr, det, scale=1.24, out_size=112) for fr in frames]
            yres_list = self._defect_model.predict(
                tight_batch, imgsz=224, device=self._defect_device, verbose=False
            )
            p_defs = [float(yr.probs.data[self._defect_idx].item()) for yr in yres_list]
            p_def = float(np.median(p_defs))
            yolo_ms = (time.monotonic() - ty0) * 1000.0
            if p_def >= self.defect_thresh:
                det["verdict"] = "NG"
                # AGENTS.md §5.4: fail_code is frozen to 6 codes -> surface defect logs NG + NONE

        mpp = det["mm_per_px"]
        dx_m = -(det["v"] - self.v_pick) * mpp / 1000.0
        dy_m = -(det["u"] - self.u_pick) * mpp / 1000.0
        dx_m = float(np.clip(dx_m, -0.018, 0.018))
        dy_m = float(np.clip(dy_m, -0.018, 0.018))

        res.part_type = det["part_type"]
        res.verdict = det["verdict"]
        res.glare_pixel_ratio = float(round(det["glare"], 5))
        res.fail_code = det["fail_code"]
        res.pick_x_m = float(CONV_PICK_BASE_M[0] + dx_m)
        res.pick_y_m = float(CONV_PICK_BASE_M[1] + dy_m)
        res.pick_z_m = float(CONV_PICK_BASE_M[2])
        res.step_ms = int((time.monotonic() - t0) * 1000)
        votes_s = ",".join(f"{v:.2f}" for v in p_defs) if p_defs else "-"
        self.get_logger().info(
            f"INSPECT {res.part_type}/{res.verdict}({res.fail_code}) "
            f"OD={det['diam_mm']:.2f}mm p_def={p_def:.4f}[{votes_s}](yolo={yolo_ms:.1f}ms) "
            f"u={det['u']:.1f} v={det['v']:.1f} glare={res.glare_pixel_ratio:.4f} "
            f"({res.step_ms}ms)"
        )
        try:
            cv2.imwrite(self._last_img_path, img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        except Exception:
            pass
        if self._telemetry is not None:
            self._telemetry.emit_inspect(
                part_type=res.part_type,
                verdict=res.verdict,
                od_mm=float(det["diam_mm"]),
                p_defect=(None if p_def < 0.0 else float(p_def)),
                glare=float(res.glare_pixel_ratio),
                fail_code=res.fail_code,
                img=os.path.basename(self._last_img_path),
            )
        return res

    def destroy_node(self) -> bool:
        if self._telemetry is not None:
            self._telemetry.close()
        with self._cap_lock:
            if self._cap is not None:
                try:
                    self._cap.release()
                except Exception:
                    pass
                self._cap = None
        return super().destroy_node()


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
