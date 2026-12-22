#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Overhead Innomaker 720p 12-Pocket Tray Seating & place_err_mm Inspector.

Uses:
  - ArUco DICT_4X4_50 id=0 anchor (returns CAL_MARKER_MISS if occluded/missing).
  - CAD-grounded homography (COL=35mm, ROW=54mm, SLOT_PITCH_Y=140mm) -> H_cad_to_img / H_img_to_cad.
  - Per-pocket classification: OCCUPIED / EMPTY / OCCLUDED (SO-101 dark arm guard).
  - Sub-pixel dark-bore + bright-ring centroid projected back through H_img_to_cad -> place_err_mm.

Usage:
  python3 tray_seat_inspector.py path/to/frame.jpg --out debug.jpg
"""

from __future__ import annotations

import argparse
import json
import os
from typing import Any

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CALIB = os.path.abspath(
    os.path.join(HERE, "..", "..", "config", "overhead_tray_calib_real.json")
)


def _pocket_cad_coords() -> list[tuple[str, float, float]]:
    out = []
    for slot, sy in (("SLOT_A", 0.0), ("SLOT_B", 140.0)):
        for r, ry in enumerate((0.0, 54.0)):
            for c, cx in enumerate((0.0, 35.0, 70.0)):
                out.append((f"{slot}_P{r * 3 + c}", cx, sy + ry))
    return out


class TraySeatInspector:
    def __init__(self, calib_path: str = DEFAULT_CALIB) -> None:
        self.cfg = json.load(open(calib_path, encoding="utf-8"))
        self.H_c2i = np.array(self.cfg["H_cad_to_img"], dtype=np.float64)
        self.H_i2c = np.array(self.cfg["H_img_to_cad"], dtype=np.float64)
        self.aruco_ref = np.array(self.cfg["aruco_ref_center_px"], dtype=np.float64)
        self.aruco_id = int(self.cfg.get("aruco_id", 0))
        dict_id = getattr(cv2.aruco, self.cfg.get("aruco_dict", "DICT_4X4_50"))
        self._aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
        params = (
            cv2.aruco.DetectorParameters()
            if hasattr(cv2.aruco, "DetectorParameters")
            else cv2.aruco.DetectorParameters_create()
        )
        self._detector = cv2.aruco.ArucoDetector(self._aruco_dict, params) if hasattr(cv2.aruco, "ArucoDetector") else None
        self._params = params

    def _detect_aruco_shift(self, gray: np.ndarray) -> tuple[np.ndarray | None, np.ndarray | None]:
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._aruco_dict, parameters=self._params)
        if ids is None:
            return None, None
        for cs, mid in zip(corners, ids.flatten()):
            if int(mid) == self.aruco_id:
                center = cs[0].mean(axis=0).astype(np.float64)
                return center, center - self.aruco_ref
        return None, None

    def _cad_to_img(self, x_mm: float, y_mm: float, shift: np.ndarray) -> tuple[float, float]:
        pt = np.array([[[x_mm, y_mm]]], dtype=np.float32)
        px = cv2.perspectiveTransform(pt, self.H_c2i)[0, 0]
        return float(px[0] + shift[0]), float(px[1] + shift[1])

    def _img_to_cad(self, u: float, v: float, shift: np.ndarray) -> tuple[float, float]:
        pt = np.array([[[u - shift[0], v - shift[1]]]], dtype=np.float32)
        cad = cv2.perspectiveTransform(pt, self.H_i2c)[0, 0]
        return float(cad[0]), float(cad[1])

    def inspect_frame(self, bgr: np.ndarray, draw_out: bool = False) -> tuple[dict[str, Any], np.ndarray | None]:
        h, w = bgr.shape[:2]
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        ar_center, shift = self._detect_aruco_shift(gray)
        if ar_center is None or shift is None:
            return {"fail_code": "CAL_MARKER_MISS", "pockets": {}, "occupied_count": 0}, (bgr.copy() if draw_out else None)

        vis = bgr.copy() if draw_out else None
        results: dict[str, Any] = {}
        occ_cnt = empty_cnt = occl_cnt = 0
        errs: list[float] = []

        yy, xx = np.ogrid[:h, :w]
        for name, cx_mm, cy_mm in _pocket_cad_coords():
            pu, pv = self._cad_to_img(cx_mm, cy_mm, shift)
            r_roi = 23 if name.startswith("SLOT_A") else 21
            x0, x1 = max(0, int(pu - r_roi - 4)), min(w, int(pu + r_roi + 5))
            y0, y1 = max(0, int(pv - r_roi - 4)), min(h, int(pv + r_roi + 5))
            patch = gray[y0:y1, x0:x1]
            py, px = np.ogrid[y0:y1, x0:x1]
            dist = np.sqrt((px - pu) ** 2 + (py - pv) ** 2)
            # Outer annular ring where a bearing's bright metallic shield/outer race sits (r=8..19)
            ring_mask = (dist >= 7.5) & (dist <= r_roi - 3.5)
            bore_mask = dist <= 7.0
            inner_mask = dist <= r_roi

            ring_vals = patch[ring_mask]
            bore_vals = patch[bore_mask]
            inner_vals = patch[inner_mask]

            mean_inner = float(inner_vals.mean())
            ring_p90 = float(np.percentile(ring_vals, 90))
            ring_std = float(ring_vals.std())
            bore_p25 = float(np.percentile(bore_vals, 25))
            # Sharp contrast between bright metallic bearing shield (p90) and dark inner bore (p25)
            # Empty grey PLA pocket is uniform matte (~110..145, low std, low p90-p25)!
            contrast = ring_p90 - bore_p25
            dark_frac = float((inner_vals < 55).mean())

            status = "EMPTY"
            dx_mm = dy_mm = err_mm = None
            bu = bv = None

            thresh_c = 92.0 if name.startswith("SLOT_A") else 106.0
            if dark_frac > 0.55 and ring_p90 < 120.0:
                status = "OCCLUDED"
                occl_cnt += 1
            elif contrast >= thresh_c and ring_std >= 24.0:
                status = "OCCUPIED"
                occ_cnt += 1
                # Sub-pixel bearing center = weighted centroid of inner dark bore pixels (<=65) within r<=12
                bore_search = (dist <= 13.0) & (patch < max(70.0, float(np.percentile(inner_vals, 20))))
                if bore_search.sum() >= 15:
                    ys_i, xs_i = np.nonzero(bore_search)
                    bu = float(x0 + xs_i.mean())
                    bv = float(y0 + ys_i.mean())
                else:
                    # Fallback: bright ring centroid
                    bright_search = ring_mask & (patch >= np.percentile(ring_vals, 75))
                    ys_i, xs_i = np.nonzero(bright_search)
                    bu = float(x0 + xs_i.mean()) if len(xs_i) else pu
                    bv = float(y0 + ys_i.mean()) if len(ys_i) else pv
                bx_mm, by_mm = self._img_to_cad(bu, bv, shift)
                dx_mm = round(bx_mm - cx_mm, 2)
                dy_mm = round(by_mm - cy_mm, 2)
                err_mm = round(float(np.hypot(dx_mm, dy_mm)), 2)
                errs.append(err_mm)
            else:
                empty_cnt += 1

            results[name] = {
                "status": status,
                "pocket_px": [round(pu, 1), round(pv, 1)],
                "bearing_px": [round(bu, 1), round(bv, 1)] if bu is not None else None,
                "dx_mm": dx_mm,
                "dy_mm": dy_mm,
                "place_err_mm": err_mm,
                "metrics": {
                    "contrast": round(contrast, 1),
                    "ring_std": round(ring_std, 1),
                    "ring_p90": round(ring_p90, 1),
                    "dark_frac": round(dark_frac, 2),
                    "mean_inner": round(mean_inner, 1),
                },
            }

            if vis is not None:
                col = {"OCCUPIED": (0, 230, 0), "EMPTY": (255, 160, 0), "OCCLUDED": (0, 210, 255)}[status]
                cv2.circle(vis, (int(round(pu)), int(round(pv))), r_roi, col, 2)
                cv2.drawMarker(vis, (int(round(pu)), int(round(pv))), (255, 255, 0), cv2.MARKER_CROSS, 9, 1)
                if bu is not None and bv is not None:
                    cv2.drawMarker(vis, (int(round(bu)), int(round(bv))), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 10, 2)
                tag = f"{name.replace('SLOT_', '')}"
                if err_mm is not None:
                    tag += f" {err_mm:.1f}mm"
                else:
                    tag += f" {status[:3]}"
                cv2.putText(vis, tag, (int(pu - 26), int(pv - r_roi - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.38, col, 1)

        if vis is not None:
            cv2.drawMarker(vis, (int(round(ar_center[0])), int(round(ar_center[1]))), (0, 255, 0), cv2.MARKER_CROSS, 18, 2)
            summary = f"OCC={occ_cnt} EMPTY={empty_cnt} OCCL={occl_cnt} | mean_err={np.mean(errs):.2f}mm" if errs else f"OCC={occ_cnt} EMPTY={empty_cnt} OCCL={occl_cnt}"
            cv2.putText(vis, summary, (20, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (0, 255, 180), 2)

        report = {
            "fail_code": "NONE",
            "aruco_center_px": [round(float(ar_center[0]), 2), round(float(ar_center[1]), 2)],
            "aruco_shift_px": [round(float(shift[0]), 2), round(float(shift[1]), 2)],
            "occupied_count": occ_cnt,
            "empty_count": empty_cnt,
            "occluded_count": occl_cnt,
            "mean_place_err_mm": round(float(np.mean(errs)), 2) if errs else None,
            "max_place_err_mm": round(float(np.max(errs)), 2) if errs else None,
            "pockets": results,
        }
        return report, vis


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("image", help="Path to overhead Innomaker 720p frame")
    ap.add_argument("--calib", default=DEFAULT_CALIB)
    ap.add_argument("--out", default=None, help="Optional annotated output JPEG path")
    args = ap.parse_args()

    img = cv2.imread(args.image)
    if img is None:
        raise SystemExit(f"Failed to read image: {args.image}")
    insp = TraySeatInspector(args.calib)
    rep, vis = insp.inspect_frame(img, draw_out=args.out is not None)
    if args.out and vis is not None:
        cv2.imwrite(args.out, vis)
    print(json.dumps(rep, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
