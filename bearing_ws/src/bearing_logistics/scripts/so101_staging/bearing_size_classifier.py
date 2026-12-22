#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""OpenCV perspective-compensated bearing size classifier (606ZZ / 607ZZ / 608ZZ).

Pure OpenCV + NumPy module (no ROS 2 dependency) used by d435i_inspect_service.py
and offline verification scripts.

Physics basis:
  The D435i observes the conveyor belt at a tilted angle (~42 deg), so a circular
  bearing top face projects as an ellipse (aspect ratio ~0.71).
  - Naive equivalent-circle diameter sqrt(4*area/pi) under-reads 608ZZ (21.9 mm) as ~18.3 mm!
  - The fitted ellipse MAJOR axis (`ell_maj_px`) stays perpendicular to camera tilt and
    recovers the true apparent diameter of the top metallic ring face.
  - Multiplying `ell_maj_px` by the local belt perspective scale `mm_per_px(u) = 2*a*u + b`
    from `d435i_belt_calib_real.json` corrects the ~14% perspective gradient across the belt.

Classification policy (from bench.yaml + DEC-039):
  - 607ZZ (middle size, OK target): 17.9 mm <= diam_mm <= 20.4 mm (inclusive)
  - 606ZZ (undersize, NG)         : min_valid_mm <= diam_mm < 17.9 mm
  - 608ZZ (oversize, NG)          : 20.4 mm < diam_mm <= max_valid_mm
  - AGENTS.md 5.4 fail_code is frozen to 6 codes; size mismatch uses verdict="NG",
    part_type="606ZZ"|"608ZZ", fail_code="NONE".
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import sys
from typing import Any

import cv2
import numpy as np

# Default geometry & thresholds matching locked D435i bringup configs
DEFAULT_BELT_POLY = np.array([[180, 225], [1065, 215], [1200, 535], [80, 540]], dtype=np.int32)
DEFAULT_BIN_THRESH = 75
DEFAULT_MIN_AREA = 1500.0
DEFAULT_MAX_AREA = 25000.0
DEFAULT_MIN_CIRC = 0.65
DEFAULT_GLARE_THRESH = 0.25

# Official bearing specs (bench.yaml + DEC-039): middle size 607ZZ is OK
NOMINAL_OD_MM = {
    "606ZZ": 17.0,
    "607ZZ": 18.9,
    "608ZZ": 21.9,
}
DEFAULT_OK_RANGE_MM = (17.9, 20.4)  # inclusive bounds for 607ZZ
DEFAULT_VALID_RANGE_MM = (12.0, 28.0)  # reject non-bearing noise blobs


def load_belt_scale_params(belt_calib_path: str) -> dict[str, Any]:
    """Load belt calibration JSON (poly_mm_from_u, u_pick_target, v_pick_target)."""
    with open(belt_calib_path, encoding="utf-8") as f:
        bc = json.load(f)
    poly = bc.get("poly_mm_from_u")
    if poly is not None and len(poly) == 3:
        a, b, c = (float(poly[0]), float(poly[1]), float(poly[2]))
    else:
        a, b, c = 0.0, float(bc.get("mm_per_px", 0.230)), 0.0
    return {
        "poly_a": a,
        "poly_b": b,
        "poly_c": c,
        "mm_per_px_fallback": float(bc.get("mm_per_px", 0.230)),
        "u_pick_target": float(bc.get("u_pick_target", 982.0)),
        "v_pick_target": float(bc.get("v_pick_target", 328.5)),
    }


def mm_per_px_at_u(u_px: float, poly_a: float, poly_b: float) -> float:
    """Local horizontal scale d(mm)/du = 2*a*u + b at image column u_px."""
    val = 2.0 * poly_a * float(u_px) + poly_b
    if not (0.05 <= val <= 1.0):
        raise ValueError(f"Invalid mm_per_px={val:.5f} at u={u_px:.1f}")
    return val


def classify_diameter_mm(
    diam_mm: float,
    ok_range_mm: tuple[float, float] = DEFAULT_OK_RANGE_MM,
    valid_range_mm: tuple[float, float] = DEFAULT_VALID_RANGE_MM,
) -> tuple[str, str]:
    """Return (part_type, verdict) from measured outer diameter in mm.

    Middle size 607ZZ inside [low, high] (inclusive) is OK.
    606ZZ (< low) and 608ZZ (> high) are NG size-mismatch parts.
    Out-of-sanity values return ("UNKNOWN", "NG").
    """
    lo_ok, hi_ok = ok_range_mm
    lo_valid, hi_valid = valid_range_mm
    if not (lo_valid <= diam_mm <= hi_valid):
        return ("UNKNOWN", "NG")
    if diam_mm < lo_ok:
        return ("606ZZ", "NG")
    if diam_mm <= hi_ok:
        return ("607ZZ", "OK")
    return ("608ZZ", "NG")


class BearingSizeClassifier:
    """Reusable OpenCV bearing detector and perspective-compensated size classifier."""

    def __init__(
        self,
        width: int = 1280,
        height: int = 720,
        poly_a: float = 0.0,
        poly_b: float = 0.230,
        belt_poly: np.ndarray = DEFAULT_BELT_POLY,
        bin_thresh: int = DEFAULT_BIN_THRESH,
        glare_thresh: float = DEFAULT_GLARE_THRESH,
        ok_range_mm: tuple[float, float] = DEFAULT_OK_RANGE_MM,
        valid_range_mm: tuple[float, float] = DEFAULT_VALID_RANGE_MM,
        diam_bias_mm: float = 0.0,
    ) -> None:
        self.width = int(width)
        self.height = int(height)
        self.poly_a = float(poly_a)
        self.poly_b = float(poly_b)
        self.belt_poly = np.asarray(belt_poly, dtype=np.int32)
        self.bin_thresh = int(bin_thresh)
        self.glare_thresh = float(glare_thresh)
        self.ok_range_mm = (float(ok_range_mm[0]), float(ok_range_mm[1]))
        self.valid_range_mm = (float(valid_range_mm[0]), float(valid_range_mm[1]))
        self.diam_bias_mm = float(diam_bias_mm)

        self._mask = np.zeros((self.height, self.width), dtype=np.uint8)
        cv2.fillPoly(self._mask, [self.belt_poly], 255)
        self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    @classmethod
    def from_calib_json(
        cls,
        belt_calib_path: str,
        width: int = 1280,
        height: int = 720,
        **kwargs: Any,
    ) -> "BearingSizeClassifier":
        params = load_belt_scale_params(belt_calib_path)
        return cls(
            width=width,
            height=height,
            poly_a=params["poly_a"],
            poly_b=params["poly_b"],
            **kwargs,
        )

    def _ensure_mask(self, h: int, w: int) -> np.ndarray:
        if h == self.height and w == self.width:
            return self._mask
        mask = np.zeros((h, w), dtype=np.uint8)
        cv2.fillPoly(mask, [self.belt_poly], 255)
        return mask

    def belt_glare_ratio(self, img: np.ndarray) -> float:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        mask = self._ensure_mask(*gray.shape[:2])
        return float((gray[mask > 0] >= 250).mean())

    def compute_adaptive_threshold(self, gray: np.ndarray, mask: np.ndarray) -> int:
        """Estimate binary threshold relative to median dark belt intensity."""
        belt_med = float(np.median(gray[mask > 0]))
        return int(max(32, min(80, round(belt_med + 32.0))))

    def detect_all(
        self,
        img: np.ndarray,
        adaptive_thresh: bool = False,
        min_circ: float = DEFAULT_MIN_CIRC,
    ) -> list[dict[str, Any]]:
        """Detect and classify ALL valid bearings inside the belt ROI, sorted left-to-right."""
        h, w = img.shape[:2]
        mask = self._ensure_mask(h, w)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        thr = self.compute_adaptive_threshold(gray, mask) if adaptive_thresh else self.bin_thresh
        _, bw = cv2.threshold(blur, thr, 255, cv2.THRESH_BINARY)
        bw = cv2.bitwise_and(bw, mask)
        bw = cv2.morphologyEx(bw, cv2.MORPH_OPEN, self._kernel)
        bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, self._kernel)

        cnts, hier = cv2.findContours(bw, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
        if hier is None:
            return []

        results: list[dict[str, Any]] = []
        for i, cnt in enumerate(cnts):
            area = cv2.contourArea(cnt)
            if not (DEFAULT_MIN_AREA <= area <= DEFAULT_MAX_AREA) or hier[0][i][3] != -1:
                continue
            if len(cnt) < 5:
                continue
            perim = cv2.arcLength(cnt, True)
            if perim <= 0.0:
                continue
            circ = 4.0 * np.pi * area / (perim * perim)
            if circ < min_circ:
                continue

            (cx, cy), (ma, mb), ang = cv2.fitEllipse(cnt)
            ell_min = float(min(ma, mb))
            ell_maj = float(max(ma, mb))
            (_, _), r_enc = cv2.minEnclosingCircle(cnt)
            d_eq_px = float(2.0 * np.sqrt(area / np.pi))

            # Use inner bore center when cleanly present (matches verified pick center)
            hole = hier[0][i][2]
            ux, uy = float(cx), float(cy)
            bore_maj_px = 0.0
            if hole != -1 and cv2.contourArea(cnts[hole]) > 150 and len(cnts[hole]) >= 5:
                (hx, hy), (hma, hmb), _ = cv2.fitEllipse(cnts[hole])
                ux, uy = float(hx), float(hy)
                bore_maj_px = float(max(hma, hmb))

            mpp = mm_per_px_at_u(ux, self.poly_a, self.poly_b)
            diam_mm = ell_maj * mpp + self.diam_bias_mm
            part_type, size_verdict = classify_diameter_mm(
                diam_mm, self.ok_range_mm, self.valid_range_mm
            )
            if part_type == "UNKNOWN":
                continue

            # Measure glare on the bearing region only
            rm = np.zeros((h, w), dtype=np.uint8)
            cv2.drawContours(rm, [cnt], -1, 255, -1)
            glare = float((gray[rm > 0] >= 250).mean())

            if glare >= self.glare_thresh:
                verdict = "NG"
                fail_code = "VIS_GLARE_FAIL"
            else:
                verdict = size_verdict
                fail_code = "NONE"

            results.append({
                "u": ux,
                "v": uy,
                "cx_outer": float(cx),
                "cy_outer": float(cy),
                "r_out": float(r_enc),
                "ell_maj_px": ell_maj,
                "ell_min_px": ell_min,
                "ell_w_px": float(ma),
                "ell_h_px": float(mb),
                "ell_angle_deg": float(ang),
                "d_eq_px": d_eq_px,
                "bore_maj_px": bore_maj_px,
                "bore_ratio": float(bore_maj_px / ell_maj) if ell_maj > 0 else 0.0,
                "aspect": float(ell_min / ell_maj) if ell_maj > 0 else 0.0,
                "circ": float(circ),
                "mm_per_px": mpp,
                "diam_mm": float(diam_mm),
                "diam_eq_mm": float(d_eq_px * mpp),
                "part_type": part_type,
                "verdict": verdict,
                "fail_code": fail_code,
                "glare": glare,
                "bin_thr": thr,
            })

        results.sort(key=lambda r: r["u"])
        return results

    def detect_and_classify(self, img: np.ndarray) -> dict[str, Any] | None:
        """Detect the rightmost (pick-side) bearing inside the belt ROI and classify size.

        Returns None if no valid bearing contour is found.
        """
        items = self.detect_all(img, adaptive_thresh=False)
        return items[-1] if items else None


def crop_square_padded(img: np.ndarray, cx: float, cy: float, size: int) -> np.ndarray:
    """Extract native-resolution square crop centered at (cx, cy) with border replicate pad."""
    h, w = img.shape[:2]
    half = size // 2
    x0, y0 = int(round(cx)) - half, int(round(cy)) - half
    x1, y1 = x0 + size, y0 + size
    pad_l, pad_t = max(0, -x0), max(0, -y0)
    pad_r, pad_b = max(0, x1 - w), max(0, y1 - h)
    patch = img[max(0, y0):min(h, y1), max(0, x0):min(w, x1)]
    if pad_l or pad_t or pad_r or pad_b:
        patch = cv2.copyMakeBorder(patch, pad_t, pad_b, pad_l, pad_r, cv2.BORDER_REPLICATE)
    return patch


def tight_crop_for_yolo(img: np.ndarray, det: dict[str, Any], scale: float = 1.24, out_size: int = 112) -> np.ndarray:
    """Tightly crop a detected bearing from full frame so it fills ~82% of the classifier input."""
    side = int(max(84, min(220, round(det["ell_maj_px"] * scale))))
    patch = crop_square_padded(img, det["cx_outer"], det["cy_outer"], side)
    return cv2.resize(patch, (out_size, out_size), interpolation=cv2.INTER_CUBIC)


def _draw_overlay(img: np.ndarray, det: dict[str, Any] | None) -> np.ndarray:
    out = img.copy()
    cv2.polylines(out, [DEFAULT_BELT_POLY], True, (255, 255, 0), 2)
    if det is None:
        cv2.putText(out, "NO BEARING (CAL_MARKER_MISS)", (24, 42),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
        return out
    color = (0, 220, 0) if det["verdict"] == "OK" else (0, 140, 255)
    cv2.ellipse(
        out,
        ((det["cx_outer"], det["cy_outer"]), (det["ell_w_px"], det["ell_h_px"]), det["ell_angle_deg"]),
        color, 2,
    )
    cv2.drawMarker(out, (int(round(det["u"])), int(round(det["v"]))), (0, 0, 255),
                   cv2.MARKER_CROSS, 18, 2)
    label = f"{det['part_type']} {det['verdict']} | OD={det['diam_mm']:.2f}mm (eq={det['diam_eq_mm']:.2f}mm) u={det['u']:.1f}"
    cv2.putText(out, label, (24, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.85, color, 2)
    return out


def main() -> int:
    here = os.path.dirname(os.path.abspath(__file__))
    default_calib = os.path.normpath(
        os.path.join(here, "..", "..", "config", "d435i_belt_calib_real.json")
    )
    if not os.path.exists(default_calib):
        default_calib = os.path.join(here, "belt_calib.json")

    ap = argparse.ArgumentParser(description="Offline OpenCV bearing size classifier")
    ap.add_argument("--calib", default=default_calib, help="Path to d435i_belt_calib_real.json")
    ap.add_argument("--save-dir", default="", help="Optional directory to save overlay JPEGs")
    ap.add_argument("--bias-mm", type=float, default=0.0, help="Optional OD bias offset (mm)")
    ap.add_argument("images", nargs="+", help="Image paths or globs")
    args = ap.parse_args()

    clf = BearingSizeClassifier.from_calib_json(args.calib, diam_bias_mm=args.bias_mm)
    paths: list[str] = []
    for pat in args.images:
        matched = sorted(glob.glob(pat))
        paths.extend(matched if matched else [pat])

    if args.save_dir:
        os.makedirs(args.save_dir, exist_ok=True)

    print(f"{'file':28s} {'part':6s} {'ver':3s} {'fail':15s} {'u':6s} {'mpp':6s} {'ell_maj':7s} {'OD_mm':6s} {'d_eq_mm':7s} {'glare':6s}")
    for p in paths:
        img = cv2.imread(p)
        if img is None:
            print(f"{os.path.basename(p):28s} READ_FAIL")
            continue
        det = clf.detect_and_classify(img)
        if det is None:
            sat = clf.belt_glare_ratio(img)
            print(f"{os.path.basename(p):28s} {'NONE':6s} {'NG':3s} {'CAL_MARKER_MISS':15s} {'-':6s} {'-':6s} {'-':7s} {'-':6s} {'-':7s} {sat:.4f}")
        else:
            print(
                f"{os.path.basename(p):28s} {det['part_type']:6s} {det['verdict']:3s} {det['fail_code']:15s} "
                f"{det['u']:6.1f} {det['mm_per_px']:.4f} {det['ell_maj_px']:7.2f} {det['diam_mm']:6.2f} "
                f"{det['diam_eq_mm']:7.2f} {det['glare']:.4f}"
            )
        if args.save_dir:
            out_p = os.path.join(args.save_dir, f"SIZE_{os.path.basename(p)}")
            cv2.imwrite(out_p, _draw_overlay(img, det))
    return 0


if __name__ == "__main__":
    sys.exit(main())
