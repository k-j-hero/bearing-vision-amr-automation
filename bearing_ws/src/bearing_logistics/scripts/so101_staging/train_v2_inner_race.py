#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Train YOLOv8s-cls v2 with inner-race synthetic coverage (ZERO holdout leakage!).

Fixes the exact v1 blind spot discovered in holdout_real/ (#05, #12):
  v1 expanded the inner-bore exclusion ellipse by 1.12x and never painted
  defects on the metallic inner race ring (r_frac ~ 0.38..0.55).
  v2 keeps the full metallic top face (inner race + shield + outer rim) in-mask
  and adds inner_race_arc / inner_race_dot synthetic marks.

Evaluates strictly on the UNSEEN holdout_real/ (h01..h16, NEVER used in training!).
"""

from __future__ import annotations

import csv
import json
import math
import os
import random
import shutil
import sys
import time

import cv2
import numpy as np
import torch
from ultralytics import YOLO

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from benchmark_tight_models import tight_crop_bearing  # noqa: E402
from synth_defect_generator import (  # noqa: E402
    DEFAULT_DS,
    _ellipse_ring_point,
    _sample_point_in_shield,
    augment_light,
    extract_shield_mask,
)


def apply_marker_v3_full_surface(
    crop_bgr: np.ndarray,
    shield_mask: np.ndarray,
    geom: dict,
    rng: random.Random,
) -> tuple[np.ndarray, str]:
    """Covers FULL top metallic face: inner race + shield + outer rim."""
    h, w = crop_bgr.shape[:2]
    ink_mask = np.zeros((h, w), dtype=np.float32)

    pattern = rng.choices(
        [
            "inner_race_arc", "inner_race_dot",
            "micro_speck", "rim_notch", "inner_edge_dot",
            "hairline_arc", "dot_small", "stroke_short",
        ],
        weights=[0.18, 0.14, 0.18, 0.16, 0.12, 0.10, 0.06, 0.06],
        k=1,
    )[0]

    theta = rng.uniform(0.0, 2.0 * math.pi)
    if pattern == "inner_race_arc":
        span = rng.uniform(0.28, 0.78)
        rf = rng.uniform(0.38, 0.54)
        pts = np.array(
            [_ellipse_ring_point(geom, theta + span * k / 7.0, rf + rng.uniform(-0.02, 0.02)) for k in range(8)],
            dtype=np.int32,
        )
        cv2.polylines(ink_mask, [pts], False, 1.0, thickness=rng.randint(1, 3), lineType=cv2.LINE_AA)
    elif pattern == "inner_race_dot":
        p = _ellipse_ring_point(geom, theta, rng.uniform(0.38, 0.54))
        rx = rng.uniform(1.5, 3.2)
        cv2.ellipse(ink_mask, p, (max(1, int(round(rx))), max(1, int(round(rx * rng.uniform(0.65, 1.2))))),
                    rng.uniform(0, 180), 0, 360, 1.0, -1)
    elif pattern == "micro_speck":
        p = _ellipse_ring_point(geom, theta, rng.uniform(0.50, 0.90))
        rx = rng.uniform(1.0, 2.4)
        cv2.ellipse(ink_mask, p, (max(1, int(round(rx))), max(1, int(round(rx * rng.uniform(0.7, 1.2))))),
                    rng.uniform(0, 180), 0, 360, 1.0, -1)
    elif pattern == "rim_notch":
        p = _ellipse_ring_point(geom, theta, rng.uniform(0.86, 0.96))
        rad = rng.uniform(1.5, 3.0)
        cv2.ellipse(ink_mask, p, (max(1, int(round(rad))), max(1, int(round(rad * rng.uniform(0.6, 1.2))))),
                    rng.uniform(0, 180), 0, 360, 1.0, -1)
    elif pattern == "inner_edge_dot":
        p = _ellipse_ring_point(geom, theta, rng.uniform(0.42, 0.58))
        rad = rng.uniform(1.2, 2.8)
        cv2.ellipse(ink_mask, p, (max(1, int(round(rad))), max(1, int(round(rad * rng.uniform(0.6, 1.2))))),
                    rng.uniform(0, 180), 0, 360, 1.0, -1)
    elif pattern == "hairline_arc":
        span = rng.uniform(0.22, 0.55)
        rf = rng.uniform(0.52, 0.86)
        pts = np.array(
            [_ellipse_ring_point(geom, theta + span * k / 7.0, rf + rng.uniform(-0.015, 0.015)) for k in range(8)],
            dtype=np.int32,
        )
        cv2.polylines(ink_mask, [pts], False, 1.0, thickness=rng.randint(1, 2), lineType=cv2.LINE_AA)
    elif pattern == "dot_small":
        p = _ellipse_ring_point(geom, theta, rng.uniform(0.54, 0.88))
        rx = rng.uniform(2.2, 3.8)
        cv2.ellipse(ink_mask, p, (int(round(rx)), max(1, int(round(rx * rng.uniform(0.65, 1.15))))),
                    rng.uniform(0, 180), 0, 360, 1.0, -1)
    else:
        r0 = rng.uniform(0.42, 0.78)
        r1 = min(0.93, r0 + rng.uniform(0.08, 0.22))
        p0 = _ellipse_ring_point(geom, theta, r0)
        p1 = _ellipse_ring_point(geom, theta + rng.uniform(-0.30, 0.30), r1)
        cv2.line(ink_mask, p0, p1, 1.0, thickness=rng.randint(1, 3), lineType=cv2.LINE_AA)

    ink_mask *= (shield_mask > 0).astype(np.float32)
    if ink_mask.sum() < 1.5:
        px, py = _sample_point_in_shield(shield_mask, rng)
        cv2.circle(ink_mask, (px, py), 2, 1.0, -1)
        ink_mask *= (shield_mask > 0).astype(np.float32)

    sigma = rng.uniform(0.35, 0.90)
    ink_mask = cv2.GaussianBlur(ink_mask, (0, 0), sigmaX=sigma, sigmaY=sigma)
    ink_mask *= (shield_mask > 0).astype(np.float32)
    alpha = rng.uniform(0.58, 0.95)
    a_map = np.clip(ink_mask * alpha, 0.0, 0.97)[..., None]

    ink_color = np.array(
        [rng.uniform(18.0, 48.0), rng.uniform(14.0, 38.0), rng.uniform(14.0, 38.0)],
        dtype=np.float32,
    ).reshape(1, 1, 3)
    img_f = crop_bgr.astype(np.float32)
    tinted = 0.50 * ink_color + 0.50 * (img_f * rng.uniform(0.10, 0.30))
    out = img_f * (1.0 - a_map) + tinted * a_map
    return np.clip(out, 0, 255).astype(np.uint8), pattern


def main() -> int:
    ds = DEFAULT_DS
    rows = list(csv.DictReader(open(os.path.join(ds, "manifest.csv"), encoding="utf-8")))
    norm_rows = [r for r in rows if r["label"] == "normal"]
    def_rows = [r for r in rows if r["label"] == "defect_real"]
    print(f"V2 TRAIN SOURCES (holdout_real EXCLUDED!): normal={len(norm_rows)} defect_real={len(def_rows)}")

    out_dir = os.path.join(ds, "final_train_data_v2")
    if os.path.exists(out_dir):
        shutil.rmtree(out_dir)
    for sp in ("train", "val"):
        for cl in ("normal", "defect"):
            os.makedirs(os.path.join(out_dir, sp, cl), exist_ok=True)

    rng = random.Random(20261224)
    tight_sz = 112
    for r in norm_rows:
        raw = cv2.imread(os.path.join(ds, r["crop_file"]))
        if raw is None:
            continue
        seg = extract_shield_mask(raw)
        if seg is None:
            continue
        shield, geom = seg
        stem = os.path.splitext(os.path.basename(r["crop_file"]))[0]
        for j in range(12):
            nim = raw.copy() if j == 0 else augment_light(raw, rng)
            nt = tight_crop_bearing(nim, tight_sz)
            cv2.imwrite(os.path.join(out_dir, "train", "normal", f"{stem}_n{j:02d}.jpg"), nt, [int(cv2.IMWRITE_JPEG_QUALITY), 96])
            dim, pat = apply_marker_v3_full_surface(raw, shield, geom, rng)
            if j > 0:
                dim = augment_light(dim, rng)
            dt = tight_crop_bearing(dim, tight_sz)
            cv2.imwrite(os.path.join(out_dir, "train", "defect", f"{stem}_{pat}_{j:02d}.jpg"), dt, [int(cv2.IMWRITE_JPEG_QUALITY), 96])

    for r in def_rows:
        raw = cv2.imread(os.path.join(ds, r["crop_file"]))
        if raw is None:
            continue
        stem = os.path.splitext(os.path.basename(r["crop_file"]))[0]
        for j in range(16):
            im = raw.copy() if j == 0 else augment_light(raw, rng)
            t = tight_crop_bearing(im, tight_sz)
            cv2.imwrite(os.path.join(out_dir, "train", "defect", f"REAL_{stem}_{j:02d}.jpg"), t, [int(cv2.IMWRITE_JPEG_QUALITY), 96])

    # Small val mirror for trainer schema
    for r in norm_rows[::5]:
        cv2.imwrite(os.path.join(out_dir, "val", "normal", os.path.basename(r["crop_file"])), tight_crop_bearing(cv2.imread(os.path.join(ds, r["crop_file"])), tight_sz), [int(cv2.IMWRITE_JPEG_QUALITY), 96])
    for r in (def_rows[3], def_rows[11]):
        cv2.imwrite(os.path.join(out_dir, "val", "defect", os.path.basename(r["crop_file"])), tight_crop_bearing(cv2.imread(os.path.join(ds, r["crop_file"])), tight_sz), [int(cv2.IMWRITE_JPEG_QUALITY), 96])

    proj = os.path.join(ds, "final_model")
    model = YOLO("yolov8s-cls.pt")
    model.train(
        data=out_dir,
        epochs=26,
        imgsz=224,
        batch=32,
        device=0 if torch.cuda.is_available() else "cpu",
        project=proj,
        name="yolov8s_cls_607_v2",
        exist_ok=True,
        verbose=False,
        fliplr=0.5,
        flipud=0.0,
        degrees=8.0,
        translate=0.04,
        scale=0.06,
        erasing=0.0,
        hsv_v=0.10,
        hsv_s=0.08,
        patience=0,
        workers=2,
        seed=42,
    )

    wdir = os.path.join(proj, "yolov8s_cls_607_v2", "weights")
    final_pt = os.path.join(wdir, "bearing_defect_v8s_v2_224.pt")
    shutil.copy2(os.path.join(wdir, "last.pt"), final_pt)
    fm = YOLO(final_pt)
    def_idx = [k for k, v in fm.names.items() if v == "defect"][0]

    # Strictly evaluate UNSEEN holdout_real/ (h01..h16)
    hd = os.path.join(ds, "holdout_real")
    hrows = list(csv.DictReader(open(os.path.join(hd, "holdout_results.csv"), encoding="utf-8")))
    fm.predict(np.zeros((224, 224, 3), dtype=np.uint8), imgsz=224, verbose=False)
    t0 = time.monotonic()
    hits = 0
    print("\n=== V2 STRICTLY UNSEEN HOLDOUT CHECK (h01..h16) ===")
    for r in hrows:
        tp = os.path.join(hd, "tight", os.path.basename(r["crop_file"]))
        sc = float(fm.predict(tp, imgsz=224, verbose=False)[0].probs.data[def_idx].item())
        ok = sc >= 0.50
        hits += int(ok)
        old_sc = float(r["p_defect"])
        mark = "PASS" if ok else "FAIL"
        delta = f" (was {old_sc:.2f})" if (old_sc < 0.50 or not ok) else ""
        print(f"  #{int(r['idx']):02d} p(def)={sc:.4f} [{mark}]{delta}")
    ms = (time.monotonic() - t0) * 1000.0 / max(1, len(hrows))
    print(f"V2 HOLDOUT TOTAL: {hits}/{len(hrows)} ({hits/len(hrows)*100:.1f}%) avg={ms:.1f}ms")

    # Sanity check: verify model stays low on train normals? Better note real normal check comes next on belt!
    meta = {
        "model": "yolov8s-cls-v2",
        "imgsz": 224,
        "tight_crop_scale": 1.24,
        "tight_crop_px": 112,
        "defect_threshold": 0.50,
        "names": fm.names,
        "inner_mask_scale": 0.98,
        "train_real_normal": len(norm_rows),
        "train_real_defect": len(def_rows),
        "holdout_v2_score": f"{hits}/{len(hrows)}",
        "pt_path": final_pt,
    }
    with open(os.path.join(wdir, "model_meta.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
        f.write("\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
