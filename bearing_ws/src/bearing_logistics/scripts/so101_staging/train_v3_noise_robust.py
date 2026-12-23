#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Train YOLOv8s-cls v3 with D435i GAIN=64 sensor-noise robustness.

Root cause discovered on live Jetson hardware:
  D435i at GAIN=64 emits random frame-to-frame shot noise (mean diff 4.1, max 36/255).
  v2 was trained with mild noise (sigma 0.8..2.2), so random dark speckles occasionally
  spiked clean normal bearings to p_def=0.50..0.99!

Fix (ZERO holdout leakage — h01..h16 NEVER used in training):
  Apply identical realistic camera noise (sigma 1.5..6.5 + mild blur/JPEG jitter) to
  BOTH normal and defect classes so the classifier ignores random sensor grain and
  focuses strictly on real persistent marker marks.
"""

from __future__ import annotations

import csv
import json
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
from synth_defect_generator import DEFAULT_DS, extract_shield_mask  # noqa: E402
from train_v2_inner_race import apply_marker_v3_full_surface  # noqa: E402


def augment_d435i_realistic(img: np.ndarray, rng: random.Random) -> np.ndarray:
    """Physically valid hflip + mild lighting + realistic D435i GAIN=64 shot noise."""
    out = img.copy()
    if rng.random() < 0.5:
        out = cv2.flip(out, 1)
    gain = rng.uniform(0.88, 1.14)
    bias = rng.uniform(-10.0, 10.0)
    f = out.astype(np.float32) * gain + bias
    # Realistic D435i GAIN=64 shot noise on BOTH normal & defect classes!
    if rng.random() < 0.90:
        sigma = rng.uniform(1.5, 6.5)
        n = np.random.default_rng(rng.randint(0, 10_000_000)).normal(0.0, sigma, f.shape).astype(np.float32)
        f = f + n
    out = np.clip(f, 0, 255).astype(np.uint8)
    # Optional slight JPEG compression jitter
    if rng.random() < 0.40:
        q = rng.randint(84, 97)
        _, buf = cv2.imencode(".jpg", out, [int(cv2.IMWRITE_JPEG_QUALITY), q])
        out = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    return out


def main() -> int:
    ds = DEFAULT_DS
    rows = list(csv.DictReader(open(os.path.join(ds, "manifest.csv"), encoding="utf-8")))
    norm_rows = [r for r in rows if r["label"] == "normal"]
    def_rows = [r for r in rows if r["label"] == "defect_real"]
    print(f"V3 NOISE-ROBUST TRAIN (holdout EXCLUDED): normal={len(norm_rows)} defect_real={len(def_rows)}")

    out_dir = os.path.join(ds, "final_train_data_v3")
    if os.path.exists(out_dir):
        shutil.rmtree(out_dir)
    for sp in ("train", "val"):
        for cl in ("normal", "defect"):
            os.makedirs(os.path.join(out_dir, sp, cl), exist_ok=True)

    rng = random.Random(20261225)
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
        for j in range(14):
            nim = raw.copy() if j == 0 else augment_d435i_realistic(raw, rng)
            nt = tight_crop_bearing(nim, tight_sz)
            cv2.imwrite(os.path.join(out_dir, "train", "normal", f"{stem}_n{j:02d}.jpg"), nt, [int(cv2.IMWRITE_JPEG_QUALITY), 96])
            dim, pat = apply_marker_v3_full_surface(raw, shield, geom, rng)
            dim = augment_d435i_realistic(dim, rng)
            dt = tight_crop_bearing(dim, tight_sz)
            cv2.imwrite(os.path.join(out_dir, "train", "defect", f"{stem}_{pat}_{j:02d}.jpg"), dt, [int(cv2.IMWRITE_JPEG_QUALITY), 96])

    for r in def_rows:
        raw = cv2.imread(os.path.join(ds, r["crop_file"]))
        if raw is None:
            continue
        stem = os.path.splitext(os.path.basename(r["crop_file"]))[0]
        for j in range(18):
            im = raw.copy() if j == 0 else augment_d435i_realistic(raw, rng)
            t = tight_crop_bearing(im, tight_sz)
            cv2.imwrite(os.path.join(out_dir, "train", "defect", f"REAL_{stem}_{j:02d}.jpg"), t, [int(cv2.IMWRITE_JPEG_QUALITY), 96])

    for r in norm_rows[::5]:
        cv2.imwrite(os.path.join(out_dir, "val", "normal", os.path.basename(r["crop_file"])),
                    tight_crop_bearing(cv2.imread(os.path.join(ds, r["crop_file"])), tight_sz), [int(cv2.IMWRITE_JPEG_QUALITY), 96])
    for r in (def_rows[3], def_rows[11]):
        cv2.imwrite(os.path.join(out_dir, "val", "defect", os.path.basename(r["crop_file"])),
                    tight_crop_bearing(cv2.imread(os.path.join(ds, r["crop_file"])), tight_sz), [int(cv2.IMWRITE_JPEG_QUALITY), 96])

    proj = os.path.join(ds, "final_model")
    model = YOLO("yolov8s-cls.pt")
    model.train(
        data=out_dir,
        epochs=26,
        imgsz=224,
        batch=32,
        device=0 if torch.cuda.is_available() else "cpu",
        project=proj,
        name="yolov8s_cls_607_v3",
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

    wdir = os.path.join(proj, "yolov8s_cls_607_v3", "weights")
    final_pt = os.path.join(wdir, "bearing_defect_v8s_v3_224.pt")
    shutil.copy2(os.path.join(wdir, "last.pt"), final_pt)
    fm = YOLO(final_pt)
    def_idx = [k for k, v in fm.names.items() if v == "defect"][0]

    # Strictly evaluate UNSEEN holdout_real/ (h01..h16 + h17 normal!)
    hd = os.path.join(ds, "holdout_real")
    hrows = list(csv.DictReader(open(os.path.join(hd, "holdout_results.csv"), encoding="utf-8")))
    fm.predict(np.zeros((224, 224, 3), dtype=np.uint8), imgsz=224, verbose=False)
    def_ok = def_tot = norm_ok = norm_tot = 0
    print("\n=== V3 STRICTLY UNSEEN HOLDOUT CHECK ===")
    for r in hrows:
        tp = os.path.join(hd, "tight", os.path.basename(r["crop_file"]))
        sc = float(fm.predict(tp, imgsz=224, verbose=False)[0].probs.data[def_idx].item())
        gt = r["gt_label"]
        ok = (sc >= 0.50) if gt == "defect" else (sc < 0.50)
        if gt == "defect":
            def_tot += 1; def_ok += int(ok)
        else:
            norm_tot += 1; norm_ok += int(ok)
        print(f"  #{int(r['idx']):02d} {gt:6s} p(def)={sc:.4f} [{'PASS' if ok else 'FAIL'}]")

    # Also test robustness against simulated GAIN=64 noise on h17 normal (10 noisy copies!)
    h17 = cv2.imread(os.path.join(hd, "tight", "h17_normal_normal_0.05.jpg"))
    noisy_ps = []
    if h17 is not None:
        nrng = np.random.default_rng(7)
        for _ in range(10):
            nf = np.clip(h17.astype(np.float32) + nrng.normal(0.0, 5.0, h17.shape), 0, 255).astype(np.uint8)
            noisy_ps.append(float(fm.predict(nf, imgsz=224, verbose=False)[0].probs.data[def_idx].item()))
        print(f"SIM_GAIN64_NOISE_ON_NORM (10x, sigma=5): {[round(x,3) for x in noisy_ps]} max={max(noisy_ps):.3f} pass={sum(x<0.5 for x in noisy_ps)}/10")

    print(f"V3 HOLDOUT: defect={def_ok}/{def_tot} normal={norm_ok}/{norm_tot}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
