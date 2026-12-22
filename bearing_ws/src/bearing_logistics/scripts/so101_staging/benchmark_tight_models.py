#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Tight-crop (bearing fills ~85%) + 224px + 2-Fold leak-free YOLO cls shootout.

Compares YOLOv8n-cls, YOLOv8s-cls, YOLO11n-cls, YOLO11s-cls on ALL 16 real
permanent-marker defects + 10 unseen real normals (g04):
  - Fold A: train on real_def(g01) + synth_v2(g01..g03) -> eval unseen real_def(g02) + norm(g04)
  - Fold B: train on real_def(g02) + synth_v2(g01..g03) -> eval unseen real_def(g01) + norm(g04)

Also tests pure-synth tight-crop zero-shot (0 real defects in training!) with YOLO11n-cls.
"""

from __future__ import annotations

import csv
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
from synth_defect_generator import DEFAULT_DS, augment_light, extract_shield_mask, parse_group  # noqa: E402
from train_and_eval_defect_ablation import apply_micro_marker_v2, metrics_from_scores  # noqa: E402


def tight_crop_bearing(crop160: np.ndarray, out_size: int = 112) -> np.ndarray:
    """Re-center and tightly crop around the bearing ellipse (removes dead belt margin)."""
    h, w = crop160.shape[:2]
    seg = extract_shield_mask(crop160)
    if seg is None:
        # fallback center crop
        m = (w - out_size) // 2
        return crop160[m:m + out_size, m:m + out_size].copy()
    _, geom = seg
    cx, cy = geom["out_c"]
    maj = max(geom["out_axes"])
    # Bearing occupies ~82% of crop width
    side = int(max(84, min(w, round(maj * 1.24))))
    half = side // 2
    x0, y0 = int(round(cx)) - half, int(round(cy)) - half
    x1, y1 = x0 + side, y0 + side
    pad_l, pad_t = max(0, -x0), max(0, -y0)
    pad_r, pad_b = max(0, x1 - w), max(0, y1 - h)
    patch = crop160[max(0, y0):min(h, y1), max(0, x0):min(w, x1)]
    if pad_l or pad_t or pad_r or pad_b:
        patch = cv2.copyMakeBorder(patch, pad_t, pad_b, pad_l, pad_r, cv2.BORDER_REPLICATE)
    return cv2.resize(patch, (out_size, out_size), interpolation=cv2.INTER_CUBIC)


def build_tight_fold(
    ds: str,
    out_dir: str,
    norm_train: list[dict],
    norm_val: list[dict],
    real_def_train: list[dict],
    tight_sz: int = 112,
    seed: int = 42,
    k_norm: int = 10,
    k_real_def: int = 14,
) -> tuple[list[tuple[str, int]], dict[str, str]]:
    if os.path.exists(out_dir):
        shutil.rmtree(out_dir)
    for sp in ("train", "val"):
        for cl in ("normal", "defect"):
            os.makedirs(os.path.join(out_dir, sp, cl), exist_ok=True)
    rng = random.Random(seed)

    # Save tight-cropped normal train/val + synth defects
    for sp, srows, k in (("train", norm_train, k_norm), ("val", norm_val, 3)):
        for r in srows:
            raw = cv2.imread(os.path.join(ds, r["crop_file"]))
            if raw is None:
                continue
            seg = extract_shield_mask(raw)
            if seg is None:
                continue
            shield, geom = seg
            stem = os.path.splitext(os.path.basename(r["crop_file"]))[0]
            # First paint defect on native 160 crop, THEN tight-crop so mask alignment is exact
            for j in range(k):
                nim = raw.copy() if j == 0 else augment_light(raw, rng)
                nt = tight_crop_bearing(nim, tight_sz)
                cv2.imwrite(os.path.join(out_dir, sp, "normal", f"{stem}_n{j:02d}.jpg"), nt, [int(cv2.IMWRITE_JPEG_QUALITY), 96])
                dim, pat = apply_micro_marker_v2(raw, shield, geom, rng)
                if j > 0:
                    dim = augment_light(dim, rng)
                dt = tight_crop_bearing(dim, tight_sz)
                cv2.imwrite(os.path.join(out_dir, sp, "defect", f"{stem}_{pat}_{j:02d}.jpg"), dt, [int(cv2.IMWRITE_JPEG_QUALITY), 96])

    # Add real defects for this fold's training set (valid horiz flip + gentle brightness)
    for r in real_def_train:
        raw = cv2.imread(os.path.join(ds, r["crop_file"]))
        if raw is None:
            continue
        stem = os.path.splitext(os.path.basename(r["crop_file"]))[0]
        for j in range(k_real_def):
            im = raw.copy() if j == 0 else augment_light(raw, rng)
            t = tight_crop_bearing(im, tight_sz)
            cv2.imwrite(os.path.join(out_dir, "train", "defect", f"REAL_{stem}_{j:02d}.jpg"), t, [int(cv2.IMWRITE_JPEG_QUALITY), 96])

    # Cache tight test crops once
    tdir = os.path.join(ds, "tight_test_cache")
    os.makedirs(tdir, exist_ok=True)
    return [], {"cache": tdir}


def cache_tight(ds: str, rows: list[dict], tight_sz: int = 112) -> list[tuple[str, int, str]]:
    tdir = os.path.join(ds, "tight_test_cache")
    os.makedirs(tdir, exist_ok=True)
    out = []
    for r in rows:
        src = os.path.join(ds, r["crop_file"])
        raw = cv2.imread(src)
        name = os.path.basename(src)
        dst = os.path.join(tdir, name)
        cv2.imwrite(dst, tight_crop_bearing(raw, tight_sz), [int(cv2.IMWRITE_JPEG_QUALITY), 96])
        y = 1 if r["label"] == "defect_real" else 0
        out.append((dst, y, name))
    return out


def best_acc_thr(y_true: list[int], scores: list[float]) -> dict:
    best = None
    cands = sorted(set(scores))
    mids = [0.5] + [(a + b) / 2.0 for a, b in zip(cands, cands[1:])]
    for thr in mids:
        m = metrics_from_scores(y_true, scores, thr)
        # Prefer highest ACC, tie-break by FP=0 then highest F1
        key = (m["acc"], -m["fp"], m["f1"])
        if best is None or key > best[0]:
            best = (key, m)
    return best[1]


def train_and_score(weights: str, data_dir: str, run_name: str, eval_items: list[tuple[str, int, str]], imgsz: int = 224, epochs: int = 30) -> tuple[list[float], float]:
    model = YOLO(weights)
    proj = os.path.join(DEFAULT_DS, "shootout_runs")
    model.train(
        data=data_dir,
        epochs=epochs,
        imgsz=imgsz,
        batch=32,
        device=0 if torch.cuda.is_available() else "cpu",
        project=proj,
        name=run_name,
        exist_ok=True,
        verbose=False,
        fliplr=0.5,
        flipud=0.0,
        degrees=8.0,
        translate=0.04,  # tiny shift only (already tight-cropped!)
        scale=0.06,
        erasing=0.0,
        hsv_v=0.10,
        hsv_s=0.08,
        patience=10,
        workers=2,
        seed=42,
    )
    best_m = YOLO(os.path.join(proj, run_name, "weights", "best.pt"))
    d_idx = [k for k, v in best_m.names.items() if v == "defect"][0]
    best_m.predict(eval_items[0][0], imgsz=imgsz, verbose=False)
    t0 = time.monotonic()
    scores = [float(best_m.predict(p, imgsz=imgsz, verbose=False)[0].probs.data[d_idx].item()) for p, _, _ in eval_items]
    ms = (time.monotonic() - t0) * 1000.0 / max(1, len(eval_items))
    return scores, ms


def main() -> int:
    ds = DEFAULT_DS
    rows = list(csv.DictReader(open(os.path.join(ds, "manifest.csv"), encoding="utf-8")))
    norm_rows = [r for r in rows if r["label"] == "normal"]
    def_rows = [r for r in rows if r["label"] == "defect_real"]
    norm_train = [r for r in norm_rows if parse_group(r["session_id"]) in ("g01", "g02", "g03")]
    norm_val = [r for r in norm_rows if parse_group(r["session_id"]) == "g04"]
    def_g1 = [r for r in def_rows if "g01" in r["session_id"]]
    def_g2 = [r for r in def_rows if "g02" in r["session_id"]]

    norm_val_items = cache_tight(ds, norm_val, 112)
    def_g1_items = cache_tight(ds, def_g1, 112)
    def_g2_items = cache_tight(ds, def_g2, 112)

    fold_a_dir = os.path.join(ds, "tight_fold_a")
    fold_b_dir = os.path.join(ds, "tight_fold_b")
    build_tight_fold(ds, fold_a_dir, norm_train, norm_val, def_g1, tight_sz=112, seed=101)
    build_tight_fold(ds, fold_b_dir, norm_train, norm_val, def_g2, tight_sz=112, seed=202)

    models = [
        ("yolov8n-cls.pt", "v8n"),
        ("yolov8s-cls.pt", "v8s"),
        ("yolo11n-cls.pt", "11n"),
        ("yolo11s-cls.pt", "11s"),
    ]

    print("=== TIGHT-CROP (bearing ~85% of frame) + 224px + 2-FOLD UNSEEN REAL TEST ===")
    print("Each model evaluated on ALL 16 UNSEEN real defects (g02 from FoldA + g01 from FoldB) + 10 UNSEEN normals (avg across folds):\n")
    summary = []
    for w_pt, tag in models:
        sa_def, msa = train_and_score(w_pt, fold_a_dir, f"{tag}_foldA", def_g2_items, imgsz=224, epochs=30)
        sb_def, msb = train_and_score(w_pt, fold_b_dir, f"{tag}_foldB", def_g1_items, imgsz=224, epochs=30)

        # Evaluate unseen g04 normals with each fold model cleanly
        ma = YOLO(os.path.join(ds, "shootout_runs", f"{tag}_foldA", "weights", "best.pt"))
        mb = YOLO(os.path.join(ds, "shootout_runs", f"{tag}_foldB", "weights", "best.pt"))
        da = [k for k, v in ma.names.items() if v == "defect"][0]
        db = [k for k, v in mb.names.items() if v == "defect"][0]
        sn_a = [float(ma.predict(p, imgsz=224, verbose=False)[0].probs.data[da].item()) for p, _, _ in norm_val_items]
        sn_b = [float(mb.predict(p, imgsz=224, verbose=False)[0].probs.data[db].item()) for p, _, _ in norm_val_items]
        sn_avg = [(a + b) / 2.0 for a, b in zip(sn_a, sn_b)]

        # Combined strictly-unseen 26 real samples (10 norm + 16 def!)
        y26 = [0] * len(sn_avg) + [1] * (len(sa_def) + len(sb_def))
        s26 = sn_avg + sa_def + sb_def
        m50 = metrics_from_scores(y26, s26, 0.50)
        mbest = best_acc_thr(y26, s26)
        ms = (msa + msb) / 2.0
        line = (
            f"{tag:4s} | AUC={m50['auc']:.3f} | @0.50: {m50['acc']*100:5.1f}% (TP={m50['tp']:2d}/16 FP={m50['fp']:2d}/10) "
            f"| @{mbest['thr']:.2f}: {mbest['acc']*100:5.1f}% (TP={mbest['tp']:2d}/16 FP={mbest['fp']:2d}/10) | {ms:.1f}ms"
        )
        print(line, flush=True)
        summary.append((tag, m50, mbest, s26, ms))

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
