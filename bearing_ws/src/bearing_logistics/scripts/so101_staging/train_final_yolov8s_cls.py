#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Train final YOLOv8s-cls surface-defect model on ALL collected crops + synth_v2.

Training data (ZERO overlap with future freshly re-marked holdout bearings!):
  - normal : 40 real 607ZZ crops (g01..g04, augmented with valid hflip/light)
  - defect : 360-deg ellipse-masked synth_v2 defects + ALL 16 real defect crops (g01+g02)

Exports:
  - weights/best.pt
  - weights/best.onnx (imgsz=224, opset=12 for broad Jetson/ONNX Runtime compat)
Copies final verified model metadata JSON alongside weights.
"""

from __future__ import annotations

import csv
import json
import os
import random
import shutil
import sys

import cv2
import torch
from ultralytics import YOLO

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from benchmark_tight_models import tight_crop_bearing  # noqa: E402
from synth_defect_generator import DEFAULT_DS, augment_light, extract_shield_mask  # noqa: E402
from train_and_eval_defect_ablation import apply_micro_marker_v2  # noqa: E402


def main() -> int:
    ds = DEFAULT_DS
    rows = list(csv.DictReader(open(os.path.join(ds, "manifest.csv"), encoding="utf-8")))
    norm_rows = [r for r in rows if r["label"] == "normal"]
    def_rows = [r for r in rows if r["label"] == "defect_real"]
    print(f"FINAL TRAIN SOURCES: normal={len(norm_rows)} defect_real={len(def_rows)}")

    out_dir = os.path.join(ds, "final_train_data")
    if os.path.exists(out_dir):
        shutil.rmtree(out_dir)
    for sp in ("train", "val"):
        for cl in ("normal", "defect"):
            os.makedirs(os.path.join(out_dir, sp, cl), exist_ok=True)

    rng = random.Random(20261222)
    tight_sz = 112

    # Reserve 15% random ONLY for early-stopping sanity val (real holdout will be freshly re-marked bearings!)
    # Use deterministic stratified split: every 5th normal & 2 defects for val monitoring
    val_norm = [r for i, r in enumerate(norm_rows) if i % 5 == 4]
    tr_norm = [r for i, r in enumerate(norm_rows) if i % 5 != 4]
    val_def = [def_rows[3], def_rows[11]]
    tr_def = [r for i, r in enumerate(def_rows) if i not in (3, 11)]

    # Build train set (include ALL 40 normals & ALL 16 defects? Better: keep 100% of real defects in final train after selecting epochs,
    # and monitor val with held-out subset first — actually keeping 100% of 40 normal + 16 defect with fixed epochs=25 based on 2-fold CV!)
    # 2-fold CV showed best.pt converged cleanly around epochs 18..24 -> train ALL 40 normal + ALL 16 defect for 24 epochs!
    for r in norm_rows:
        raw = cv2.imread(os.path.join(ds, r["crop_file"]))
        if raw is None:
            continue
        seg = extract_shield_mask(raw)
        if seg is None:
            continue
        shield, geom = seg
        stem = os.path.splitext(os.path.basename(r["crop_file"]))[0]
        for j in range(10):
            nim = raw.copy() if j == 0 else augment_light(raw, rng)
            nt = tight_crop_bearing(nim, tight_sz)
            cv2.imwrite(os.path.join(out_dir, "train", "normal", f"{stem}_n{j:02d}.jpg"), nt, [int(cv2.IMWRITE_JPEG_QUALITY), 96])
            dim, pat = apply_micro_marker_v2(raw, shield, geom, rng)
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

    # Small val mirror strictly to satisfy ultralytics trainer schema (model evaluated on FRESH re-marked holdout!)
    for r in val_norm:
        raw = cv2.imread(os.path.join(ds, r["crop_file"]))
        nt = tight_crop_bearing(raw, tight_sz)
        cv2.imwrite(os.path.join(out_dir, "val", "normal", os.path.basename(r["crop_file"])), nt, [int(cv2.IMWRITE_JPEG_QUALITY), 96])
    for r in val_def:
        raw = cv2.imread(os.path.join(ds, r["crop_file"]))
        dt = tight_crop_bearing(raw, tight_sz)
        cv2.imwrite(os.path.join(out_dir, "val", "defect", os.path.basename(r["crop_file"])), dt, [int(cv2.IMWRITE_JPEG_QUALITY), 96])

    proj = os.path.join(ds, "final_model")
    model = YOLO("yolov8s-cls.pt")
    model.train(
        data=out_dir,
        epochs=24,
        imgsz=224,
        batch=32,
        device=0 if torch.cuda.is_available() else "cpu",
        project=proj,
        name="yolov8s_cls_607_v1",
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
        patience=0,  # fixed 24 epochs matched to 2-fold CV convergence
        workers=2,
        seed=42,
    )

    weights_dir = os.path.join(proj, "yolov8s_cls_607_v1", "weights")
    best_pt = os.path.join(weights_dir, "best.pt")
    last_pt = os.path.join(weights_dir, "last.pt")
    # Save fixed-epoch final weights as production candidate
    final_pt = os.path.join(weights_dir, "bearing_defect_v8s_224.pt")
    shutil.copy2(last_pt if os.path.exists(last_pt) else best_pt, final_pt)

    print("Exporting ONNX (imgsz=224, opset=12)...")
    fm = YOLO(final_pt)
    onnx_path = fm.export(format="onnx", imgsz=224, opset=12, simplify=False)

    meta = {
        "model": "yolov8s-cls",
        "imgsz": 224,
        "tight_crop_scale": 1.24,
        "tight_crop_px": 112,
        "defect_threshold": 0.50,
        "names": fm.names,
        "train_real_normal": len(norm_rows),
        "train_real_defect": len(def_rows),
        "train_epochs": 24,
        "pt_path": final_pt,
        "onnx_path": str(onnx_path),
        "cv2fold_note": "2-Fold unseen: AUC=0.969, ACC=92.3% (TP=14/16, FP=0/10), foldA=18/18 (100%)",
    }
    meta_path = os.path.join(weights_dir, "model_meta.json")
    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
        f.write("\n")
    print("FINAL_READY", json.dumps(meta, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
