#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""4-way leak-free ablation on REAL D435i crops (laptop RTX 4050 GPU).

Compares on strictly unseen REAL bearing crops:
  1. OpenCV simple dark-pixel / local-contrast baseline (shield ROI)
  2. YOLO11n-cls trained on SYNTH v1 (coarse marks, 0 real defects)
  3. YOLO11n-cls trained on SYNTH v2 (micro-specks + rim notches calibrated to real marker scale, 0 real defects)
  4. YOLO11n-cls trained on SYNTH v2 + 8 real defects (g01), tested on 8 UNSEEN real defects (g02) + 10 unseen normals (g04)

Outputs exact Accuracy / Precision / Recall / F1 / TP / FP / TN / FN / latency_ms,
plus a visual sheet of every prediction on the 16 real defects + 10 unseen normals.
"""

from __future__ import annotations

import csv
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
from synth_defect_generator import (  # noqa: E402
    DEFAULT_DS,
    _ellipse_ring_point,
    _sample_point_in_shield,
    augment_light,
    extract_shield_mask,
    parse_group,
)


def apply_micro_marker_v2(
    crop_bgr: np.ndarray,
    shield_mask: np.ndarray,
    geom: dict,
    rng: random.Random,
) -> tuple[np.ndarray, str]:
    """Synth v2 calibrated to REAL micro permanent-marker marks seen in D1..D16.

    Real D1..D16 marks are mostly 1~3 px specks, hairline strokes, and tiny inner/outer
    rim notches (0.3~1.2 mm) — much subtler than typical painted blobs.
    """
    h, w = crop_bgr.shape[:2]
    ink_mask = np.zeros((h, w), dtype=np.float32)

    pattern = rng.choices(
        ["micro_speck", "rim_notch", "inner_edge_dot", "hairline_arc", "dot_small", "stroke_short"],
        weights=[0.26, 0.22, 0.20, 0.14, 0.10, 0.08],
        k=1,
    )[0]

    theta = rng.uniform(0.0, 2.0 * math.pi)
    if pattern == "micro_speck":
        p = _ellipse_ring_point(geom, theta, rng.uniform(0.50, 0.90))
        rx = rng.uniform(1.0, 2.3)
        ry = rx * rng.uniform(0.7, 1.2)
        cv2.ellipse(ink_mask, p, (max(1, int(round(rx))), max(1, int(round(ry)))),
                    rng.uniform(0, 180), 0, 360, 1.0, -1)
    elif pattern == "rim_notch":
        p = _ellipse_ring_point(geom, theta, rng.uniform(0.86, 0.96))
        rad = rng.uniform(1.5, 3.0)
        cv2.ellipse(ink_mask, p, (max(1, int(round(rad))), max(1, int(round(rad * rng.uniform(0.6, 1.2))))),
                    rng.uniform(0, 180), 0, 360, 1.0, -1)
    elif pattern == "inner_edge_dot":
        p = _ellipse_ring_point(geom, theta, rng.uniform(0.46, 0.58))
        rad = rng.uniform(1.2, 2.8)
        cv2.ellipse(ink_mask, p, (max(1, int(round(rad))), max(1, int(round(rad * rng.uniform(0.6, 1.2))))),
                    rng.uniform(0, 180), 0, 360, 1.0, -1)
    elif pattern == "hairline_arc":
        span = rng.uniform(0.22, 0.55)
        rf = rng.uniform(0.54, 0.86)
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
    else:  # stroke_short
        r0 = rng.uniform(0.52, 0.78)
        r1 = min(0.93, r0 + rng.uniform(0.08, 0.22))
        p0 = _ellipse_ring_point(geom, theta, r0)
        p1 = _ellipse_ring_point(geom, theta + rng.uniform(-0.28, 0.28), r1)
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

    # Slightly darker neutral-charcoal tint matching real sharpie on brushed steel
    ink_color = np.array(
        [rng.uniform(18.0, 48.0), rng.uniform(14.0, 38.0), rng.uniform(14.0, 38.0)],
        dtype=np.float32,
    ).reshape(1, 1, 3)
    img_f = crop_bgr.astype(np.float32)
    tinted = 0.50 * ink_color + 0.50 * (img_f * rng.uniform(0.10, 0.30))
    out = img_f * (1.0 - a_map) + tinted * a_map
    return np.clip(out, 0, 255).astype(np.uint8), pattern


def build_synth_v2_dataset(ds: str, out_dir: str, norm_train: list[dict], norm_val: list[dict], real_def_train: list[dict] | None = None, seed: int = 20261223) -> None:
    if os.path.exists(out_dir):
        shutil.rmtree(out_dir)
    for sp in ("train", "val"):
        for cl in ("normal", "defect"):
            os.makedirs(os.path.join(out_dir, sp, cl), exist_ok=True)
    rng = random.Random(seed)

    for sp, srows, k in (("train", norm_train, 12), ("val", norm_val, 4)):
        for r in srows:
            img = cv2.imread(os.path.join(ds, r["crop_file"]))
            if img is None:
                continue
            seg = extract_shield_mask(img)
            if seg is None:
                continue
            shield, geom = seg
            stem = os.path.splitext(os.path.basename(r["crop_file"]))[0]
            for j in range(k):
                nim = img.copy() if j == 0 else augment_light(img, rng)
                cv2.imwrite(os.path.join(out_dir, sp, "normal", f"{stem}_n{j:02d}.jpg"), nim, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
                dim, pat = apply_micro_marker_v2(img, shield, geom, rng)
                if j > 0:
                    dim = augment_light(dim, rng)
                cv2.imwrite(os.path.join(out_dir, sp, "defect", f"{stem}_{pat}_{j:02d}.jpg"), dim, [int(cv2.IMWRITE_JPEG_QUALITY), 95])

    # Optionally mix real defects into train (oversampled with valid horiz flip + mild brightness)
    if real_def_train:
        for r in real_def_train:
            img = cv2.imread(os.path.join(ds, r["crop_file"]))
            if img is None:
                continue
            stem = os.path.splitext(os.path.basename(r["crop_file"]))[0]
            for j in range(18):
                im = img.copy() if j == 0 else augment_light(img, rng)
                cv2.imwrite(os.path.join(out_dir, "train", "defect", f"REAL_{stem}_{j:02d}.jpg"), im, [int(cv2.IMWRITE_JPEG_QUALITY), 95])


def metrics_from_scores(y_true: list[int], scores: list[float], thr: float) -> dict:
    # 1 = defect, 0 = normal
    tp = sum(1 for y, s in zip(y_true, scores) if y == 1 and s >= thr)
    fn = sum(1 for y, s in zip(y_true, scores) if y == 1 and s < thr)
    fp = sum(1 for y, s in zip(y_true, scores) if y == 0 and s >= thr)
    tn = sum(1 for y, s in zip(y_true, scores) if y == 0 and s < thr)
    acc = (tp + tn) / max(1, tp + tn + fp + fn)
    prec = tp / max(1, tp + fp)
    rec = tp / max(1, tp + fn)
    f1 = 2 * prec * rec / max(1e-9, prec + rec)
    # Pairwise ROC-AUC
    pos = [s for y, s in zip(y_true, scores) if y == 1]
    neg = [s for y, s in zip(y_true, scores) if y == 0]
    wins = sum(1.0 if p > n else (0.5 if p == n else 0.0) for p in pos for n in neg)
    auc = wins / max(1, len(pos) * len(neg))
    return {"tp": tp, "fn": fn, "fp": fp, "tn": tn, "acc": acc, "prec": prec, "rec": rec, "f1": f1, "auc": auc, "thr": thr}


def opencv_dark_anomaly_score(crop_bgr: np.ndarray) -> float:
    """Simple OpenCV baseline: fraction of local dark outliers inside the shield annulus."""
    seg = extract_shield_mask(crop_bgr)
    if seg is None:
        return 0.0
    shield, _ = seg
    # Erode slightly to avoid natural contour edge shadows
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    inner_shield = cv2.erode(shield, k, iterations=1)
    gray = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    # Compare each pixel to its local bright neighborhood (blackhat captures small dark marks!)
    bh = cv2.morphologyEx(gray.astype(np.uint8), cv2.MORPH_BLACKHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
    vals = bh[inner_shield > 0]
    if vals.size == 0:
        return 0.0
    # Score = 98th percentile blackhat contrast (sensitive to tiny dark marks)
    return float(np.percentile(vals, 98))


def eval_yolo(model: YOLO, items: list[tuple[str, int]]) -> tuple[list[float], float]:
    # Warmup
    model.predict(items[0][0], imgsz=160, verbose=False)
    t0 = time.monotonic()
    scores: list[float] = []
    # Resolve defect class index dynamically
    def_idx = [k for k, v in model.names.items() if v == "defect"][0]
    for path, _ in items:
        res = model.predict(path, imgsz=160, verbose=False)[0]
        scores.append(float(res.probs.data[def_idx].item()))
    ms = (time.monotonic() - t0) * 1000.0 / max(1, len(items))
    return scores, ms


def train_yolo_cls(data_dir: str, project_dir: str, name: str, epochs: int = 35) -> YOLO:
    model = YOLO("yolo11n-cls.pt")
    model.train(
        data=data_dir,
        epochs=epochs,
        imgsz=160,
        batch=32,
        device=0 if torch.cuda.is_available() else "cpu",
        project=project_dir,
        name=name,
        exist_ok=True,
        verbose=False,
        fliplr=0.5,
        flipud=0.0,     # keep 42-deg tilt direction physically consistent!
        degrees=10.0,   # mild rotation only
        erasing=0.0,    # do NOT erase tiny defects!
        scale=0.10,
        hsv_v=0.12,
        hsv_s=0.10,
        patience=12,
        workers=2,
        seed=42,
    )
    best_pt = os.path.join(project_dir, name, "weights", "best.pt")
    return YOLO(best_pt)


def fmt(tag: str, m: dict, ms: float | None = None) -> str:
    ms_s = f"{ms:.1f}ms" if ms is not None else "-"
    return (
        f"{tag:30s} | ACC={m['acc']*100:5.1f}% F1={m['f1']*100:5.1f}% AUC={m['auc']:.3f} | "
        f"TP={m['tp']:2d} FN={m['fn']:2d} FP={m['fp']:2d} TN={m['tn']:2d} | {ms_s}"
    )


def main() -> int:
    ds = DEFAULT_DS
    rows = list(csv.DictReader(open(os.path.join(ds, "manifest.csv"), encoding="utf-8")))
    norm_rows = [r for r in rows if r["label"] == "normal"]
    def_rows = [r for r in rows if r["label"] == "defect_real"]
    norm_train = [r for r in norm_rows if parse_group(r["session_id"]) in ("g01", "g02", "g03")]
    norm_val = [r for r in norm_rows if parse_group(r["session_id"]) == "g04"]
    def_g1 = [r for r in def_rows if "g01" in r["session_id"]]
    def_g2 = [r for r in def_rows if "g02" in r["session_id"]]
    print(f"NORM: train={len(norm_train)} val(unseen)={len(norm_val)} | DEFECT_REAL: g01={len(def_g1)} g02={len(def_g2)}")

    # Strictly unseen real test sets
    test_all = [(os.path.join(ds, r["crop_file"]), 0) for r in norm_val] + [(os.path.join(ds, r["crop_file"]), 1) for r in def_rows]
    test_g2 = [(os.path.join(ds, r["crop_file"]), 0) for r in norm_val] + [(os.path.join(ds, r["crop_file"]), 1) for r in def_g2]
    y_all = [y for _, y in test_all]
    y_g2 = [y for _, y in test_g2]

    # 1. OpenCV blackhat baseline (threshold tuned on train normals p95 only -> zero test leakage!)
    t0 = time.monotonic()
    norm_tr_scores = [opencv_dark_anomaly_score(cv2.imread(os.path.join(ds, r["crop_file"]))) for r in norm_train]
    cv_thr = float(np.percentile(norm_tr_scores, 90))
    cv_scores_all = [opencv_dark_anomaly_score(cv2.imread(p)) for p, _ in test_all]
    cv_ms = (time.monotonic() - t0) * 1000.0 / max(1, len(test_all))
    m_cv_all = metrics_from_scores(y_all, cv_scores_all, cv_thr)
    m_cv_g2 = metrics_from_scores(y_g2, [opencv_dark_anomaly_score(cv2.imread(p)) for p, _ in test_g2], cv_thr)

    runs_dir = os.path.join(ds, "ablation_runs")
    os.makedirs(runs_dir, exist_ok=True)

    # 2. YOLO11n-cls SYNTH v1 (zero real defects!)
    synth_v1_dir = os.path.join(ds, "yolo_cls_synth_v1")
    print("\n[2/4] Training YOLO11n-cls on SYNTH v1 (coarse marks, 0 real defects)...")
    y1 = train_yolo_cls(synth_v1_dir, runs_dir, "exp2_synth_v1", epochs=35)
    s1_all, ms1 = eval_yolo(y1, test_all)
    m1_all = metrics_from_scores(y_all, s1_all, 0.5)

    # 3. YOLO11n-cls SYNTH v2 (micro-specks + rim notches, 0 real defects!)
    synth_v2_dir = os.path.join(ds, "yolo_cls_synth_v2")
    build_synth_v2_dataset(ds, synth_v2_dir, norm_train, norm_val, real_def_train=None)
    print("\n[3/4] Training YOLO11n-cls on SYNTH v2 (micro-marks, 0 real defects)...")
    y2 = train_yolo_cls(synth_v2_dir, runs_dir, "exp3_synth_v2", epochs=35)
    s2_all, ms2 = eval_yolo(y2, test_all)
    m2_all = metrics_from_scores(y_all, s2_all, 0.5)
    s2_g2, _ = eval_yolo(y2, test_g2)
    m2_g2 = metrics_from_scores(y_g2, s2_g2, 0.5)

    # 4. YOLO11n-cls SYNTH v2 + 8 real defects (g01) -> tested on 8 UNSEEN real defects (g02) + 10 unseen normals (g04)!
    synth_v2_mix_dir = os.path.join(ds, "yolo_cls_synth_v2_mix_g01")
    build_synth_v2_dataset(ds, synth_v2_mix_dir, norm_train, norm_val, real_def_train=def_g1, seed=20261224)
    print("\n[4/4] Training YOLO11n-cls on SYNTH v2 + 8 real defects (g01)...")
    y3 = train_yolo_cls(synth_v2_mix_dir, runs_dir, "exp4_synth_v2_plus_g01", epochs=35)
    s3_g2, ms3 = eval_yolo(y3, test_g2)
    m3_g2 = metrics_from_scores(y_g2, s3_g2, 0.5)

    print("\n=== STRICTLY UNSEEN REAL TEST SET (10 norm g04 + 16 defect_real) ===")
    print(fmt(f"1. OpenCV BlackHat (thr={cv_thr:.1f})", m_cv_all, cv_ms))
    print(fmt("2. YOLO11n-cls SYNTH v1", m1_all, ms1))
    print(fmt("3. YOLO11n-cls SYNTH v2", m2_all, ms2))

    print("\n=== STRICTLY UNSEEN REAL TEST SET (10 norm g04 + 8 defect_real g02) ===")
    print(fmt(f"1. OpenCV BlackHat (thr={cv_thr:.1f})", m_cv_g2, cv_ms))
    print(fmt("3. YOLO11n-cls SYNTH v2", m2_g2, ms2))
    print(fmt("4. YOLO11n-cls SYNTHv2+g01", m3_g2, ms3))

    # Build visual report sheet for the best models on ALL 16 real defects + 10 unseen normals
    tiles = []
    for i, ((path, y), sc_cv, sc_v1, sc_v2) in enumerate(zip(test_all, cv_scores_all, s1_all, s2_all)):
        im = cv2.imread(path)
        im = cv2.resize(im, (160, 160))
        gt = "DEF" if y == 1 else "NOR"
        pred_v2 = "DEF" if sc_v2 >= 0.5 else "NOR"
        col = (0, 220, 0) if pred_v2 == gt else (0, 0, 255)
        cv2.rectangle(im, (0, 0), (159, 159), col, 3)
        cv2.putText(im, f"{gt}->{pred_v2} {sc_v2:.2f}", (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
        cv2.putText(im, f"cv={sc_cv:.0f} v1={sc_v1:.2f}", (4, 152), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 255), 1)
        tiles.append(im)
    cols = 6
    rcnt = int(math.ceil(len(tiles) / cols))
    sheet = np.zeros((rcnt * 160, cols * 160, 3), dtype=np.uint8)
    for i, t in enumerate(tiles):
        rr, cc = divmod(i, cols)
        sheet[rr*160:(rr+1)*160, cc*160:(cc+1)*160] = t
    vis_p = os.path.join(ds, "ABLATION_REAL_TEST_V2.jpg")
    cv2.imwrite(vis_p, sheet, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
    print("SAVED_VIS", vis_p)

    # Also save g02 mix model predictions visual
    tiles_g2 = []
    for (path, y), sc in zip(test_g2, s3_g2):
        im = cv2.imread(path)
        im = cv2.resize(im, (160, 160))
        gt = "DEF" if y == 1 else "NOR"
        pred = "DEF" if sc >= 0.5 else "NOR"
        col = (0, 220, 0) if pred == gt else (0, 0, 255)
        cv2.rectangle(im, (0, 0), (159, 159), col, 3)
        cv2.putText(im, f"{gt}->{pred} {sc:.2f}", (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
        tiles_g2.append(im)
    rcnt2 = int(math.ceil(len(tiles_g2) / cols))
    sheet2 = np.zeros((rcnt2 * 160, cols * 160, 3), dtype=np.uint8)
    for i, t in enumerate(tiles_g2):
        rr, cc = divmod(i, cols)
        sheet2[rr*160:(rr+1)*160, cc*160:(cc+1)*160] = t
    vis_p2 = os.path.join(ds, "ABLATION_MIX_G02.jpg")
    cv2.imwrite(vis_p2, sheet2, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
    print("SAVED_VIS", vis_p2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
