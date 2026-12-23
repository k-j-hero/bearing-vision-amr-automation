#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Live 2-stage blind holdout evaluator: OpenCV size + YOLOv8s-cls surface defect.

Grabs raw un-overlaid /snap/d435i frame from cam_preview_server.py, detects ALL bearings
in belt ROI (default picks rightmost near u_pick=982, or all with --all), runs tight-crop
YOLOv8s-cls inference on laptop GPU, logs to holdout_results.csv, and saves annotated crops.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import os
import sys
import time

import cv2
import numpy as np
from ultralytics import YOLO

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bearing_size_classifier import BearingSizeClassifier  # noqa: E402
from benchmark_tight_models import tight_crop_bearing  # noqa: E402
from collect_bearing_crops import DEFAULT_CALIB, DEFAULT_OUT, DEFAULT_URL, crop_square_padded, fetch_raw_frame  # noqa: E402

DEFAULT_PT = os.path.join(
    DEFAULT_OUT, "final_model", "yolov8s_cls_607_v2", "weights", "bearing_defect_v8s_v2_224.pt"
)
CSV_COLS = [
    "idx", "gt_label", "pred_label", "correct", "p_defect", "thr",
    "part_type", "diam_mm", "u", "v", "infer_ms", "crop_file", "timestamp",
]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--gt", default="defect", choices=["defect", "normal"])
    ap.add_argument("--thr", type=float, default=0.50)
    ap.add_argument("--pt", default=DEFAULT_PT)
    ap.add_argument("--url", default=DEFAULT_URL)
    ap.add_argument("--calib", default=DEFAULT_CALIB)
    ap.add_argument("--out", default=os.path.join(DEFAULT_OUT, "holdout_real"))
    ap.add_argument("--all", action="store_true", help="Evaluate every bearing on belt instead of rightmost")
    ap.add_argument("--oneshot", action="store_true")
    args = ap.parse_args()

    os.makedirs(os.path.join(args.out, "crops"), exist_ok=True)
    os.makedirs(os.path.join(args.out, "tight"), exist_ok=True)
    csv_path = os.path.join(args.out, "holdout_results.csv")

    clf = BearingSizeClassifier.from_calib_json(args.calib)
    model = YOLO(args.pt)
    def_idx = [k for k, v in model.names.items() if v == "defect"][0]
    # Warmup GPU once
    model.predict(np.zeros((224, 224, 3), dtype=np.uint8), imgsz=224, verbose=False)

    def next_idx() -> int:
        if not os.path.exists(csv_path):
            return 1
        with open(csv_path, encoding="utf-8") as f:
            return sum(1 for _ in csv.DictReader(f)) + 1

    def eval_once() -> None:
        img = fetch_raw_frame(args.url)
        dets = clf.detect_all(img, adaptive_thresh=True)
        if not dets:
            print("NO_BEARING_DETECTED (skipped)")
            return
        targets = dets if args.all else [dets[-1]]
        exists = os.path.exists(csv_path)
        for det in targets:
            idx = next_idx()
            crop160 = crop_square_padded(img, det["cx_outer"], det["cy_outer"], 160)
            tight = tight_crop_bearing(crop160, 112)
            t0 = time.monotonic()
            res = model.predict(tight, imgsz=224, verbose=False)[0]
            infer_ms = (time.monotonic() - t0) * 1000.0
            p_def = float(res.probs.data[def_idx].item())
            pred = "defect" if p_def >= args.thr else "normal"
            ok = int(pred == args.gt)

            fn = f"h{idx:02d}_{args.gt}_{pred}_{p_def:.2f}.jpg"
            crop_rel = os.path.join("crops", fn)
            cv2.imwrite(os.path.join(args.out, crop_rel), crop160, [int(cv2.IMWRITE_JPEG_QUALITY), 96])
            cv2.imwrite(os.path.join(args.out, "tight", fn), tight, [int(cv2.IMWRITE_JPEG_QUALITY), 96])

            row = {
                "idx": idx, "gt_label": args.gt, "pred_label": pred, "correct": ok,
                "p_defect": round(p_def, 4), "thr": args.thr,
                "part_type": det["part_type"], "diam_mm": round(det["diam_mm"], 2),
                "u": round(det["u"], 1), "v": round(det["v"], 1),
                "infer_ms": round(infer_ms, 2), "crop_file": crop_rel,
                "timestamp": dt.datetime.now().isoformat(timespec="seconds"),
            }
            with open(csv_path, "a", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=CSV_COLS)
                if not exists:
                    w.writeheader()
                    exists = True
                w.writerow(row)

            # Running score summary
            all_rows = list(csv.DictReader(open(csv_path, encoding="utf-8")))
            gt_rows = [r for r in all_rows if r["gt_label"] == args.gt]
            gt_ok = sum(int(r["correct"]) for r in gt_rows)
            tag = "PASS" if ok else "FAIL"
            print(
                f"[#{idx:02d} {args.gt}] {det['part_type']} {det['diam_mm']:5.2f}mm u={det['u']:6.1f} v={det['v']:5.1f} "
                f"| p(def)={p_def:.4f} -> {pred.upper():6s} [{tag}] ({infer_ms:.1f}ms) "
                f"| 누적({args.gt}): {gt_ok}/{len(gt_rows)}",
                flush=True,
            )

    if args.oneshot:
        eval_once()
        return 0

    print(f"Live blind holdout ready -> gt={args.gt} thr={args.thr} model={args.pt}")
    print("Enter: capture & score | 'n': switch to normal | 'd': switch to defect | 'q': quit")
    while True:
        cmd = input(f"[{args.gt}] > ").strip().lower()
        if cmd in ("q", "quit"):
            break
        if cmd == "n":
            args.gt = "normal"
            continue
        if cmd == "d":
            args.gt = "defect"
            continue
        eval_once()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
