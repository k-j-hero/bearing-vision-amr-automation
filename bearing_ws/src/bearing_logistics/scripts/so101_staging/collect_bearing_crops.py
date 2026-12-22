#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Capture raw D435i conveyor frames and auto-crop ALL visible bearings.

Pulls raw un-overlaid 1280x720 frames from cam_preview_server.py (/snap/d435i),
detects every bearing inside the belt ROI using adaptive background-relative
thresholding, and saves:
  - <out>/raw/<session>.jpg             : raw 1280x720 frame (JPEG q=96)
  - <out>/crops/<label>/<session>_bN.jpg: native-res square ROI crop (default 160x160)
  - <out>/debug/<session>.jpg           : annotated overview with IDs, u, diam_mm
  - <out>/manifest.csv                  : metadata log for leak-free splits

Default output directory sits under logs/dev/ (gitignored per AGENTS.md §6.7).
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import sys
import urllib.request

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bearing_size_classifier import BearingSizeClassifier, DEFAULT_BELT_POLY  # noqa: E402

REPO_ROOT = os.path.normpath(os.path.join(HERE, "..", "..", "..", "..", ".."))
DEFAULT_OUT = os.path.join(REPO_ROOT, "logs", "dev", "bearing_dataset_20261222")
DEFAULT_CALIB = os.path.join(
    REPO_ROOT, "bearing_ws", "src", "bearing_logistics", "config", "d435i_belt_calib_real.json"
)
DEFAULT_URL = "http://127.0.0.1:8088"

MANIFEST_COLS = [
    "crop_file", "raw_file", "session_id", "label", "bearing_idx",
    "u", "v", "ell_maj_px", "ell_min_px", "diam_mm", "part_type",
    "circ", "glare", "frame_mean", "bin_thr", "exp", "gain", "wb", "timestamp",
]


def fetch_raw_frame(base_url: str) -> np.ndarray:
    with urllib.request.urlopen(f"{base_url.rstrip('/')}/snap/d435i", timeout=5) as r:
        data = r.read()
    arr = np.frombuffer(data, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError("Failed to decode JPEG from /snap/d435i")
    return img


def fetch_stats(base_url: str) -> dict:
    try:
        with urllib.request.urlopen(f"{base_url.rstrip('/')}/api/stats", timeout=3) as r:
            return json.loads(r.read().decode("utf-8")).get("d435i_rgb", {})
    except Exception:
        return {}


def crop_square_padded(img: np.ndarray, cx: float, cy: float, size: int) -> np.ndarray:
    """Extract native-resolution square crop centered at (cx, cy) with border pad if needed."""
    h, w = img.shape[:2]
    half = size // 2
    x0, y0 = int(round(cx)) - half, int(round(cy)) - half
    x1, y1 = x0 + size, y0 + size

    pad_l = max(0, -x0)
    pad_t = max(0, -y0)
    pad_r = max(0, x1 - w)
    pad_b = max(0, y1 - h)

    sx0, sy0 = max(0, x0), max(0, y0)
    sx1, sy1 = min(w, x1), min(h, y1)
    patch = img[sy0:sy1, sx0:sx1]
    if pad_l or pad_t or pad_r or pad_b:
        patch = cv2.copyMakeBorder(patch, pad_t, pad_b, pad_l, pad_r, cv2.BORDER_REPLICATE)
    return patch


def append_manifest(path: str, rows: list[dict]) -> None:
    exists = os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=MANIFEST_COLS)
        if not exists:
            w.writeheader()
        w.writerows(rows)


def capture_once(
    clf: BearingSizeClassifier,
    base_url: str,
    out_dir: str,
    label: str,
    session_id: str,
    crop_size: int,
    adaptive: bool,
) -> tuple[int, str]:
    img = fetch_raw_frame(base_url)
    st = fetch_stats(base_url)
    dets = clf.detect_all(img, adaptive_thresh=adaptive)
    frame_mean = float(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).mean())
    ts = dt.datetime.now().isoformat(timespec="seconds")

    raw_dir = os.path.join(out_dir, "raw")
    dbg_dir = os.path.join(out_dir, "debug")
    crop_dir = os.path.join(out_dir, "crops", label)
    for d in (raw_dir, dbg_dir, crop_dir):
        os.makedirs(d, exist_ok=True)

    raw_rel = os.path.join("raw", f"{session_id}.jpg")
    cv2.imwrite(os.path.join(out_dir, raw_rel), img, [int(cv2.IMWRITE_JPEG_QUALITY), 96])

    dbg = img.copy()
    cv2.polylines(dbg, [DEFAULT_BELT_POLY], True, (255, 255, 0), 2)
    rows: list[dict] = []
    half = crop_size // 2
    for idx, det in enumerate(dets):
        crop = crop_square_padded(img, det["cx_outer"], det["cy_outer"], crop_size)
        crop_rel = os.path.join("crops", label, f"{session_id}_b{idx:02d}.jpg")
        cv2.imwrite(os.path.join(out_dir, crop_rel), crop, [int(cv2.IMWRITE_JPEG_QUALITY), 96])

        # Draw debug annotation only on debug image (never on raw/crop)
        cx_i, cy_i = int(round(det["cx_outer"])), int(round(det["cy_outer"]))
        cv2.rectangle(dbg, (cx_i - half, cy_i - half), (cx_i + half, cy_i + half), (0, 220, 0), 2)
        cv2.ellipse(
            dbg,
            ((det["cx_outer"], det["cy_outer"]), (det["ell_w_px"], det["ell_h_px"]), det["ell_angle_deg"]),
            (0, 140, 255), 1,
        )
        txt = f"b{idx:02d} {det['part_type']} {det['diam_mm']:.2f}mm"
        cv2.putText(dbg, txt, (cx_i - half, max(24, cy_i - half - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 120), 2)

        rows.append({
            "crop_file": crop_rel,
            "raw_file": raw_rel,
            "session_id": session_id,
            "label": label,
            "bearing_idx": idx,
            "u": round(det["u"], 2),
            "v": round(det["v"], 2),
            "ell_maj_px": round(det["ell_maj_px"], 2),
            "ell_min_px": round(det["ell_min_px"], 2),
            "diam_mm": round(det["diam_mm"], 2),
            "part_type": det["part_type"],
            "circ": round(det["circ"], 3),
            "glare": round(det["glare"], 4),
            "frame_mean": round(frame_mean, 1),
            "bin_thr": det["bin_thr"],
            "exp": st.get("exp", ""),
            "gain": st.get("gain", ""),
            "wb": st.get("wb", ""),
            "timestamp": ts,
        })

    thr_info = dets[0]["bin_thr"] if dets else "-"
    cv2.putText(
        dbg,
        f"{session_id} | label={label} | n={len(dets)} | mean={frame_mean:.1f} | thr={thr_info} | exp={st.get('exp','-')}",
        (20, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 255, 255), 2,
    )
    dbg_path = os.path.join(dbg_dir, f"{session_id}.jpg")
    cv2.imwrite(dbg_path, dbg, [int(cv2.IMWRITE_JPEG_QUALITY), 90])

    if rows:
        append_manifest(os.path.join(out_dir, "manifest.csv"), rows)

    print(f"[{session_id}] label={label} detected={len(dets)} mean={frame_mean:.1f} thr={thr_info} exp={st.get('exp','-')} gain={st.get('gain','-')}")
    for r in rows:
        print(f"  -> b{r['bearing_idx']:02d} {r['part_type']:5s} OD={r['diam_mm']:5.2f}mm u={r['u']:6.1f} v={r['v']:5.1f} circ={r['circ']:.3f} saved={r['crop_file']}")
    return len(dets), dbg_path


def main() -> int:
    ap = argparse.ArgumentParser(description="Capture raw D435i frames and auto-crop bearings")
    ap.add_argument("--url", default=DEFAULT_URL)
    ap.add_argument("--calib", default=DEFAULT_CALIB)
    ap.add_argument("--out", default=DEFAULT_OUT)
    ap.add_argument("--label", default="normal", help="Class/group label (e.g. normal, defect, raw)")
    ap.add_argument("--session", default="", help="Optional session name prefix")
    ap.add_argument("--crop-size", type=int, default=160)
    ap.add_argument("--fixed-thr", action="store_true", help="Disable adaptive belt threshold")
    ap.add_argument("--oneshot", action="store_true", help="Capture once and exit")
    args = ap.parse_args()

    clf = BearingSizeClassifier.from_calib_json(args.calib)
    adaptive = not args.fixed_thr

    if args.oneshot:
        stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        sid = args.session or f"{args.label}_{stamp}"
        n, dbg_path = capture_once(clf, args.url, args.out, args.label, sid, args.crop_size, adaptive)
        print(f"DEBUG_IMG={dbg_path} CROPS={n}")
        return 0

    shot = 1
    print(f"Interactive capture ready -> out={args.out} label={args.label} crop={args.crop_size}px adaptive={adaptive}")
    print("Enter: capture | 'l <label>': change label | 'q': quit")
    cur_label = args.label
    while True:
        cmd = input(f"[shot {shot:03d} | {cur_label}] > ").strip()
        if cmd.lower() in ("q", "quit", "exit"):
            break
        if cmd.startswith("l ") and len(cmd.split(maxsplit=1)) == 2:
            cur_label = cmd.split(maxsplit=1)[1].strip()
            print(f"Label changed -> {cur_label}")
            continue
        stamp = dt.datetime.now().strftime("%H%M%S")
        sid = f"{cur_label}_{shot:03d}_{stamp}"
        capture_once(clf, args.url, args.out, cur_label, sid, args.crop_size, adaptive)
        shot += 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
