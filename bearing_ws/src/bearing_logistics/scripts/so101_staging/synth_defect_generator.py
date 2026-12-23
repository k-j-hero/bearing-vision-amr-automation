#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Physically faithful 360-deg ellipse-masked permanent-marker defect synthesizer.

Why NOT rotate the whole crop?
  The D435i observes bearings at ~42 deg tilt, so rotating a crop rotates the
  perspective ellipse, side-wall shadow, and overhead lamp reflection unrealistically.
  Instead, we keep each REAL 607ZZ crop intact (authentic tilt & reflection!) and
  paint permanent-marker defects at random polar angles theta in [0, 2*pi) strictly
  inside the detected silver shield annulus (between outer rim and inner bore).

Leak-free split by physical bearing group (g01..g04):
  - train: g01, g02, g03 (15 physical bearings, 30 raw front/back crops)
  - val  : g04           (5 unseen physical bearings, 10 raw front/back crops)
  - Real marker bearings placed later go into test_real/ (NEVER touched by synth).
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import random

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.normpath(os.path.join(HERE, "..", "..", "..", "..", ".."))
DEFAULT_DS = os.path.join(REPO_ROOT, "logs", "dev", "bearing_dataset_20261222")


def extract_shield_mask(crop_bgr: np.ndarray) -> tuple[np.ndarray, dict] | None:
    """Segment the top metallic annulus (outer ellipse minus inner bore ellipse)."""
    h, w = crop_bgr.shape[:2]
    gray = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    # Use border pixels (dark belt) to compute robust local threshold
    border = np.concatenate([gray[:10, :].ravel(), gray[-10:, :].ravel(), gray[:, :10].ravel(), gray[:, -10:].ravel()])
    belt_med = float(np.median(border))
    thr = int(max(32, min(80, round(belt_med + 32.0))))
    _, bw = cv2.threshold(blur, thr, 255, cv2.THRESH_BINARY)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    bw = cv2.morphologyEx(bw, cv2.MORPH_OPEN, k)
    bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, k)

    cnts, hier = cv2.findContours(bw, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hier is None:
        return None

    # Pick contour closest to crop center with valid bearing area
    cx_img, cy_img = w / 2.0, h / 2.0
    best = None
    for i, c in enumerate(cnts):
        area = cv2.contourArea(c)
        if not (1500 <= area <= 15000) or hier[0][i][3] != -1 or len(c) < 5:
            continue
        (cx, cy), (ma, mb), ang = cv2.fitEllipse(c)
        dist = math.hypot(cx - cx_img, cy - cy_img)
        if best is None or dist < best[0]:
            best = (dist, i, c, (cx, cy), (ma, mb), ang)
    if best is None:
        return None

    _, idx, cnt, out_c, out_axes, out_ang = best
    outer = np.zeros((h, w), dtype=np.uint8)
    cv2.ellipse(outer, (out_c, (out_axes[0] * 0.94, out_axes[1] * 0.94), out_ang), 255, -1)

    hole_idx = hier[0][idx][2]
    inner = np.zeros((h, w), dtype=np.uint8)
    if hole_idx != -1 and cv2.contourArea(cnts[hole_idx]) > 150 and len(cnts[hole_idx]) >= 5:
        hc, haxes, hang = cv2.fitEllipse(cnts[hole_idx])
        # Keep the dark center bore excluded WITHOUT erasing the metallic inner race ring
        cv2.ellipse(inner, (hc, (haxes[0] * 0.98, haxes[1] * 0.98), hang), 255, -1)
    else:
        cv2.ellipse(inner, (out_c, (out_axes[0] * 0.36, out_axes[1] * 0.36), out_ang), 255, -1)

    shield = cv2.bitwise_and(outer, cv2.bitwise_not(inner))
    geom = {
        "out_c": out_c,
        "out_axes": out_axes,
        "out_ang": out_ang,
        "shield_px": int((shield > 0).sum()),
    }
    return shield, geom


def _sample_point_in_shield(shield_mask: np.ndarray, rng: random.Random) -> tuple[int, int]:
    ys, xs = np.nonzero(shield_mask)
    i = rng.randrange(len(xs))
    return int(xs[i]), int(ys[i])


def _ellipse_ring_point(geom: dict, theta: float, r_frac: float) -> tuple[int, int]:
    cx, cy = geom["out_c"]
    a = (geom["out_axes"][0] / 2.0) * r_frac
    b = (geom["out_axes"][1] / 2.0) * r_frac
    ang = math.radians(geom["out_ang"])
    lx = a * math.cos(theta)
    ly = b * math.sin(theta)
    px = cx + lx * math.cos(ang) - ly * math.sin(ang)
    py = cy + lx * math.sin(ang) + ly * math.cos(ang)
    return int(round(px)), int(round(py))


def apply_marker_defect(
    crop_bgr: np.ndarray,
    shield_mask: np.ndarray,
    geom: dict,
    rng: random.Random,
    pattern: str | None = None,
) -> tuple[np.ndarray, str]:
    """Composite a realistic permanent-marker defect onto the bearing shield."""
    h, w = crop_bgr.shape[:2]
    ink_mask = np.zeros((h, w), dtype=np.float32)

    if pattern is None:
        pattern = rng.choices(
            ["dot_small", "dot_med", "stroke_short", "arc_smudge", "double_dot"],
            weights=[0.22, 0.20, 0.24, 0.20, 0.14],
            k=1,
        )[0]

    # Sample polar angle uniformly over ALL 360 deg (Z-axis rotation invariance!)
    theta = rng.uniform(0.0, 2.0 * math.pi)
    r_frac = rng.uniform(0.56, 0.90)

    if pattern == "dot_small":
        p = _ellipse_ring_point(geom, theta, r_frac)
        rx = rng.uniform(2.0, 3.8)
        ry = rx * rng.uniform(0.65, 1.15)
        cv2.ellipse(ink_mask, p, (max(1, int(round(rx))), max(1, int(round(ry)))),
                    rng.uniform(0, 180), 0, 360, 1.0, -1)

    elif pattern == "dot_med":
        p = _ellipse_ring_point(geom, theta, r_frac)
        rx = rng.uniform(4.2, 7.5)
        ry = rx * rng.uniform(0.55, 1.10)
        cv2.ellipse(ink_mask, p, (int(round(rx)), int(round(ry))),
                    rng.uniform(0, 180), 0, 360, 1.0, -1)

    elif pattern == "stroke_short":
        r0 = rng.uniform(0.54, 0.78)
        r1 = min(0.92, r0 + rng.uniform(0.10, 0.28))
        dth = rng.uniform(-0.45, 0.45)
        p0 = _ellipse_ring_point(geom, theta, r0)
        p1 = _ellipse_ring_point(geom, theta + dth, r1)
        thick = rng.randint(2, 5)
        cv2.line(ink_mask, p0, p1, 1.0, thickness=thick, lineType=cv2.LINE_AA)

    elif pattern == "arc_smudge":
        span = rng.uniform(0.35, 1.05)
        n_seg = 10
        rf = rng.uniform(0.58, 0.86)
        pts = np.array(
            [_ellipse_ring_point(geom, theta + span * k / (n_seg - 1), rf + rng.uniform(-0.02, 0.02))
             for k in range(n_seg)],
            dtype=np.int32,
        )
        thick = rng.randint(3, 6)
        cv2.polylines(ink_mask, [pts], False, 1.0, thickness=thick, lineType=cv2.LINE_AA)

    elif pattern == "double_dot":
        for off in (0.0, rng.uniform(0.45, 2.2)):
            p = _ellipse_ring_point(geom, theta + off, rng.uniform(0.56, 0.88))
            rad = rng.uniform(2.0, 4.5)
            cv2.ellipse(ink_mask, p, (max(1, int(round(rad))), max(1, int(round(rad * rng.uniform(0.65, 1.1))))),
                        rng.uniform(0, 180), 0, 360, 1.0, -1)

    # Fallback if random point barely hit shield
    ink_mask *= (shield_mask > 0).astype(np.float32)
    if ink_mask.sum() < 4.0:
        px, py = _sample_point_in_shield(shield_mask, rng)
        cv2.circle(ink_mask, (px, py), rng.randint(3, 5), 1.0, -1)
        ink_mask *= (shield_mask > 0).astype(np.float32)

    # Soft optical blur mimicking D435i lens PSF + ink bleed
    sigma = rng.uniform(0.55, 1.35)
    ink_mask = cv2.GaussianBlur(ink_mask, (0, 0), sigmaX=sigma, sigmaY=sigma)
    ink_mask *= (shield_mask > 0).astype(np.float32)
    alpha = rng.uniform(0.60, 0.92)
    a_map = np.clip(ink_mask * alpha, 0.0, 0.95)[..., None]

    # Realistic permanent-marker tint (dark indigo/violet/charcoal with slight gloss)
    ink_b = rng.uniform(26.0, 62.0)
    ink_g = rng.uniform(16.0, 42.0)
    ink_r = rng.uniform(16.0, 40.0)
    ink_color = np.array([ink_b, ink_g, ink_r], dtype=np.float32).reshape(1, 1, 3)

    img_f = crop_bgr.astype(np.float32)
    # Mix multiplicative darkening (preserves metallic specular!) with slight tint
    tinted = 0.55 * ink_color + 0.45 * (img_f * rng.uniform(0.18, 0.38))
    out = img_f * (1.0 - a_map) + tinted * a_map
    return np.clip(out, 0, 255).astype(np.uint8), pattern


def augment_light(img: np.ndarray, rng: random.Random) -> np.ndarray:
    """Physically valid mild augmentation (horizontal flip + slight brightness/contrast)."""
    out = img
    if rng.random() < 0.5:
        out = cv2.flip(out, 1)  # left-right camera symmetry is physically valid!
    gain = rng.uniform(0.90, 1.12)
    bias = rng.uniform(-8.0, 8.0)
    out = np.clip(out.astype(np.float32) * gain + bias, 0, 255).astype(np.uint8)
    # Subtle sensor noise
    if rng.random() < 0.6:
        noise = np.random.default_rng(rng.randint(0, 1_000_000)).normal(0, rng.uniform(0.8, 2.2), out.shape)
        out = np.clip(out.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    return out


def parse_group(session_id: str) -> str:
    for g in ("g01", "g02", "g03", "g04"):
        if g in session_id:
            return g
    return "g00"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ds", default=DEFAULT_DS)
    ap.add_argument("--out", default="")
    ap.add_argument("--per-crop-train", type=int, default=8, help="Normal & defect samples per train raw crop")
    ap.add_argument("--per-crop-val", type=int, default=4, help="Normal & defect samples per val raw crop")
    ap.add_argument("--seed", type=int, default=20261222)
    args = ap.parse_args()

    out_dir = args.out or os.path.join(args.ds, "yolo_cls_synth_v1")
    rng = random.Random(args.seed)

    rows = [r for r in csv.DictReader(open(os.path.join(args.ds, "manifest.csv"), encoding="utf-8")) if r["label"] == "normal"]
    train_rows = [r for r in rows if parse_group(r["session_id"]) in ("g01", "g02", "g03")]
    val_rows = [r for r in rows if parse_group(r["session_id"]) == "g04"]
    print(f"Loaded normal crops: total={len(rows)} train_src={len(train_rows)} val_src={len(val_rows)}")

    for split in ("train", "val"):
        for cls in ("normal", "defect"):
            os.makedirs(os.path.join(out_dir, split, cls), exist_ok=True)

    counts = {("train", "normal"): 0, ("train", "defect"): 0, ("val", "normal"): 0, ("val", "defect"): 0}
    preview_tiles: list[np.ndarray] = []
    skipped = 0

    for split, srows, k in (("train", train_rows, args.per_crop_train), ("val", val_rows, args.per_crop_val)):
        for r in srows:
            src_p = os.path.join(args.ds, r["crop_file"])
            img = cv2.imread(src_p)
            if img is None:
                skipped += 1
                continue
            seg = extract_shield_mask(img)
            if seg is None:
                skipped += 1
                continue
            shield, geom = seg
            stem = os.path.splitext(os.path.basename(src_p))[0]

            for j in range(k):
                # Normal sample (j==0 keeps exact un-augmented crop!)
                norm_im = img.copy() if j == 0 else augment_light(img, rng)
                cv2.imwrite(
                    os.path.join(out_dir, split, "normal", f"{stem}_n{j:02d}.jpg"),
                    norm_im, [int(cv2.IMWRITE_JPEG_QUALITY), 95],
                )
                counts[(split, "normal")] += 1

                # Defect sample with 360-deg marker on REAL tilt & reflection
                def_im, pat = apply_marker_defect(img, shield, geom, rng)
                if j > 0:
                    def_im = augment_light(def_im, rng)
                cv2.imwrite(
                    os.path.join(out_dir, split, "defect", f"{stem}_{pat}_{j:02d}.jpg"),
                    def_im, [int(cv2.IMWRITE_JPEG_QUALITY), 95],
                )
                counts[(split, "defect")] += 1

                if split == "val" and j == 0 and len(preview_tiles) < 20:
                    pair = np.hstack([norm_im, def_im])
                    cv2.putText(pair, f"{pat}", (166, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 200), 1)
                    preview_tiles.append(pair)

    print(f"SYNTH_DONE out={out_dir} skipped={skipped}")
    for key, val in counts.items():
        print(f"  {key[0]:5s}/{key[1]:6s}: {val}")

    # Save visual preview grid (left=real normal, right=synth defect)
    if preview_tiles:
        cols = 2
        rcnt = int(math.ceil(len(preview_tiles) / cols))
        th, tw = preview_tiles[0].shape[:2]
        sheet = np.zeros((rcnt * th, cols * tw, 3), dtype=np.uint8)
        for i, tile in enumerate(preview_tiles):
            rr, cc = divmod(i, cols)
            sheet[rr * th:(rr + 1) * th, cc * tw:(cc + 1) * tw] = tile
        prev_p = os.path.join(args.ds, "SYNTH_PREVIEW_PAIRS.jpg")
        cv2.imwrite(prev_p, sheet, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        print("SAVED_PREVIEW", prev_p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
