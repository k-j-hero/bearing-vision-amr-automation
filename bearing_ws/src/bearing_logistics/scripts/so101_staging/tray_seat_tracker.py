#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Occlusion-immune (latched) 12-pocket overhead tray occupancy tracker.

Uses ArUco DICT_4X4_50 id=0 anchor + calibrated homography (overhead_tray_calib_real.json)
and compares every pocket against a real EMPTY tray reference image (plus brightness/blob
occlusion guards for black SO-101 arm, white Dobot arm, or hands).

Latching state machine per pocket (SLOT_A_P0..P5, SLOT_B_P0..P5):
  - EMPTY  -> LOADED : requires `confirm_frames` consecutive OCCUPIED observations
                       (passing arms/shadows never falsely mark a pocket loaded)
  - LOADED -> LOADED : stays LOADED even when OCCLUDED by arms/hands/glare/shadows!
  - LOADED -> EMPTY  : ONLY via explicit reset_slot("SLOT_A"|"SLOT_B") or reset_all()
                       (triggered when Dobot swaps a full tray for an empty tray).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import urllib.request
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.normpath(os.path.join(HERE, "..", "..", "..", "..", ".."))
DEFAULT_CALIB = os.path.join(
    REPO_ROOT, "bearing_ws", "src", "bearing_logistics", "config", "overhead_tray_calib_real.json"
)
DEFAULT_REF_DIR = os.path.join(
    REPO_ROOT, "bearing_ws", "src", "bearing_logistics", "config", "tray_refs"
)
DEFAULT_TEST_OUT_DIR = os.path.join(REPO_ROOT, "logs", "dev", "tray_tracker_20261222")
DEFAULT_SNAP_URL = "http://127.0.0.1:8088/snap/overhead"

PATCH_R = 18  # 36x36 pocket ROI patch


@dataclass
class PocketState:
    name: str
    slot: str
    latched: str = "EMPTY"        # "EMPTY" | "LOADED"
    last_obs: str = "UNKNOWN"     # "EMPTY" | "OCCUPIED" | "OCCLUDED" | "UNKNOWN"
    occ_streak: int = 0
    sad_empty: float = 0.0
    ncc_empty: float = 1.0
    mean_gray: float = 0.0
    u_px: int = 0
    v_px: int = 0


def build_pocket_list() -> list[tuple[str, str, float, float]]:
    out: list[tuple[str, str, float, float]] = []
    for slot, y0 in (("SLOT_A", 0.0), ("SLOT_B", 140.0)):
        idx = 0
        for ry in (0.0, 54.0):
            for cx in (0.0, 35.0, 70.0):
                out.append((f"{slot}_P{idx}", slot, cx, y0 + ry))
                idx += 1
    return out


class TraySeatTracker:
    """Stateful latched 12-pocket occupancy tracker anchored on ArUco id=0."""

    def __init__(
        self,
        calib_path: str,
        empty_ref_path: str,
        confirm_frames: int = 3,
        sad_occ_min: float = 22.0,
        ncc_empty_min: float = 0.68,
        ncc_occ_max: float = 0.62,
        dark_occ_thr: float = 48.0,
        bright_occ_thr: float = 175.0,
    ) -> None:
        self.calib = json.load(open(calib_path, encoding="utf-8"))
        self.H = np.array(self.calib["H_cad_to_img"], dtype=np.float64)
        self.ax_ref, self.ay_ref = (float(v) for v in self.calib["aruco_ref_center_px"])
        self.aruco_id = int(self.calib.get("aruco_id", 0))
        self._det = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
            cv2.aruco.DetectorParameters(),
        )

        self.confirm_frames = int(max(1, confirm_frames))
        self.sad_occ_min = float(sad_occ_min)
        self.ncc_empty_min = float(ncc_empty_min)
        self.ncc_occ_max = float(ncc_occ_max)
        self.dark_occ_thr = float(dark_occ_thr)
        self.bright_occ_thr = float(bright_occ_thr)

        yy, xx = np.ogrid[-PATCH_R:PATCH_R, -PATCH_R:PATCH_R]
        dist = np.sqrt(xx * xx + yy * yy)
        self._ring_mask = (dist >= 7.0) & (dist <= 15.0)
        self._disk_mask = dist <= 15.0

        self.pocket_defs = build_pocket_list()
        self.states: dict[str, PocketState] = {
            name: PocketState(name=name, slot=slot) for name, slot, _, _ in self.pocket_defs
        }

        # Pre-extract EMPTY reference patches aligned to ArUco id=0
        empty_img = cv2.imread(empty_ref_path)
        if empty_img is None:
            raise FileNotFoundError(f"Empty tray reference image not found: {empty_ref_path}")
        self._empty_patches: dict[str, np.ndarray] = {}
        self._empty_means: dict[str, float] = {}
        self._empty_ring_stds: dict[str, float] = {}
        empty_gray = cv2.cvtColor(empty_img, cv2.COLOR_BGR2GRAY)
        shift = self._aruco_shift(empty_gray)
        if shift is None:
            raise RuntimeError("ArUco id=0 not found in empty tray reference image")
        dx, dy = shift
        for name, _, x_mm, y_mm in self.pocket_defs:
            u, v = self._project(x_mm, y_mm, dx, dy)
            patch = self._crop_patch(empty_gray, u, v)
            self._empty_patches[name] = patch
            self._empty_means[name] = float(patch[self._disk_mask].mean())
            self._empty_ring_stds[name] = float(patch[self._ring_mask].std())

    def _aruco_shift(self, gray: np.ndarray) -> tuple[float, float] | None:
        corners, ids, _ = self._det.detectMarkers(gray)
        if ids is None:
            return None
        flat = ids.ravel().tolist()
        if self.aruco_id not in flat:
            return None
        idx = flat.index(self.aruco_id)
        pt = corners[idx][0].mean(axis=0)
        return float(pt[0] - self.ax_ref), float(pt[1] - self.ay_ref)

    def _project(self, x_mm: float, y_mm: float, dx: float, dy: float) -> tuple[int, int]:
        vec = self.H @ np.array([x_mm, y_mm, 1.0], dtype=np.float64)
        return int(round(vec[0] / vec[2] + dx)), int(round(vec[1] / vec[2] + dy))

    def _crop_patch(self, gray: np.ndarray, u: int, v: int) -> np.ndarray:
        h, w = gray.shape[:2]
        x0, y0 = max(0, u - PATCH_R), max(0, v - PATCH_R)
        x1, y1 = min(w, u + PATCH_R), min(h, v + PATCH_R)
        p = gray[y0:y1, x0:x1]
        if p.shape != (2 * PATCH_R, 2 * PATCH_R):
            p = cv2.copyMakeBorder(
                p,
                max(0, PATCH_R - v), max(0, (v + PATCH_R) - h),
                max(0, PATCH_R - u), max(0, (u + PATCH_R) - w),
                cv2.BORDER_REPLICATE,
            )
        return p.astype(np.float32)

    def _classify_patch(self, name: str, patch: np.ndarray) -> tuple[str, float, float, float]:
        """Classify a single pocket patch as EMPTY | OCCUPIED | OCCLUDED."""
        ref = self._empty_patches[name]
        mean_val = float(patch[self._disk_mask].mean())
        sad = float(np.abs(patch[self._ring_mask] - ref[self._ring_mask]).mean())
        ncc = float(cv2.matchTemplate(patch, ref, cv2.TM_CCOEFF_NORMED)[0, 0])
        patch_std = float(patch[self._disk_mask].std())
        ref_mean = self._empty_means[name]

        # Guard 1: black SO-101 arm or white Dobot arm covering the pocket
        if mean_val < self.dark_occ_thr or mean_val > self.bright_occ_thr:
            return "OCCLUDED", sad, ncc, mean_val
        # Guard 2: smooth featureless object (hand, flat plastic arm casing)
        if patch_std < 11.0:
            return "OCCLUDED", sad, ncc, mean_val
        # Guard 3: large global brightness shift (shadow/reflection blanket across pocket)
        if abs(mean_val - ref_mean) > 48.0 and patch_std < 22.0:
            return "OCCLUDED", sad, ncc, mean_val

        if ncc >= self.ncc_empty_min and sad < self.sad_occ_min:
            return "EMPTY", sad, ncc, mean_val
        if sad >= self.sad_occ_min and ncc <= self.ncc_occ_max:
            return "OCCUPIED", sad, ncc, mean_val
        # Ambiguous zone -> treat conservatively as OCCLUDED (never flip latch on doubt!)
        return "OCCLUDED", sad, ncc, mean_val

    def update(self, img_bgr: np.ndarray) -> dict[str, Any]:
        """Process one raw frame and update latched pocket states."""
        gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
        shift = self._aruco_shift(gray)
        if shift is None:
            # Anchor marker occluded (arm/hand in frame) -> preserve ALL latched memory!
            for st in self.states.values():
                st.last_obs = "OCCLUDED"
                st.occ_streak = 0
            return self.summary(aruco_ok=False)

        dx, dy = shift
        for name, _, x_mm, y_mm in self.pocket_defs:
            st = self.states[name]
            u, v = self._project(x_mm, y_mm, dx, dy)
            st.u_px, st.v_px = u, v
            patch = self._crop_patch(gray, u, v)
            obs, sad, ncc, mean_val = self._classify_patch(name, patch)
            st.last_obs = obs
            st.sad_empty = sad
            st.ncc_empty = ncc
            st.mean_gray = mean_val

            if st.latched == "LOADED":
                # Memory rule: once LOADED, stay LOADED until explicit reset_slot()!
                continue

            if obs == "OCCUPIED":
                st.occ_streak += 1
                if st.occ_streak >= self.confirm_frames:
                    st.latched = "LOADED"
            else:
                st.occ_streak = 0

        return self.summary(aruco_ok=True)

    def reset_slot(self, slot: str) -> None:
        """Clear latched state for SLOT_A or SLOT_B when Dobot swaps a tray."""
        for st in self.states.values():
            if st.slot == slot:
                st.latched = "EMPTY"
                st.occ_streak = 0

    def reset_all(self) -> None:
        for st in self.states.values():
            st.latched = "EMPTY"
            st.occ_streak = 0

    def summary(self, aruco_ok: bool = True) -> dict[str, Any]:
        counts = {"SLOT_A": 0, "SLOT_B": 0}
        occluded = []
        pockets = {}
        for name, st in self.states.items():
            if st.latched == "LOADED":
                counts[st.slot] += 1
            if st.last_obs == "OCCLUDED":
                occluded.append(name)
            pockets[name] = {
                "latched": st.latched,
                "last_obs": st.last_obs,
                "streak": st.occ_streak,
                "sad": round(st.sad_empty, 1),
                "ncc": round(st.ncc_empty, 2),
                "mean": round(st.mean_gray, 1),
            }
        return {
            "aruco_ok": aruco_ok,
            "slot_a_loaded": counts["SLOT_A"],
            "slot_b_loaded": counts["SLOT_B"],
            "total_loaded": counts["SLOT_A"] + counts["SLOT_B"],
            "occluded": occluded,
            "pockets": pockets,
        }

    def draw_overlay(self, img_bgr: np.ndarray) -> np.ndarray:
        out = img_bgr.copy()
        s = self.summary()
        for name, st in self.states.items():
            if st.u_px <= 0:
                continue
            if st.latched == "LOADED":
                col = (0, 220, 0) if st.last_obs != "OCCLUDED" else (0, 210, 255)  # yellow=remembered while occluded
                lbl = f"{name[-2:]}:L" + ("*" if st.last_obs == "OCCLUDED" else "")
            else:
                col = (160, 160, 160) if st.last_obs == "EMPTY" else (0, 120, 255)
                lbl = f"{name[-2:]}:" + ("E" if st.last_obs == "EMPTY" else "?")
            cv2.circle(out, (st.u_px, st.v_px), PATCH_R, col, 2)
            cv2.putText(out, lbl, (st.u_px - 16, st.v_px - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.44, col, 1)
        hdr = f"A:{s['slot_a_loaded']}/6  B:{s['slot_b_loaded']}/6  TOTAL:{s['total_loaded']}/12  OCC:{len(s['occluded'])}"
        cv2.putText(out, hdr, (20, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        return out


def fetch_overhead(url: str) -> np.ndarray:
    data = urllib.request.urlopen(url, timeout=5).read()
    im = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    if im is None:
        raise RuntimeError("Failed to decode /snap/overhead JPEG")
    return im


def run_self_test(calib_path: str, empty_path: str, full_path: str, out_dir: str) -> int:
    os.makedirs(out_dir, exist_ok=True)
    im_e = cv2.imread(empty_path)
    im_f = cv2.imread(full_path)
    tr = TraySeatTracker(calib_path, empty_path, confirm_frames=3)

    # 1. Empty frame -> 0/12
    s1 = tr.update(im_e)
    assert s1["total_loaded"] == 0, f"Expected 0/12 on EMPTY, got {s1}"
    print(f"[1] EMPTY         : A={s1['slot_a_loaded']}/6 B={s1['slot_b_loaded']}/6 TOTAL={s1['total_loaded']}/12 PASS")

    # 2. 1-frame passing arm / full glitch -> still 0/12 (debounce!)
    s2 = tr.update(im_f)
    assert s2["total_loaded"] == 0, f"Expected debounce 0/12 after 1 frame, got {s2}"
    print(f"[2] 1-FRM DEBOUNCE: A={s2['slot_a_loaded']}/6 B={s2['slot_b_loaded']}/6 TOTAL={s2['total_loaded']}/12 PASS")

    # 3. 3 consecutive FULL frames -> 12/12 LOADED
    tr.update(im_f)
    s3 = tr.update(im_f)
    assert s3["total_loaded"] == 12, f"Expected 12/12 on FULL, got {s3}"
    print(f"[3] FULL (3-frame): A={s3['slot_a_loaded']}/6 B={s3['slot_b_loaded']}/6 TOTAL={s3['total_loaded']}/12 PASS")
    cv2.imwrite(os.path.join(out_dir, "TRACK_FULL_12.jpg"), tr.draw_overlay(im_f))

    # 4. Simulated BLACK SO-101 arm over SLOT_A + WHITE Dobot arm over SLOT_B -> MUST REMEMBER 12/12!
    im_occ = im_f.copy()
    cv2.rectangle(im_occ, (580, 235), (810, 415), (18, 18, 22), -1)     # black SO-101 arm over SLOT_A
    cv2.rectangle(im_occ, (580, 50), (790, 200), (235, 235, 238), -1)   # white Dobot arm over SLOT_B
    s4 = tr.update(im_occ)
    assert s4["total_loaded"] == 12 and len(s4["occluded"]) == 12, f"Occlusion test fail: {s4}"
    print(f"[4] BOTH OCCLUDED : A={s4['slot_a_loaded']}/6 B={s4['slot_b_loaded']}/6 TOTAL={s4['total_loaded']}/12 OCC={len(s4['occluded'])} PASS")
    cv2.imwrite(os.path.join(out_dir, "TRACK_OCCLUDED_REMEMBERED_12.jpg"), tr.draw_overlay(im_occ))

    # 5. Simulated ArUco id=0 covered -> MUST REMEMBER 12/12!
    im_no_aruco = im_f.copy()
    cv2.rectangle(im_no_aruco, (530, 420), (675, 560), (20, 20, 20), -1)
    s5 = tr.update(im_no_aruco)
    assert s5["total_loaded"] == 12 and not s5["aruco_ok"], f"ArUco loss test fail: {s5}"
    print(f"[5] ARUCO BLOCKED : A={s5['slot_a_loaded']}/6 B={s5['slot_b_loaded']}/6 TOTAL={s5['total_loaded']}/12 aruco_ok={s5['aruco_ok']} PASS")

    # 6. Empty tray swapped back in BEFORE reset_slot -> MUST STAY 12/12!
    s6 = tr.update(im_e)
    assert s6["total_loaded"] == 12, f"Latch clear fail: {s6}"
    print(f"[6] PRE-RESET E   : A={s6['slot_a_loaded']}/6 B={s6['slot_b_loaded']}/6 TOTAL={s6['total_loaded']}/12 PASS")

    # 7. Explicit reset_slot("SLOT_A") -> A=0/6, B=6/6!
    tr.reset_slot("SLOT_A")
    s7 = tr.update(im_e)
    assert s7["slot_a_loaded"] == 0 and s7["slot_b_loaded"] == 6, f"reset_slot fail: {s7}"
    print(f"[7] RESET SLOT_A  : A={s7['slot_a_loaded']}/6 B={s7['slot_b_loaded']}/6 TOTAL={s7['total_loaded']}/12 PASS")

    # 8. Real live empty->full transition on empty frame does not falsely trigger with occluded black arm
    tr.reset_all()
    im_arm_on_empty = im_e.copy()
    cv2.rectangle(im_arm_on_empty, (580, 235), (810, 415), (18, 18, 22), -1)
    for _ in range(5):
        s8 = tr.update(im_arm_on_empty)
    assert s8["total_loaded"] == 0, f"Arm on empty falsely latched loaded: {s8}"
    print(f"[8] ARM ON EMPTY  : A={s8['slot_a_loaded']}/6 B={s8['slot_b_loaded']}/6 TOTAL={s8['total_loaded']}/12 (0 false loads!) PASS")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Latched 12-pocket overhead tray tracker")
    ap.add_argument("--calib", default=DEFAULT_CALIB)
    ap.add_argument("--empty", default=os.path.join(DEFAULT_REF_DIR, "tray_empty_raw.jpg"))
    ap.add_argument("--full", default=os.path.join(DEFAULT_REF_DIR, "tray_full_raw.jpg"))
    ap.add_argument("--url", default=DEFAULT_SNAP_URL)
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--live-once", action="store_true")
    args = ap.parse_args()

    if args.self_test:
        return run_self_test(args.calib, args.empty, args.full, DEFAULT_TEST_OUT_DIR)

    tr = TraySeatTracker(args.calib, args.empty, confirm_frames=1 if args.live_once else 3)
    if args.live_once:
        im = fetch_overhead(args.url)
        s = tr.update(im)
        print(json.dumps(s, indent=2, ensure_ascii=False))
        return 0

    print("Use TraySeatTracker class or --self-test / --live-once.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
