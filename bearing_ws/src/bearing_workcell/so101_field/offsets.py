"""Estimate local translations relative to the saved reference. No motion output."""

import argparse
import json
from pathlib import Path

import cv2 as cv
import numpy as np

ROOT = Path(__file__).resolve().parent
ref = cv.imread(str(ROOT / "data/anchor.jpg"), 0)
cam = json.loads((ROOT / "data/camera50.json").read_text())
pose = np.array(cam["optical_pose_rvec_tvec_mm"])
R = cv.Rodrigues(pose[:3])[0]
eye = -R.T @ pose[3:]
f = cam["focal_px"]
K = np.array([[f, 0.0, 640.0], [0.0, f, 360.0], [0.0, 0.0, 1.0]])


def project(uv, z):
    ray = (
        np.r_[
            cv.undistortPoints(
                np.array(uv, float).reshape(1, 1, 2),
                K,
                np.array([cam["radial_k1"], 0.0, 0.0, 0.0, 0.0]),
            ).ravel(),
            1.0,
        ]
        @ R
    )
    return (eye + ray * (z - eye[2]) / ray[2])[:2]


def _match(gray, uv, size, search=16, threshold=0.76):
    x, y = map(int, uv)
    w, h = size
    tpl = ref[y - h : y + h, x - w : x + w]
    patch = gray[y - h - search : y + h + search, x - w - search : x + w + search]
    score = cv.matchTemplate(patch, tpl, cv.TM_CCOEFF_NORMED)
    _, peak, _, (u, v) = cv.minMaxLoc(score)
    if peak < threshold or min(u, v, 2 * search - u, 2 * search - v) < 1:
        raise ValueError(f"신뢰도 또는 검색 범위 초과 {uv}")

    def sub(a, b, c):
        return 0.5 * (a - c) / (a + c - 2 * b) if a + c < 2 * b - 1e-6 else 0.0

    du = sub(*score[v, u - 1 : u + 2])
    dv = sub(*score[v - 1 : v + 2, u])
    return np.array([u + du - search, v + dv - search])


def match(gray, uv, size, search=16, threshold=0.76):
    # Subpixel parabolic fits have a nonzero bias on asymmetric patches.
    return _match(gray, uv, size, search, threshold) - _match(ref, uv, size, search, threshold)


def measure(gray):
    if gray is None or gray.shape != (720, 1280):
        raise ValueError("기존 1280x720 탑뷰 필요")
    refshift = match(gray, (603, 489), (52, 52), threshold=0.94)
    if np.linalg.norm(refshift) > 3:
        raise ValueError("카메라 또는 기준 마커 위치 확인 필요")

    def translation(pts, size, z, min_ok, threshold=0.76):
        residuals = []
        for p in pts:
            try:
                shift = match(gray, p, size, threshold=threshold) - refshift
            except ValueError:
                continue
            residuals.append(project(np.asarray(p) + shift, z) - project(p, z))
        if len(residuals) < min_ok:
            raise ValueError(f"가림 또는 특징 부족 {pts[0]}")
        mid = np.median(residuals, axis=0)
        if np.max(np.linalg.norm(np.array(residuals) - mid, axis=1)) > 0.55:
            raise ValueError(f"회전이나 비일관 이동 감지 {pts[0]}")
        return mid

    base = translation([(918, 265), (1013, 329), (1042, 330)], (13, 9), 0, 2, 0.82)
    A = translation(
        [(621, 365), (684, 365), (746, 364), (623, 278), (684, 278), (746, 278)], (18, 17), 18, 3
    )
    B = translation([(629, 157), (683, 157), (631, 91), (685, 91), (740, 91)], (16, 16), 18, 3)
    bearing = translation([(991, 508)], (25, 25), 67, 1, 0.76)
    bore = translation([(991, 508)], (8, 8), 67, 1, 0.82)
    if np.linalg.norm(bore - bearing) > 0.40:
        raise ValueError("베어링 외곽과 내경 이동량 불일치")
    bearing = 0.5 * (bearing + bore)
    return {
        k: np.asarray(v).round(5).tolist()
        for k, v in {
            "base": base,
            "pick": bearing,
            "A": A,
            "B": B,
            "pick_relative": bearing - base,
            "A_relative": A - base,
            "B_relative": B - base,
        }.items()
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("frame", type=Path)
    args = ap.parse_args()
    result = measure(cv.imread(str(args.frame), 0))
    print(json.dumps({"mm": result, "hardware": "BLOCKED"}, indent=2))
