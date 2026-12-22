"""Jetson standalone A1 trial. scan is read-only. Only run can send goals."""

import argparse
import json
import sys
from functools import partial
from pathlib import Path

import cv2 as cv
import numpy as np

from alignment import check_box, corrected, load_cell, pocket_maps
from automatic import session
from jetson_bus import device
from live_vision import Camera, Tracker, acquire, find, patch
from offsets import ref
from so101 import (
    GUARD,
    ROOT,
    capture,
    distance,
    load,
    monitor,
    probe,
    require,
    sample,
    stable,
    teach,
    validate as validate_route,
)
from station import camera_ref, initialize


def locate(frame):
    """Coarse image survey only. No encoder targets or calibration from this result."""
    regions = load(ROOT / "cell.template.json")["regions"]

    def position(xy, size, radius, threshold):
        tpl = patch(ref, xy, size)
        score, delta = find(frame, tpl, xy, radius)
        require(score >= threshold, f"기준 불일치 {xy} ({score:.3f})")
        return np.array(xy) + delta - find(ref, tpl, xy)[1]

    marker = [603, 489]
    shift = position(marker, 52, 16, 0.94) - marker
    require(np.linalg.norm(shift) <= 3, "기준 마커 이동")
    a1 = regions["pockets"]["A1"]
    pocket = position(a1, 16, 12, 0.80)
    require(np.linalg.norm(pocket - a1 - shift) <= 1, "A1 위치 변경")
    src = regions["pick"]
    # Only the supply ring is smoothed. Keep marker and pocket tests on raw frames.
    source_ref = cv.GaussianBlur(ref, (7, 7), 1)
    source_frame = cv.GaussianBlur(frame, (7, 7), 1)
    size, radius = 25, 50
    tpl = patch(source_ref, src, size)
    scores = cv.matchTemplate(patch(source_frame, src, size + radius), tpl, cv.TM_CCOEFF_NORMED)
    _, peak, _, (u, v) = cv.minMaxLoc(scores)
    require(peak >= 0.80, "공급 베어링 미확인")
    cv.circle(scores, (u, v), size, -1, -1)
    require(scores.max() < 0.75, "공급 베어링 후보 중복")
    score, delta = find(source_frame, tpl, src, radius)
    require(score >= 0.80, "공급 위치 탐색 경계")
    outer = src + delta - find(source_ref, tpl, src)[1]
    # Match the bore near the same outer ring, even if the supply point moved.
    center = np.rint(outer).astype(int).tolist()
    bore = patch(source_ref, src, 8)
    score, delta = find(source_frame, bore, center, 5)
    inner = center + delta - find(source_ref, bore, src)[1]
    require(score >= 0.80 and np.linalg.norm(outer - inner) <= 0.55, "내경과 외곽 불일치")
    return np.array([(outer + inner) / 2, pocket])


def references(folder, cfg):
    require(all((folder / name).is_file() for name in ("empty.png", "full.png")),
            "A1 빈 상태와 안착 상태 기준 영상 필요")
    return Tracker(cv.imread(str(folder / "empty.png"), 0),
                   cv.imread(str(folder / "full.png"), 0), cfg)


def survey(image, tracker):
    # A seated part naturally obscures the empty-pocket template.
    if tracker is not None:
        try:
            obs = tracker.observe(image, "A1", "seated")
        except ValueError:
            pass
        else:
            shift = obs[6:8] + tracker.shift(image, "marker")
            return np.array([tracker.rois["pockets"]["A1"] + shift])
    return locate(image)


def scan(folder, cfg):
    tracker = references(folder, cfg) if (folder / "full.png").is_file() else None
    with Camera(cfg["camera"]) as camera:
        seq = camera.latest()[0]
        estimates = []
        for _ in range(3):
            seq, _, image = camera.next(seq)
            positions = survey(image, tracker)
            require(not estimates or positions.shape == estimates[0].shape,
                    "촬영 중 A1 상태 변경")
            estimates.append(positions)
    xy = np.median(estimates, axis=0)
    require(np.linalg.norm(estimates - xy, axis=2).max() <= cfg["stable_px"], "검출 위치 불안정")
    preview = cv.cvtColor(image, cv.COLOR_GRAY2BGR)
    print("탑뷰 3장 중앙값 · 영상 좌표만 표시")
    labels = ["PICK", "A1"] if len(xy) == 2 else ["A1 FULL"]
    if len(xy) == 1:
        print("공급 위치 비어 있음 · A1 점유 확인. 새 적재 시작 불가")
    for label, point in zip(labels, xy, strict=True):
        color = (0, 220, 255) if label == "PICK" else (90, 255, 80)
        x, y = np.rint(point).astype(int)
        text = f"{label} ({point[0]:.1f}, {point[1]:.1f})"
        print(text)
        cv.circle(preview, (x, y), 26, color, 2)
        cv.drawMarker(preview, (x, y), color, cv.MARKER_CROSS, 15, 1)
        cv.putText(preview, text, (x - 96, y + 54), cv.FONT_HERSHEY_SIMPLEX, 0.57, color, 2)
    require(cv.imwrite(str(folder / "preview.jpg"), preview), "표시 영상 저장 실패")
    return xy


def rehearse(folder, cfg):
    """Check a taught path against stationary feedback and live vision."""
    route_path = folder / "A1.json"
    require(route_path.is_file(), "A1.json 없음. teach로 경로를 먼저 저장하세요")
    route = load(route_path)
    margin = validate_route(route, "A1")
    try:
        pick_map, place_map = pocket_maps(load(folder / "maps.json"), "A1")
    except (OSError, KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"A1 집기·안착 보정표 확인 필요. {exc}") from exc
    check_box(route, pick_map, place_map)
    tracker = references(folder, cfg)
    start = route["segments"]["START"][0]
    with device() as bus, Camera(cfg["camera"]) as cam:
        require(distance(stable(bus, torque=0, guard=GUARD), start) <= 2,
                "교시한 START 자세와 현재 자세가 다릅니다")

        def watch():
            require(distance(sample(bus, torque=0, guard=GUARD), start) <= 2,
                    "관측 중 START 자세 이탈")

        v = acquire(cam, tracker, "A1", "before", watch, 10)
        pick, place = pick_map.apply(v[:2]), place_map.apply(v[2:4])
        corrected(route, pick, place)
    print(f"A1 무구동 리허설 통과. 기록 경로 최소 여유 {margin}틱")
    print("영상 상대 위치", v[:4].tolist(), "관절 보정", pick.tolist(), place.tolist())


def check_seat(folder, cfg, image):
    empty = cv.imread(str(folder / "empty.png"), 0)
    require(empty is not None, "빈 A1 기준 사진부터 촬영하세요")
    t = Tracker(empty, image, cfg)
    t.observe(image, "A1", "seated")


def main():
    ap = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    ap.add_argument("folder", type=Path)
    ap.add_argument("action", nargs="?", default="scan",
                    choices=["init", "scan", "empty", "full", "images", "offset", "seated", "teach",
                             "monitor", "capture", "rehearse", "run"])
    ap.add_argument("--sample", type=Path)
    args = ap.parse_args()
    folder, action = args.folder.resolve(), args.action
    if action == "init":
        return initialize(folder, a1_only=True)
    cfg = load(folder / "cell.json")
    require(cfg.get("a1_only") is True, "A1 전용 폴더 필요")
    if action == "scan":
        errors = []
        try:
            scan(folder, cfg)
        except Exception as exc:
            errors.append("탑뷰 " + str(exc))
        try:
            with device() as bus:
                probe(bus)
        except Exception as exc:
            errors.append("소암 " + str(exc))
        require(not errors, " / ".join(errors))
    elif action in ("empty", "full"):
        require(cfg["reviewed_for_automatic_motion"] is False and not cfg["sha256"],
                "검토 전 새 폴더에서만 기준 촬영 가능")
        validate = locate if action == "empty" else partial(check_seat, folder, cfg)
        camera_ref(folder, action, validate=validate)
        if action == "empty":
            image = cv.imread(str(folder / "empty.png"), 0)
            pick, a1 = np.rint(locate(image)).astype(int).tolist()
            cfg["regions"]["pick"] = pick
            cfg["regions"]["pockets"]["A1"] = a1
            tmp = folder / "cell.json.tmp"
            with tmp.open("x", encoding="utf8") as f:
                json.dump(cfg, f, ensure_ascii=False, indent=2)
            tmp.replace(folder / "cell.json")
            print("미검토 영상 중심", pick, a1)
    elif action in ("images", "offset", "seated"):
        tracker = references(folder, cfg)
        print("A1 기준 영상 구분 통과")
        if action != "images":
            with Camera(cfg["camera"]) as cam:
                mode = "before" if action == "offset" else "seated"
                v = acquire(cam, tracker, "A1", mode, lambda: None, 10)
                if action == "seated":
                    print("영상 3장 모두 공급 위치 비어 있음 및 A1 점유·중심 확인")
                    return
                print("팔 기준 픽셀 차이", v[:2], v[2:4])
    elif action in ("teach", "monitor", "capture"):
        with device() as bus:
            if action == "teach":
                teach(bus, "A1", folder / "A1.json")
            elif action == "monitor":
                monitor(bus, "A1")
            else:
                require(args.sample and args.sample.name == str(args.sample), "표본 파일명 필요")
                capture(bus, "A1", folder / args.sample)
    elif action == "rehearse":
        rehearse(folder, cfg)
    elif action == "run":
        loaded = load_cell(folder, a1_only=True)
        session(folder, loaded, run=True, a1_only=True, open_bus=partial(device, allow_goals=True))


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        print("중단", str(exc) or type(exc).__name__, file=sys.stderr)
        sys.exit(2)
