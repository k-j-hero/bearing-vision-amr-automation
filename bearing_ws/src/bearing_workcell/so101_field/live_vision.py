"""UVC live observations. Coordinates are local IMAGE pixels, never presumed millimetres."""

import hashlib
import threading
import time

import cv2 as cv
import numpy as np

from so101 import POCKETS, require


FRAME_WAIT_S = 0.6


def gray(frame):
    require(frame is not None and frame.shape[:2] == (720, 1280), "1280x720 탑뷰 필요")
    return frame.copy() if frame.ndim == 2 else cv.cvtColor(frame, cv.COLOR_BGR2GRAY)


class Camera:
    def __init__(self, path):
        self.path = str(path)
        self.stop = threading.Event()
        self.error = None
        self.last = None
        self.thread = threading.Thread(target=self.pump, daemon=True)

    def pump(self):
        cap = None
        try:
            cap = cv.VideoCapture(self.path, cv.CAP_V4L2)
            require(cap.isOpened(), "V4L2 카메라 열기 실패")
            cap.set(cv.CAP_PROP_FRAME_WIDTH, 1280)
            cap.set(cv.CAP_PROP_FRAME_HEIGHT, 720)
            cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
            digest = None
            count = 0
            while not self.stop.is_set():
                start = time.monotonic()
                ok, frame = cap.read()
                require(ok, "카메라 입력 끊김")
                img = gray(frame)
                count += 1
                if count <= 5:
                    continue
                require(time.monotonic() - start < 0.35, "카메라 읽기 지연")
                token = hashlib.blake2b(img, digest_size=16).digest()
                if token != digest:
                    self.last = (count, start, img)
                    digest = token
        except Exception as exc:
            self.error = str(exc)
        finally:
            if cap is not None:
                cap.release()

    def __enter__(self):
        self.thread.start()
        try:
            self.next(-1, 5.0)
            return self
        except BaseException:
            self.stop.set()
            raise

    def __exit__(self, *_):
        self.stop.set()
        self.thread.join(timeout=0.8)

    def latest(self):
        require(self.error is None, self.error or "카메라 오류")
        pair = self.last
        require(pair is not None and 0 <= time.monotonic() - pair[1] < 0.35, "영상 정지 또는 만료")
        return pair

    def next(self, after, timeout=FRAME_WAIT_S):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            require(self.error is None, self.error or "카메라 오류")
            if self.last and self.last[0] > after:
                return self.latest()
            time.sleep(0.004)
        raise TimeoutError("새 영상 없음")


def patch(img, xy, h):
    x, y = xy
    require(
        type(x) is int and type(y) is int and h <= x <= 1280 - h and h <= y <= 720 - h,
        "영상 영역 오류",
    )
    return img[y - h : y + h, x - h : x + h]


def find(frame, tpl, xy, r=10):
    h = tpl.shape[0] // 2
    require(np.std(tpl) > 7, "기준 특징 부족")
    scores = cv.matchTemplate(patch(frame, xy, h + r), tpl, cv.TM_CCOEFF_NORMED)
    _, peak, _, (x, y) = cv.minMaxLoc(scores)
    if not 0 < x < 2 * r or not 0 < y < 2 * r:
        return -1.0, np.zeros(2)

    def sub(a, b, c):
        return 0.5 * (a - c) / (a + c - 2 * b) if a + c < 2 * b - 1e-6 else 0.0

    return peak, np.array(
        [x + sub(*scores[y, x - 1 : x + 2]) - r, y + sub(*scores[y - 1 : y + 2, x]) - r]
    )


class SupplyUnconfirmed(ValueError):
    """The supply image has not yet resolved to one stable bearing."""


class Tracker:
    def __init__(self, empty, full, config):
        # empty = empty trays + source loaded. full = all seated + empty source.
        self.empty = gray(empty)
        self.full = gray(full)
        self.rois = config["regions"]
        self.cfg = config
        self.tpl = {}
        labels = ["A1"] if config.get("a1_only") is True else POCKETS
        for key in ["marker", "base", "A"] + ([] if labels == ["A1"] else ["B"]):
            pts = self.rois[key]
            require(
                len(pts) >= 3 and len(set(map(tuple, pts))) == len(pts),
                "독립 기준점 3개 이상 필요 " + key,
            )
            require(
                max(np.linalg.norm(np.subtract(a, b)) for a in pts for b in pts) >= 48,
                "기준점 간격 부족",
            )
            self.tpl[key] = []
            for xy in pts:
                ref = patch(self.empty, xy, 11)
                score, bias = find(self.empty, ref, xy)
                require(score > 0.99, "기준점 오류")
                self.tpl[key].append((xy, ref, bias))
        require(set(self.rois["pockets"]) == set(labels), "시험 대상 포켓 목록 불일치")
        xy = list(self.rois["pockets"].values())
        require(
            all(
                np.linalg.norm(np.subtract(a, b)) > 35
                for i, a in enumerate(xy)
                for b in xy[i + 1 :]
            ),
            "포켓 중복",
        )
        for key in self.tpl:
            require(
                np.linalg.norm(self.shift(self.full, key)) <= config["stable_px"],
                "두 기준 영상 불일치 " + key,
            )
        for label in labels:
            xy = self.rois["pockets"][label]
            self.occupancy(self.empty, label, np.zeros(2), False)
            self.occupancy(self.full, label, np.zeros(2), True)
        self.source(self.empty, np.zeros(2))
        require(self.absent(self.full, np.zeros(2)), "공급부 빈 상태 기준 확인 필요")

    def shift(self, frame, key):
        delta = []
        for xy, tpl, bias in self.tpl[key]:
            score, d = find(frame, tpl, xy)
            if score >= self.cfg["match_min"]:
                delta.append(d - bias)
        require(len(delta) >= 3, "가림 또는 기준 특징 부족 " + key)
        mid = np.median(delta, axis=0)
        require(
            max(np.linalg.norm(v - mid) for v in delta) <= self.cfg["stable_px"],
            "회전 또는 기준 오차 " + key,
        )
        return mid

    def source(self, frame, marker, *, subpixel=False):
        xy = self.rois["pick"]
        estimates = []
        for size in (25, 9):
            tpl = patch(self.empty, xy, size)
            score, d = find(frame, tpl, xy)
            estimate = d - find(self.empty, tpl, xy)[1]
            if (subpixel or self.cfg.get("a1_only") is True) and score < self.cfg["match_min"]:
                # Sharp metal edges may be displaced by a fraction of a pixel.
                # Require coincident peaks from the raw and filtered patches.
                if score <= 0:
                    raise SupplyUnconfirmed("공급 베어링 원본 특징 부족")
                half = size + 10 + 3  # search margin and Gaussian kernel radius
                smooth = cv.GaussianBlur(patch(frame, xy, half), (7, 7), 1)
                base = cv.GaussianBlur(patch(self.empty, xy, half), (7, 7), 1)
                center = [half, half]
                target = patch(base, center, size)
                score, shift = find(smooth, target, center)
                filtered = shift - find(base, target, center)[1]
                if np.linalg.norm(filtered - estimate) > self.cfg["stable_px"]:
                    raise SupplyUnconfirmed("공급 베어링 원본과 필터 위치 불일치")
                # Recheck the raw template at subpixel alignment with the original threshold.
                aligned = cv.getRectSubPix(frame, (2 * size, 2 * size), tuple(xy + estimate - 0.5))
                raw_score = cv.matchTemplate(aligned, tpl, cv.TM_CCOEFF_NORMED)[0, 0]
                score = min(score, float(raw_score))
            if score < self.cfg["match_min"]:
                raise SupplyUnconfirmed("공급 베어링 미확인")
            estimates.append(estimate)
        if np.linalg.norm(estimates[0] - estimates[1]) > self.cfg["stable_px"]:
            raise SupplyUnconfirmed("외곽과 내경 불일치")
        return np.mean(estimates, axis=0)

    def absent(self, frame, marker):
        xy = self.rois["pick"]
        tpl = patch(self.empty, xy, 25)
        score, _ = find(frame, tpl, xy)
        current = cv.getRectSubPix(
            frame, (50, 50), tuple((np.array(xy) + marker - 0.5).astype(float))
        )
        return (
            score < self.cfg["match_min"] - 0.1
            and np.mean(np.abs(current.astype(float) - patch(self.full, xy, 25)))
            < self.cfg["empty_mae"]
        )

    def occupancy(self, frame, label, shift, want_full):
        xy = self.rois["pockets"][label]
        templates = [patch(img, xy, 16) for img in (self.empty, self.full)]
        matches = [find(frame, t, xy) for t in templates]
        j = int(want_full)
        score, d = matches[j]
        require(
            score >= self.cfg["match_min"] and score - matches[1 - j][0] >= self.cfg["class_gap"],
            label + " 포켓 점유 판별 실패",
        )
        bias = find((self.empty, self.full)[j], templates[j], xy)[1]
        require(np.linalg.norm(d - bias - shift) <= self.cfg["seat_px"], label + " 포켓 중심 편차")

    def reload(self, frame, marker, base):
        # The trays can be absent or partly loaded while they are being exchanged.
        try:
            trays = {slot: self.shift(frame, slot) for slot in "AB"}
            for pocket in POCKETS:
                self.occupancy(frame, pocket, trays[pocket[0]], False)
        except ValueError:
            return None
        if not self.absent(frame, marker):
            return None
        return np.r_[base - marker, trays["A"] - base, trays["B"] - base]

    def observe(self, frame, label, mode):
        marker = self.shift(frame, "marker")
        require(np.linalg.norm(marker) <= self.cfg["stable_px"], "카메라 기준 이동")
        base = self.shift(frame, "base")
        if mode == "reload":
            return self.reload(frame, marker, base)
        tray = self.shift(frame, label[0])
        if mode == "all_seated":
            other_slot = "A" if label[0] == "B" else "B"
            by_slot = {label[0]: tray, other_slot: self.shift(frame, other_slot)}
            for pocket in POCKETS:
                self.occupancy(frame, pocket, by_slot[pocket[0]], True)
        else:
            self.occupancy(frame, label, tray, mode == "seated")
        source = np.zeros(2)
        if mode in ("before", "manual_supply"):
            if self.absent(frame, marker):
                return None
            try:
                source = self.source(frame, marker, subpixel=mode == "manual_supply") - base
            except SupplyUnconfirmed:
                if mode != "manual_supply":
                    raise
                return None
        elif mode in ("seated", "all_seated"):
            require(self.absent(frame, marker), "회수 후 공급부 비어 있지 않음")
        return np.r_[source, tray - base, base - marker, tray - marker]


def acquire(cam, tracker, label, mode, watch, timeout):
    """Use three distinct fresh frames obtained after stopping at a checkpoint."""
    until = time.monotonic() + timeout
    seq = cam.latest()[0]
    data = []
    while time.monotonic() < until:
        watch()
        remaining = until - time.monotonic()
        if remaining <= 0:
            break
        try:
            seq, stamp, frame = cam.next(seq, min(FRAME_WAIT_S, remaining))
        except TimeoutError:
            if time.monotonic() >= until:
                break
            raise
        if time.monotonic() >= until:
            break
        vec = tracker.observe(frame, label, mode)
        watch()
        now = time.monotonic()
        if now >= until:
            break
        require(now - stamp < 0.35, "영상 처리 지연")
        if vec is None:
            data.clear()
            continue
        data.append(vec)
        if len(data) == 3:
            result = np.median(data, axis=0)
            deviation = np.linalg.norm((np.array(data) - result).reshape(-1, 2), axis=1)
            if deviation.max() <= tracker.cfg["stable_px"]:
                return result
            if mode not in ("manual_supply", "reload"):
                raise ValueError("관측 위치 불안정")
            data.pop(0)
    raise TimeoutError("공급 또는 관측 시간 초과")
