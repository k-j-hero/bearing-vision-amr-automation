"""Local visual correction on measured, reviewed joint trajectories."""

import hashlib
import math
from copy import deepcopy

import cv2 as cv
import numpy as np

from contact import limits, verify_envelope
from live_vision import Tracker
from relay import parse_relay
from sequence import load_job
from so101 import PHASES, POCKETS, check, load, require, validate


def numeric(n, low, high):
    return type(n) in (float, int) and math.isfinite(n) and low < n <= high


def digest(fn):
    return hashlib.sha256(fn.read_bytes()).hexdigest()


def field_files(*, a1_only=False):
    return ["empty.png", "full.png", "maps.json"] + [
        p + ext for p in (["A1"] if a1_only else POCKETS) for ext in (".json", ".review.json")
    ]


class LocalMap:
    def __init__(self, spec):
        # A row is [du, dv, delta_ticks_1 ... delta_ticks_5], relative to teaching.
        rows = spec["observations"]
        require(
            type(rows) is list
            and len(rows) >= 5
            and all(
                type(row) is list
                and len(row) == 7
                and all(numeric(x, -4096, 4095) for x in row)
                and all(type(x) is int for x in row[2:])
                for row in rows
            ),
            "축 보정 실측값 오류",
        )
        a = np.array(rows, dtype=float)
        require(
            np.isfinite(a).all()
            and np.linalg.matrix_rank(a[:, :2]) == 2
            and np.linalg.cond(a[:, :2]) < 10,
            "XY 보정 방향 자료 부족",
        )
        self.matrix = np.linalg.lstsq(a[:, :2], a[:, 2:], rcond=None)[0]
        require(np.linalg.matrix_rank(self.matrix) == 2, "독립적인 축 보정값 필요")
        self.max_px = spec["radius_px"]
        self.max_tick = spec["max_delta_tick"]
        require(
            numeric(self.max_px, 0, 8) and type(self.max_tick) is int and 1 <= self.max_tick <= 8,
            "검증된 보정 한계 누락",
        )
        self.hull = cv.convexHull(a[:, :2].astype(np.float32))
        require(
            cv.pointPolygonTest(self.hull, (0.0, 0.0), True) >= self.max_px - 1e-5,
            "보정 반경이 측정한 영역을 벗어남",
        )
        residual = np.max(np.abs(a[:, :2] @ self.matrix - a[:, 2:]))
        require(residual <= 1.0, "보정 관측과 선형 모델이 1틱 초과")
        require(
            np.all(np.linalg.norm(self.matrix, axis=0) * self.max_px <= self.max_tick + 0.00001),
            "보정 영역이 틱 한계를 초과함",
        )

    def apply(self, uv):
        uv = np.asarray(uv, dtype=float)
        require(
            uv.shape == (2,) and np.isfinite(uv).all() and np.linalg.norm(uv) <= self.max_px,
            "실측한 보정 반경 밖",
        )
        dq = np.rint(uv @ self.matrix).astype(int)
        require(np.max(abs(dq)) <= self.max_tick, "보정 눈금 초과")
        return dq


def corrected(doc, src, dst):
    # Keep the first five axes fixed during GRASP/RELEASE. Enter/leave corrections gradually.
    out = deepcopy(doc)
    z = np.zeros(5, dtype=int)
    shift = {
        "START": z,
        "ABOVE": src,
        "DESCEND": src,
        "GRASP": src,
        "LIFT": src,
        "TRANSFER": dst,
        "INSERT": dst,
        "LOWER": dst,
        "RELEASE": dst,
        "WITHDRAW": dst,
        "RAISE": dst,
        "RETURN": z,
    }
    prev = z
    for phase in PHASES[1:]:
        points = out["segments"][phase]
        goal = shift[phase]
        for i, q in enumerate(points):
            delta = np.rint(prev + (goal - prev) * ((i + 1) / len(points))).astype(int)
            points[i] = check([int(x + y) for x, y in zip(q[:5], delta)] + q[5:])
        prev = goal
    validate(out, doc["pocket"])
    return out


def check_box(doc, src, dst):
    # Validate all possible signed endpoint shifts conservatively, before port access.
    prev = np.zeros(5)
    for phase in PHASES[1:]:
        end = (
            src.max_tick
            if phase in ("ABOVE", "DESCEND", "GRASP", "LIFT")
            else (0 if phase == "RETURN" else dst.max_tick)
        )
        for q in doc["segments"][phase]:
            for sign in (-1, 1):
                check([x + sign * int(max(max(prev), end)) for x in q[:5]] + q[5:])
        prev = np.full(5, end)


def pocket_maps(maps, label):
    pair = maps[label]
    return (
        LocalMap(maps["shared_pick"] if pair["pick"] == "shared_pick" else pair["pick"]),
        LocalMap(pair["place"]),
    )


def load_cell(folder, *, a1_only=False):
    cfg = load(folder / "cell.json")
    require(cfg.get("a1_only", False) is a1_only, "A1 단독 / 전체 시험 설정 불일치")
    files = field_files(a1_only=a1_only)
    require(
        cfg["version"] == 1 and cfg["reviewed_for_automatic_motion"] is True,
        "현장 자동 운전 검증이 완료되지 않았습니다",
    )
    require(
        cfg["protected_cell_verified"] is True and cfg["feeder_isolated"] is True,
        "독립 방호 및 공급부 분리 확인 필요",
    )
    require(cfg["camera"].startswith("/dev/v4l/by-id/"), "고유 탑뷰 카메라 장치 경로 필요")
    require(set(cfg["sha256"]) == set(files), "검증 자료 목록 불일치")
    for filename in files:
        require(digest(folder / filename) == cfg["sha256"][filename], filename + " 검토 이후 변경")
    for key, lower, upper in [
        ("match_min", 0.7, 1),
        ("class_gap", 0.02, 1),
        ("stable_px", 0, 1),
        ("seat_px", 0, 1),
        ("empty_mae", 0, 25),
        ("drift_px", 0, 1),
        ("step_interval_s", 0.019, 1),
        ("supply_timeout_s", 0, 300),
        ("cycle_timeout_s", 0, 900),
    ]:
        require(numeric(cfg[key], lower, upper), "검사 한계 오류 " + key)
    parse_relay(cfg["relay"])
    maps = load(folder / "maps.json")
    job = load_job(folder, a1_only=a1_only)
    tracker = Tracker(
        cv.imread(str(folder / "empty.png"), 0), cv.imread(str(folder / "full.png"), 0), cfg
    )
    result = []
    for doc, profile in job:
        label = doc["pocket"]
        c = limits(profile)
        require(c is not None, "접촉 감시 필수 " + label)
        verify_envelope(doc, c)
        src, dst = pocket_maps(maps, label)
        check_box(doc, src, dst)
        result.append((doc, profile, src, dst))
    for filename in files:
        require(digest(folder / filename) == cfg["sha256"][filename], "검사 도중 자료 변경")
    return cfg, tracker, result
