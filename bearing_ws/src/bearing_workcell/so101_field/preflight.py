"""Collect independent blockers. Never call connect/configure on SOFollower or set a goal."""

import argparse
import hashlib
import importlib
import json
import sys
import time
from pathlib import Path

from so101 import (
    AXES,
    GUARD,
    POCKETS,
    PORT,
    ROOT,
    device,
    distance,
    load,
    margins,
    require,
    stable,
    validate,
    values,
)


class Report:
    def __init__(self):
        self.rows = []

    def put(self, code, kind, detail):
        self.rows.append({"code": code, "state": kind, "detail": detail})

    def block(self, code, detail):
        self.put(code, "BLOCK", detail)

    def attempt(self, code, fn):
        try:
            return fn()
        except Exception as exc:
            self.block(code, str(exc) or type(exc).__name__)
            return None

    def finish(self):
        for r in self.rows:
            if r["code"] != "motor.raw":
                print(f"[{r['state']}] {r['code']}  {r['detail']}")
        n = sum(r["state"] == "BLOCK" for r in self.rows)
        print("차단 항목", n, "개. 모터 목표 전송 없음. 물리 안전 및 파지 검증은 별도입니다.")
        return 2 if n else 0


def check_motors(r, data, profiles, start):
    from field_config import DRIVE_SCALE

    q = [data[a]["tick"] for a in AXES]
    m = margins(q)
    for field, predicate, msg in [
        ("torque", lambda x: x != 1, "토크 OFF"),
        ("speed", lambda x: x <= 0, "속도 레지스터 0 또는 음수"),
        ("goal_time", lambda x: x != 0, "시간 제어값 미해제"),
        ("moving", bool, "축 이동 중"),
        (
            "acceleration",
            lambda x: not 0 < x <= 254 * DRIVE_SCALE["acceleration_limit"],
            "현재 프로그램의 가속도 상한 밖",
        ),
    ]:
        fail = [a for a in AXES if predicate(data[a][field])]
        if fail:
            r.block("motor." + field, msg + " " + ", ".join(f"{a}={data[a][field]}" for a in fail))
    for a, v in zip(AXES, m):
        if v < GUARD:
            r.block("motor.range", f"{a} 남은 여유 {v}틱, 검사 기준 {GUARD}틱")
    g = [data[a]["goal"] for a in AXES]
    if distance(g, q) > 2:
        r.block("motor.hold", f"현재 위치와 유지 목표 차이 최대 {distance(g, q)}틱")
    if start is not None and (g != start or distance(start, q) > 2):
        r.block("motor.start", "A1 시작점과 현재 유지 목표 또는 위치 불일치")
    for field, key in [("speed", "velocity_limit"), ("acceleration", "acceleration_limit")]:
        bad = [
            p
            for p, h in profiles.items()
            if any(not 0 < data[a][field] <= DRIVE_SCALE[key] * h[key][a] for a in AXES)
        ]
        if bad:
            r.block("motor.profile." + field, "검증 기준 이탈 " + ", ".join(bad))
    r.put("motor.ticks", "INFO", dict(zip(AXES, q)))


def live_data(open_bus=None):
    with (open_bus or device)() as bus:
        q = stable(bus)
        result = {a: {"tick": v} for a, v in zip(AXES, q)}
        for k, name in [
            ("torque", "Torque_Enable"),
            ("goal", "Goal_Position"),
            ("speed", "Goal_Velocity"),
            ("acceleration", "Acceleration"),
            ("goal_time", "Goal_Time"),
            ("moving", "Moving"),
            ("load", "Present_Load"),
        ]:
            for a, v in zip(AXES, values(bus, name)):
                result[a][k] = v
        return result


def inspect_jobs(r, d, cfg):
    from contact import limits, verify_envelope
    from supervised import check_profile

    routes = {}
    profiles = {}
    missing = []
    invalid = []
    unreviewed = []
    prev = None
    for label in POCKETS:
        fn = d / (label + ".json")
        review = d / (label + ".review.json")
        if not fn.is_file():
            missing.append(label)
        else:
            try:
                doc = load(fn)
                validate(doc, label)
                routes[label] = doc
                if prev and routes[prev]["segments"]["RETURN"][-1] != doc["segments"]["START"][0]:
                    r.block("handoff." + label, prev + " 복귀점과 시작점이 다름")
            except Exception as e:
                invalid.append(label + " " + str(e))
        prev = label if label in routes else None
        if not review.is_file():
            unreviewed.append((label, "실측 부하 및 경로 검토 파일 없음"))
            continue
        try:
            prof = load(review)
            c = limits(prof)
            require(c is not None, "집게 부하 자료 누락")
            check_profile(prof, fn.read_bytes(), label)
            if label in routes:
                verify_envelope(routes[label], c)
            profiles[label] = prof
        except Exception as e:
            unreviewed.append((label, str(e)))
    if missing:
        r.block("route.missing", "실측 경로 없음 " + ", ".join(missing))
    if invalid:
        r.block("route.invalid", " / ".join(invalid))
    for msg in sorted({x[1] for x in unreviewed}):
        r.block("route.review", ", ".join(k for k, v in unreviewed if v == msg) + " " + msg)
    if cfg:
        keys = ["empty.png", "full.png", "maps.json"] + [
            p + ext for p in POCKETS for ext in (".json", ".review.json")
        ]
        hashes = cfg.get("sha256") or {}
        wrong = [
            k
            for k in keys
            if not (d / k).is_file()
            or hashes.get(k) != hashlib.sha256((d / k).read_bytes()).hexdigest()
        ]
        if wrong:
            r.block("files.hash", f"자료 누락 또는 검토 해시 불일치 {len(wrong)}/{len(keys)}")
    return routes, profiles


def inspect_vision(r, d, cfg, routes, profiles, online, *, manual_feed=False):
    import cv2 as cv

    from alignment import LocalMap, Tracker, check_box, corrected, load_cell
    from live_vision import Camera, acquire

    spec = r.attempt("maps.file", lambda: load(d / "maps.json")) or {}
    pairs = {}
    bad = []
    for p in POCKETS:
        if p not in spec:
            bad.append((p, "영상-관절 보정 자료 없음"))
            continue
        try:
            row = spec[p]
            x = LocalMap(spec["shared_pick"] if row["pick"] == "shared_pick" else row["pick"])
            y = LocalMap(row["place"])
            if p in routes:
                check_box(routes[p], x, y)
            pairs[p] = x, y
        except Exception as exc:
            bad.append((p, str(exc)))
    for msg in sorted({x[1] for x in bad}):
        r.block("maps.invalid", ", ".join(k for k, v in bad if v == msg) + " " + msg)
    absent = [k for k in ["empty.png", "full.png"] if not (d / k).is_file()]
    tracker = None
    if absent:
        r.block("camera.references", "기준 영상 없음 " + ", ".join(absent))
    elif cfg:
        tracker = r.attempt(
            "camera.references",
            lambda: Tracker(
                cv.imread(str(d / "empty.png"), 0), cv.imread(str(d / "full.png"), 0), cfg
            ),
        )
    camera = cfg.get("camera")
    if not isinstance(camera, str) or not camera.startswith("/dev/v4l/by-id/"):
        r.block("camera.path", "탑뷰 고유 장치 경로 미설정")
    elif online:

        def look():
            with Camera(camera) as cam:
                _seq, _stamp, frame = cam.latest()
                r.put("camera.live", "INFO", f"{frame.shape} 새 영상 수신")
                if tracker is None:
                    return
                for label in POCKETS:

                    def observe(label=label):
                        mode = "transfer" if manual_feed else "before"
                        vec = acquire(cam, tracker, label, mode, lambda: None, 1.6)
                        if label in pairs and label in routes:
                            x, y = pairs[label]
                            pick, place = x.apply(vec[:2]), y.apply(vec[2:4])
                            corrected(routes[label], pick, place)
                            r.put(
                                "correction." + label,
                                "INFO",
                                {"place": place.tolist()} if manual_feed else
                                {"pick": pick.tolist(), "place": place.tolist()},
                            )
                        return vec

                    r.attempt("camera." + label, observe)

        r.attempt("camera.live", look)
    if online and (tracker is None or not camera):
        r.put("camera.pockets", "NOT_TESTED", "기준 사진 및 카메라 설정 후 12개 대상 검사 가능")
    if cfg and not bad and len(profiles) == 12 and len(routes) == 12 and tracker:
        r.attempt("contract", lambda: load_cell(d))


def run(d, online=False, snapshot=False, *, open_bus=None, manual_feed=False, repeat=False):
    r = Report()
    cfg = r.attempt("cell.json", lambda: load(d / "cell.json"))
    if not isinstance(cfg, dict):
        if cfg is not None:
            r.block("cell.format", "cell.json 객체 필요")
        cfg = load(ROOT / "cell.template.json")
        r.put("cell.template", "INFO", "미설정 양식으로 누락 항목 검사. 장치 설정 변경 없음")
    if online:
        r.put(
            "devices",
            "INFO",
            {
                key: [p.name for p in Path(key).glob("*")]
                for key in ("/dev/serial/by-id", "/dev/v4l/by-id")
            },
        )
        r.put("motor.expected", "INFO", PORT)
    checks = ["reviewed_for_automatic_motion", "protected_cell_verified", "feeder_isolated"]
    if manual_feed:
        checks.append("protected_loading_verified")
    if repeat:
        checks.append("protected_tray_exchange_verified")
    for key in checks:
        if cfg.get(key) is not True:
            r.block("cell." + key, "현장 확인 기록 없음")

    def feedback():
        from relay import parse_relay, site_contact

        spec = cfg.get("relay")
        require(
            spec and (spec.get("type") != "usb_cts" or spec.get("port")),
            "자동 운전용 방호 입력 미설정. 서보 진단은 계속 진행",
        )
        line = parse_relay(spec)
        if online:
            require(open_bus is None or spec.get("type") != "jetson_gpio",
                    "젯슨 직결 시험에서는 젯슨 SSH 방호 입력을 열지 않습니다")
            require(cfg.get("protected_cell_verified") is True, "미검증 방호 포트 개방 생략")
            with site_contact(line) as pin:
                for _ in range(5):
                    require(pin() is True, "독립 방호 입력 비활성")
                    time.sleep(0.02)
                r.put("relay.read", "INFO", "상태 입력 수신. 물리 정지 시험은 별도")

    r.attempt("relay", feedback)
    jobs = r.attempt("jobs", lambda: inspect_jobs(r, d, cfg))
    routes, profiles = jobs or ({}, {})
    r.attempt(
        "vision", lambda: inspect_vision(r, d, cfg, routes, profiles, online, manual_feed=manual_feed)
    )
    if online:
        modules = ("bearing_workcell.field_arm", "serial")
        if open_bus is None:
            if sys.version_info < (3, 12):
                r.block("python", "현장 LeRobot 30da8e68은 Python 3.12 이상 필요")
            modules = ("lerobot.motors.feetech", "scservo_sdk", "serial")
        for mod in modules:
            r.attempt("import." + mod, lambda mod=mod: importlib.import_module(mod))
        data = r.attempt("motor.read", lambda: live_data(open_bus))
    elif snapshot:
        r.put("history", "INFO", "12월 21일 보관 표본임. 현재 장치 상태 아님")
        from archive_check import historical

        r.attempt("history.review", lambda: historical(r))
        data = load(ROOT / "data/readback.json")
    else:
        r.put("hardware", "NOT_TESTED", "장치 확인에는 --inspect 사용")
        data = None
    if data:
        r.put("motor.raw", "INFO", data)
        start = routes["A1"]["segments"]["START"][0] if "A1" in routes else None
        r.attempt("motor.status", lambda: check_motors(r, data, profiles, start))
        if online:
            r.put("motor.load", "INFO", {a: data[a]["load"] for a in AXES})
            for label, p in profiles.items():
                c = p["contact"]
                if abs(data["gripper"]["load"]) > c["open_max"] or any(
                    abs(data[a]["load"]) >= c["abs_load_max"][a] for a in AXES
                ):
                    r.block("load." + label, "대기 자세의 부하가 검토 범위를 벗어남")
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    modes = ap.add_mutually_exclusive_group()
    modes.add_argument("--inspect", action="store_true")
    modes.add_argument("--snapshot", action="store_true")
    ap.add_argument("--report", type=Path)
    a = ap.parse_args()
    report = run(a.folder, a.inspect, a.snapshot)
    result = report.finish()
    if a.report:
        with a.report.open("x", encoding="utf8") as f:
            json.dump(report.rows, f, indent=2, ensure_ascii=False)
    return result


if __name__ == "__main__":
    sys.exit(main())
