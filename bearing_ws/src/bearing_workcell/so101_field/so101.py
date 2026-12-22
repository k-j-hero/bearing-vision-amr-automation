"""SO-101 Ubuntu standalone. Offline review, live inspection and hand-guided route capture."""

import argparse
import csv
import json
import select
import statistics
import sys
import time
from contextlib import contextmanager
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B14030035-if00"
AXES = "shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper".split()
POCKETS = [f"{s}{i}" for s in "AB" for i in range(1, 7)]
PHASES = (
    "START ABOVE DESCEND GRASP LIFT TRANSFER INSERT LOWER RELEASE WITHDRAW RAISE RETURN".split()
)
HINTS = (
    "집게가 열린 시작 자세",
    "집기점 상공",
    "열린 채 집기점까지 하강",
    "팔 고정 후 집게만 닫기",
    "제품을 든 자세로 상승",
    "트레이 위로 이송",
    "포켓 입구 상공",
    "해제 지점까지 하강",
    "팔 고정 후 집게만 열기",
    "안착 위치에서 인출",
    "트레이 위로 상승",
    "처음 자세로 복귀",
)
# These are rejection thresholds for sampling, not calibrated positioning accuracy.
GUARD, DRIFT, GAP = 8, 4, 16


def load(path):
    return json.loads(Path(path).read_text(encoding="utf8"))


CAL = load(ROOT / "data/current.json")
OLD = load(ROOT / "data/old.json")
MANUAL = load(ROOT / "data/manual12.json")
HISTORY = {r["pocket"]: r["position_ticks"] for r in MANUAL["observations"]}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def converted(label):
    return [
        (HISTORY[label][a] + OLD[a]["homing_offset"] - CAL[a]["homing_offset"]) % 4096 for a in AXES
    ]


def margins(q):
    require(
        type(q) is list and len(q) == 6 and all(type(x) is int for x in q), "6축 정수 눈금 오류"
    )
    return [min(x - CAL[a]["range_min"], CAL[a]["range_max"] - x) for x, a in zip(q, AXES)]


def check(q, guard=GUARD):
    m = margins(q)
    require(min(m) >= guard, f"{AXES[m.index(min(m))]} 한계 여유 {min(m)}틱, 요구 {guard}틱")
    return q


def distance(a, b):
    return max(abs(x - y) for x, y in zip(a, b, strict=True))


def review():
    require(
        MANUAL["robot_targets_valid"] is False and list(HISTORY) == POCKETS, "과거 표본 형식 오류"
    )

    def table(name):
        with (ROOT / "centered" / name).open(encoding="utf-8-sig") as f:
            return list(csv.DictReader(f))

    direct = table("design_routes.csv")
    fitted = table("routes.csv")
    print("베이스 높이 0 mm. 후보의 모델 검사 결과이며 장치 명령을 생성하지 않습니다.")
    print("포켓   기존 환산 손목여유   설계좌표   추정좌표   추정 경로의 최소 모터 여유")
    for label in POCKETS:
        q = converted(label)
        m = margins(q)

        def report(rows, label=label):
            subset = [x for x in rows if x["pocket"] == label]
            return sum(x["geometry_pass"] == "True" for x in subset), subset

        a, _ = report(direct)
        b, sub = report(fitted)
        require(len(sub) == 4 and all(x["hardware"] == "BLOCKED" for x in sub), "분석 자료 오류")
        print(
            f"{label}     {m[3]:+5d}틱            {a}/4        {b}/4        {min(float(x['limit_ticks']) for x in sub):.0f}틱"
        )
    print("4개 조건은 영점 두 가정과 보간 두 방식입니다. 0/4에는 경로 미발견이 포함됩니다.")
    print("좌표 정합과 실제 파지·안착 미검증. 실물 자동 구동 보류.")


@contextmanager
def device():
    # Use the installed LeRobot motor bus directly. SOFollower.connect() may configure motors.
    require(
        Path(PORT).is_char_device(), "기록된 장치가 없습니다. ls -l /dev/serial/by-id 로 보드 확인"
    )
    import fcntl

    from lerobot.motors import Motor, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus

    motors = {
        a: Motor(
            CAL[a]["id"],
            "sts3215",
            MotorNormMode.RANGE_0_100 if a == "gripper" else MotorNormMode.RANGE_M100_100,
        )
        for a in AXES
    }
    bus = FeetechMotorsBus(port=PORT, motors=motors)
    with (ROOT / ".port.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            bus.connect()
            identify(bus)
            yield bus
        finally:
            if bus.is_connected:
                bus.disconnect(disable_torque=False)


def values(bus, key):
    row = bus.sync_read(key, normalize=False)
    require(
        set(row) == set(AXES) and all(type(x) is int for x in row.values()), "잘못된 응답 " + key
    )
    return [row[a] for a in AXES]


def identify(bus):
    actual = {a: asdict(c) for a, c in bus.read_calibration().items()}
    require(actual == CAL, "현재 모터 ID·오프셋·가동 범위가 재보정 기록과 다릅니다. 중단합니다.")
    require(
        values(bus, "Operating_Mode") == [0] * 6 and not any(x & 16 for x in values(bus, "Phase")),
        "위치 제어 모드 또는 단회전 설정 확인 필요",
    )
    require(not any(values(bus, "Status")), "모터 상태 오류")


def sample(bus, torque=None, guard=0):
    if torque is not None:
        require(values(bus, "Torque_Enable") == [torque] * 6, "토크 상태 불일치")
    require(not any(values(bus, "Status")), "모터 상태 오류")
    return check(values(bus, "Present_Position"), guard)


def stable(bus, torque=None, guard=0):
    data = []
    for _ in range(5):
        data.append(sample(bus, torque, guard))
        require(not any(values(bus, "Moving")), "팔을 멈춘 뒤 다시 확인하세요")
        time.sleep(0.06)
    require(all(max(v) - min(v) <= 2 for v in zip(*data)), "정지 위치 불안정")
    return [int(statistics.median(v)) for v in zip(*data)]


def probe(bus):
    q = stable(bus)
    t = values(bus, "Torque_Enable")
    vel = values(bus, "Goal_Velocity")
    acc = values(bus, "Acceleration")
    print("재보정 기록 일치. 실제 모터 판독값")
    for i, a in enumerate(AXES):
        print(
            f"{a:15} {q[i]:4}  여유 {margins(q)[i]:4}틱  torque={t[i]}  velocity={vel[i]}  accel={acc[i]}"
        )
    print("읽기 완료. 자동 구동 승인 결과가 아닙니다.")


def monitor(bus, label):
    print("읽기 전용. 과거 빈 집게 자세와의 차이는 참고용입니다. Enter로 종료.")
    print("순서", *AXES)
    reference = converted(label)
    while True:
        require(not any(values(bus, "Status")), "모터 상태 오류")
        # Show out-of-range feedback so the operator can find a valid teaching pose.
        # The teaching and movement paths still enforce check().
        q = values(bus, "Present_Position")
        require(all(0 <= tick < 4096 for tick in q), "단회전 관절값 오류")
        diff = [actual - expected for actual, expected in zip(q, reference, strict=True)]
        m = margins(q)
        details = []
        for axis, tick, margin in zip(AXES, q, m, strict=True):
            if margin < GUARD:
                low = CAL[axis]["range_min"] + GUARD
                high = CAL[axis]["range_max"] - GUARD
                details.append(f"{axis} {tick}틱 (교시 {low}~{high}틱)")
        teaching = " / ".join(details) or f"교시 범위 충족, 최소 여유 {min(m)}틱"
        print(
            f"\r{label} {q}  과거 대비 {diff}  {teaching}  부하 {values(bus, 'Present_Load')}     ",
            end="",
            flush=True,
        )
        if select.select([sys.stdin], [], [], 0.15)[0]:
            print()
            return


def capture(bus, label, path):
    require(not path.exists(), "기존 기록을 덮어쓰지 않습니다")
    q = stable(bus, 0)
    ref = converted(label)
    doc = {
        "format": "measurement-only",
        "robot_targets_valid": False,
        "pocket": label,
        "time_unix": time.time(),
        "board": PORT,
        "calibration": CAL,
        "current_ticks": dict(zip(AXES, q)),
        "limit_margins": dict(zip(AXES, margins(q))),
        "load_raw": dict(zip(AXES, values(bus, "Present_Load"))),
        "delta_from_old": dict(zip(AXES, [x - y for x, y in zip(q, ref)])),
    }
    with path.open("x", encoding="utf8") as fp:
        json.dump(doc, fp, ensure_ascii=False, indent=2)
    print(label, "기록 완료. 현재 손목 여유", margins(q)[3], "틱. 실행 목표가 아닙니다.")


def restrict(prev, q, stage):
    check(q)
    if stage in ("GRASP", "RELEASE"):
        require(distance(prev[:5], q[:5]) <= DRIFT, "집게 작동 중 팔 이동 감지")
        return prev[:5] + q[5:]
    require(abs(prev[5] - q[5]) <= DRIFT, "이송 중 집게 움직임 감지")
    return q[:5] + prev[5:]


def verify_segment(prev, stage, points):
    require(type(points) is list and 0 < len(points) <= 20000, "구간 표본 오류")
    last = prev
    for q in points:
        require(q == restrict(prev, q, stage), "고정 축 변경")
        require(distance(q, last) <= GAP, "연속 표본 사이 변화 과다")
        last = q
    if stage in ("GRASP", "RELEASE"):
        sign = 1 if stage == "RELEASE" else -1
        require(sign * (last[5] - prev[5]) > 2 * DRIFT, "집게 방향 또는 변화량 확인")
        require(
            all(min(prev[5], last[5]) - 1 <= q[5] <= max(prev[5], last[5]) + 1 for q in points),
            "집게 경로 역전 또는 초과",
        )
    else:
        require(distance(prev, last) > 2 * DRIFT, "서로 다른 자세가 필요합니다")
    return last


def validate(doc, label):
    require(
        doc["format"] == "live-teach-1"
        and doc["calibration"] == CAL
        and doc["pocket"] == label
        and doc["board"] == PORT,
        "경로 출처, 포켓 또는 보정 불일치",
    )
    seg = doc["segments"]
    require(list(seg) == PHASES and len(seg["START"]) == 1, "단계 누락 또는 순서 오류")
    start = prev = check(seg["START"][0])
    for stage in PHASES[1:]:
        prev = verify_segment(prev, stage, seg[stage])
    require(distance(prev, start) <= DRIFT, "복귀점이 시작점과 다릅니다")
    return min(min(margins(q)) for phase in seg.values() for q in phase)


def teach(bus, label, out):
    require(sys.stdin.isatty(), "대화형 터미널 필요")
    require(not out.exists(), "같은 파일이 있습니다. 다른 파일명으로 저장하세요")
    print("토크 OFF 수동 기록. 팔을 지지하고 빈 집게로 먼저 확인하세요. Ctrl+C 중단.")
    print(
        "이전 포켓 정지 기록의 손목 여유",
        margins(converted(label))[3],
        "틱. 따라갈 목표가 아닙니다.",
    )
    require(input("시작 자세를 고정하고 Enter > ") == "", "취소")
    start = stable(bus, 0, GUARD)
    seg = {"START": [start]}
    prev = start
    for stage, hint in zip(PHASES[1:], HINTS[1:]):
        print(
            label,
            stage,
            hint,
            "천천히 이동 후 정지하고 Enter. 복귀 기준",
            start if stage == "RETURN" else "",
        )
        points = []
        last = prev
        then = time.monotonic()
        display = then
        while True:
            q = restrict(prev, sample(bus, 0, GUARD), stage)
            now = time.monotonic()
            require(now - then < 0.25, "수집 지연. 기록 중단")
            then = now
            if now >= display:
                m = margins(q)
                diff = [y - x for x, y in zip(q, start)] if stage == "RETURN" else []
                print(
                    f"\r{q}  최소 {AXES[m.index(min(m))]} {min(m)}틱  복귀 잔차 {diff}       ",
                    end="",
                    flush=True,
                )
                display = now + 0.2
            require(distance(q, last) <= GAP, "움직임이 너무 빠릅니다")
            if distance(q, last) >= 2:
                points.append(q)
                last = q
            if select.select([sys.stdin], [], [], 0.025)[0]:
                require(input() == "", "취소")
                break
        q = restrict(prev, stable(bus, 0, GUARD), stage)
        points.append(q)
        prev = verify_segment(prev, stage, points)
        seg[stage] = points
        print(stage, "정지점", prev, "여유", min(margins(prev)))
    doc = {
        "format": "live-teach-1",
        "calibration": CAL,
        "pocket": label,
        "board": PORT,
        "segments": seg,
    }
    minimum = validate(doc, label)
    with out.open("x", encoding="utf8") as f:
        json.dump(doc, f, ensure_ascii=False)
    print(out, "수동 경로 기록 완료. 최소 여유", minimum, "틱. 간섭은 별도 검증 필요.")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--jetson-local", action="store_true", help="read from the local Jetson bus")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for cmd in ("review", "probe", "monitor", "capture", "teach", "check", "step"):
        p = sub.add_parser(cmd)
        if cmd == "monitor":
            p.add_argument("pocket", choices=POCKETS)
        if cmd in ("capture", "teach", "check", "step"):
            p.add_argument("pocket", choices=POCKETS)
            p.add_argument("file", type=Path)
        if cmd == "step":
            p.add_argument("profile", type=Path)
    args = ap.parse_args()
    if args.cmd == "review":
        return review()
    if args.jetson_local:
        require(args.cmd != "step", "젯슨에서 수동 기록과 판독만 지원합니다")
    if args.cmd in ("check", "step"):
        raw = args.file.read_bytes()
        doc = json.loads(raw)
        print("범위 및 단계 검사 통과. 최소 여유", validate(doc, args.pocket), "틱")
        if args.cmd == "check":
            return
        from supervised import check_profile, run

        profile = load(args.profile)
        check_profile(profile, raw, args.pocket)
        with device() as bus:
            run(bus, doc, profile)
        return
    open_bus = device
    if args.jetson_local:
        from jetson_bus import device as open_bus
    with open_bus() as bus:
        if args.cmd == "probe":
            probe(bus)
        elif args.cmd == "monitor":
            monitor(bus, args.pocket)
        elif args.cmd == "capture":
            capture(bus, args.pocket, args.file)
        else:
            teach(bus, args.pocket, args.file)


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        print("중단", str(exc) or type(exc).__name__, file=sys.stderr)
        sys.exit(2)
