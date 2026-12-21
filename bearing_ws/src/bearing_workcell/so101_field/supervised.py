"""Optional supervised test of ONE measured, reviewed path. Never arm or set limits."""

import hashlib
import select
import sys
import termios
import time
import tty

from contact import Guard, adjust, limits, verify_envelope
from field_config import DRIVE_SCALE
from so101 import (
    AXES,
    GUARD,
    PHASES,
    check,
    distance,
    identify,
    require,
    sample,
    stable,
    validate,
    values,
)


def fingerprint(raw):
    return hashlib.sha256(raw).hexdigest()


def check_profile(profile, raw, label):
    limits(profile)
    require(
        profile["pocket"] == label and profile["route_sha256"] == fingerprint(raw),
        "현장 검토 파일이 이 경로와 다릅니다",
    )
    require(
        all(
            profile.get(k) is True
            for k in (
                "independent_stop_tested",
                "clearance_verified",
                "grip_verified",
                "start_supported",
                "cell_exclusive",
            )
        ),
        "실측 및 정지 조건 미확인",
    )
    for k, m in [("velocity_limit", 32767), ("acceleration_limit", 254)]:
        require(
            set(profile[k]) == set(AXES)
            and all(type(n) is int and 0 < n <= m for n in profile[k].values()),
            "장치별 검증 기준 누락 " + k,
        )


def ready(bus, profile):
    identify(bus)
    for reg, key in [("Goal_Velocity", "velocity_limit"), ("Acceleration", "acceleration_limit")]:
        vals = values(bus, reg)
        for a, x in zip(AXES, vals):
            require(0 < x <= profile[key][a] * DRIVE_SCALE[key], f"{a} {reg} 저속 설정 미확인")
    require(not any(values(bus, "Goal_Time")), "Goal_Time 확인 필요")
    q = stable(bus, 1, GUARD)
    require(distance(q, values(bus, "Goal_Position")) <= 2, "현재 위치 유지 상태 불일치")
    return q


def increments(last, points, step=2):
    for q in points:
        n = max(1, (distance(last, q) + step - 1) // step)
        for i in range(1, n + 1):
            yield check([round(x + (y - x) * i / n) for x, y in zip(last, q, strict=True)])
        last = q


def prepare_move(bus, last, q, *, before_write=None):
    require(distance(q, last) <= 2, "회당 2틱 초과")
    begin = time.monotonic()
    pos = sample(bus, 1, GUARD)
    require(distance(pos, last) <= 3 and distance(pos, q) <= 5, "추종 오차")
    require(values(bus, "Goal_Position") == last, "다른 제어기 또는 목표값 불일치")
    require(time.monotonic() - begin < 0.15, "판독 지연")
    if before_write is not None:
        if not before_write():
            return None
        require(time.monotonic() - begin < 0.18, "구동 전 검사 지연")
    return begin


def move(bus, last, q, *, before_write=None):
    begin = prepare_move(bus, last, q, before_write=before_write)
    if begin is None:
        return False
    bus.sync_write("Goal_Position", dict(zip(AXES, q)), normalize=False)
    require(values(bus, "Goal_Position") == q, "목표 응답 불일치")
    while True:
        pos = sample(bus, 1, GUARD)
        require(time.monotonic() - begin < 0.45, "응답 시간 초과")
        err = distance(q, pos)
        require(err <= 5, "추종 오차")
        if err <= 3:
            return True
        time.sleep(0.015)


def advance(bus, last, points, guard=None):
    # Consume only fresh key events. No queue and no automatic next waypoint.
    fd = sys.stdin.fileno()
    state = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        for q in increments(
            last, points, 1 if guard and guard.phase in ("GRASP", "RELEASE") else 2
        ):
            if q == last:
                continue
            import os

            # Discard queued repeat spaces, never discard a queued stop key.
            if select.select([fd], [], [], 0)[0]:
                require(not os.read(fd, 4096).strip(b" "), "사용자 중단")
            require(select.select([fd], [], [], 10)[0], "조작 시간 초과")
            require(os.read(fd, 1) == b" ", "사용자 중단")
            if guard and guard.observe(last):
                break
            move(bus, last, q)
            last = q
            if guard and guard.observe(last):
                break
        if guard:
            guard.observe(last, final=True)
    finally:
        termios.tcsetattr(fd, termios.TCSAFLUSH, state)
    return last


def run(bus, doc, profile):
    require(sys.stdin.isatty() and sys.stdout.isatty(), "현장 대화형 터미널 필요")
    label = doc["pocket"]
    validate(doc, label)
    c = limits(profile)
    verify_envelope(doc, c)
    print("접촉 감시 사용" if c else "접촉 범위 없음. 기존 위치 기반 감독 시험만 사용합니다.")
    last = doc["segments"]["START"][0]
    print("독립 정지장치 확인 필수. 중단 후에도 토크와 마지막 목표가 유지될 수 있습니다.")
    print(
        "스페이스 입력마다 최대 2틱 진행. 다른 키 또는 Ctrl+C로 중단. 다음 구간은 자동 시작하지 않습니다."
    )
    for phase in PHASES[1:]:
        token = f"{label} {phase}"
        require(input(f"주변과 현재 상태 확인 후 {token} 입력 > ") == token, "취소")
        pos = ready(bus, profile)
        require(distance(pos, last) <= 2, "시작 자세 불일치")
        actual = values(bus, "Goal_Position")
        require(
            actual == last or (phase == "ABOVE" and distance(actual, last) <= 2),
            "시작 유지 목표 불일치",
        )
        check(actual)
        print("스페이스 키로 진행", token, flush=True)
        alignment = [last] if actual != last else []
        guard = Guard(bus, phase, c) if c else None
        last = advance(bus, actual, alignment + doc["segments"][phase], guard)
        adjust(doc, phase, last, c)
        require(distance(stable(bus, 1, GUARD), last) <= 2, "구간 도달 미확인")
        print("구간 도달", token, "물체 상태와 간섭을 직접 확인하세요.")
    print("단일 경로 종료. 안착과 지지 상태를 확인하세요. 토크 설정은 그대로입니다.")
