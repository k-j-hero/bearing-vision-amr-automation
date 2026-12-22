"""A1 through B6. No simulated positions can be loaded here.
Run measured paths under local supervision using LeRobot. No torque changes.
"""

import argparse
import json
import sys
from copy import deepcopy
from pathlib import Path

from contact import Guard, adjust, limits, verify_envelope
from so101 import (
    PHASES,
    POCKETS,
    device,
    distance,
    load,
    require,
    validate,
    values,
)
from supervised import advance, check_profile, ready


def load_job(folder, *, a1_only=False):
    job = []
    for label in (["A1"] if a1_only else POCKETS):
        raw = (folder / (label + ".json")).read_bytes()
        route = json.loads(raw)
        validate(route, label)
        profile = load(folder / (label + ".review.json"))
        check_profile(profile, raw, label)
        verify_envelope(route, limits(profile))
        if job:
            prev = job[-1][0]["segments"]["RETURN"][-1]
            require(
                route["segments"]["START"][0] == prev, label + " 이전 포켓과 실측 연결점 불일치"
            )
        job.append((route, profile))
    return job


def run_job(job, move_path, confirm, observe):
    """Coordinate a complete series. An exception terminates the entire batch."""
    require([r["pocket"] for r, p in job] == POCKETS, "12개 순서 불일치")
    job = deepcopy(job)
    for route, profile in job:
        validate(route, route["pocket"])
        verify_envelope(route, limits(profile))
    for route, profile in job:
        label = route["pocket"]
        last = route["segments"]["START"][0]
        require(confirm(label, "READY") is True, "시작 취소")
        for phase in PHASES[1:]:
            observe(profile, last)
            path = route["segments"][phase]
            actual = move_path(label, phase, last, path)
            adjust(route, phase, actual, limits(profile))
            last = actual
            observe(profile, last)
            if phase in ("GRASP", "RELEASE"):
                require(confirm(label, phase) is True, "파지 또는 해제 미확인")
        require(confirm(label, "SEATED") is True, "안착 미확인")
    return len(job)


def supervised_job(job, bus):
    policies = {route["pocket"]: limits(profile) for route, profile in job}
    print("접촉 감시가 설정된 포켓", [k for k, v in policies.items() if v])
    require(sys.stdin.isatty() and sys.stdout.isatty(), "현장 터미널 필요")
    prompts = {
        "READY": "제품 준비, 대상 포켓 비어 있음, 주변 및 독립 정지 확인",
        "GRASP": "파지 상태 확인",
        "RELEASE": "집게에서 완전히 분리되고 안착했는지 확인",
        "SEATED": "인출 후 포켓 및 베어링 상태 확인",
    }

    def confirm(label, event):
        key = label + " " + event
        return input(prompts[event] + " 후 " + key + " 입력 > ") == key

    def observe(profile, target):
        require(distance(ready(bus, profile), target) <= 2, "실측 위치 불일치")
        require(values(bus, "Goal_Position") == target, "유지 목표가 실측 경로와 다름")

    def move_path(label, phase, last, path):
        print(label, phase, "스페이스로 진행. 다른 키로 중단", flush=True)
        c = policies[label]
        return advance(bus, last, path, Guard(bus, phase, c) if c else None)

    return run_job(job, move_path, confirm, observe)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--supervised", action="store_true")
    args = parser.parse_args()
    try:
        job = load_job(args.folder)
        print("12개 파일과 연결점 검사 완료. 실물 간섭 검증은 별도입니다.")
        if args.supervised:
            with device() as bus:
                print("완료", supervised_job(job, bus))
    except (KeyboardInterrupt, Exception) as error:
        print("중단", str(error) or type(error).__name__, file=sys.stderr)
        sys.exit(2)
