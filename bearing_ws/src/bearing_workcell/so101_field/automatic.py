"""One bounded A1..B6 pass. Default mode is offline validation, no writes."""

import json
import sys
import time
from contextlib import contextmanager
from threading import Event, Thread

if __name__ == "__main__" and "--inspect" in sys.argv[1:]:
    # Keep diagnostics available even if OpenCV / field profiles are missing.
    from preflight import main as inspect_station

    sys.exit(inspect_station())
import numpy as np

from alignment import corrected, load_cell
from contact import Guard, adjust, limits, verify_envelope
from field_config import DRIVE_SCALE
from live_vision import Camera, acquire
from relay import parse_relay, site_contact
from so101 import (
    AXES,
    GUARD,
    PHASES,
    POCKETS,
    device,
    distance,
    require,
    sample,
    values,
)
from supervised import increments, move, prepare_move, ready


@contextmanager
def monitored_relay(line):
    # Read-only feedback from the actual protective circuit, independent of the PC.
    with site_contact(line) as asserted:
        require(asserted(), "안전 접점 미확인")
        stop = Event()
        fault = Event()

        def read_loop():
            try:
                while not stop.wait(0.01):
                    if not asserted():
                        break
            finally:
                fault.set()

        thread = Thread(target=read_loop, daemon=True)
        thread.start()

        def check_relay():
            require(not fault.is_set() and asserted(), "방호 입력 상실")

        try:
            yield check_relay
        finally:
            stop.set()
            thread.join(timeout=0.5)


class Runtime:
    def __init__(self, bus, cam, tracker, cfg, relay, log):
        self.bus, self.cam, self.tracker, self.cfg, self.relay = bus, cam, tracker, cfg, relay
        self.log = log
        self.end = 0
        self.anchor = None
        self.checked = -1
        self.label = None

    def watch(self):
        self.relay()
        self.poll_frame()

    def verify_drive(self, profile, last):
        for name, limit in [
            ("Goal_Velocity", "velocity_limit"),
            ("Acceleration", "acceleration_limit"),
        ]:
            for axis, n in zip(AXES, values(self.bus, name), strict=True):
                require(
                    0 < n <= DRIVE_SCALE[limit] * profile[limit][axis],
                    axis + " 속도 또는 가속도 이탈",
                )
        require(
            not any(values(self.bus, "Goal_Time")) and not any(values(self.bus, "Operating_Mode")),
            "서보 운전 설정 변경",
        )
        require(
            values(self.bus, "Goal_Position") == last
            and distance(sample(self.bus, 1, GUARD), last) <= 2,
            "구간 시작 자세 불일치",
        )

    def poll_frame(self):
        require(time.monotonic() < self.end, "포켓 처리 시간 초과")
        seq, stamp, frame = self.cam.latest()
        if self.anchor is not None and seq != self.checked:
            marker = self.tracker.shift(frame, "marker")
            require(np.linalg.norm(marker) <= self.cfg["stable_px"], "카메라 기준 이탈")
            for name, ix in (("base", 4), (self.label[0], 6)):
                d = self.tracker.shift(frame, name) - marker
                require(
                    np.linalg.norm(d - self.anchor[ix : ix + 2]) <= self.cfg["drift_px"],
                    "진행 중 로봇 받침 또는 트레이 이동",
                )
            self.checked = seq
        require(time.monotonic() - stamp < 0.35, "영상 감시 지연")
        self.relay()

    def sense(self, mode, guard, q):
        def poll():
            self.watch()
            require(
                values(self.bus, "Goal_Position") == q
                and distance(sample(self.bus, 1, GUARD), q) <= 2,
                "관측 중 자세 유지 실패",
            )
            guard.observe(q, final=True)

        return acquire(
            self.cam,
            self.tracker,
            self.label,
            mode,
            poll,
            self.cfg["supply_timeout_s"] if mode == "before" else 3.0,
        )

    def settle(self, last, guard):
        until = time.monotonic() + 0.45
        stable = 0
        while time.monotonic() < until:
            self.watch()
            err = distance(sample(self.bus, 1, GUARD), last)
            require(
                err <= 5 and values(self.bus, "Goal_Position") == last,
                "정지 중 추종 또는 목표 오류",
            )
            stopped = not any(values(self.bus, "Moving")) and err <= 2
            stable = stable + 1 if stopped else 0
            guard.observe(last, final=stopped)
            self.watch()
            if stable == 3 and time.monotonic() < until:
                return
            time.sleep(0.025)
        raise TimeoutError("정지 위치 3회 확인 실패")

    def before_goal(self, last, guard):
        if guard.observe(last):
            return False
        self.watch()
        return True

    def execute(self, phase, last, path, guard):
        grip = phase in ("GRASP", "RELEASE")
        for q in increments(last, path, 1 if grip else 2):
            if q == last:
                continue
            self.watch()
            if not move(
                self.bus, last, q, before_write=lambda last=last: self.before_goal(last, guard)
            ):
                break
            last = q
            self.watch()
            if guard.observe(last):
                break
            time.sleep(self.cfg["step_interval_s"])
        self.settle(last, guard)
        return last

    def prepare_cycle(self, doc, profile, srcmap, dstmap):
        label = self.label = doc["pocket"]
        self.end = time.monotonic() + self.cfg["cycle_timeout_s"]
        self.anchor = None
        self.checked = -1
        self.watch()
        c = limits(profile)
        last = doc["segments"]["START"][0]
        require(
            distance(ready(self.bus, profile), last) <= 2
            and values(self.bus, "Goal_Position") == last,
            "시작 자세 불일치. 자동 홈 이동 금지",
        )
        vec = self.sense("before", Guard(self.bus, "ABOVE", c), last)
        pick = srcmap.apply(vec[:2])
        place = dstmap.apply(vec[2:4])
        route = corrected(doc, pick, place)
        verify_envelope(route, c)
        self.anchor = vec
        self.log(
            "observed", pocket=label, pixels=vec.tolist(), pick=pick.tolist(), place=place.tolist()
        )
        return last, pick, route, c

    def rehearse(self, job):
        """Stop before sync_write. Never invoke execute, move or a cycle here."""
        self.check_start(job)
        last, _, route, c = self.prepare_cycle(*job[0])
        phase = PHASES[1]
        self.watch()
        self.verify_drive(job[0][1], last)
        guard = Guard(self.bus, phase, c)
        q = next((p for p in increments(last, route["segments"][phase], 2) if p != last), None)
        require(q is not None, "A1 접근 경로 없음")
        self.watch()
        require(
            prepare_move(
                self.bus, last, q, before_write=lambda last=last: self.before_goal(last, guard)
            )
            is not None,
            "A1 첫 목표 전 검사 실패",
        )
        self.log("checked_before_write", pocket="A1", phase=phase, step_ticks=distance(last, q))

    def cycle(self, doc, profile, srcmap, dstmap):
        label = doc["pocket"]
        last, pick, route, c = self.prepare_cycle(doc, profile, srcmap, dstmap)
        for phase in PHASES[1:]:
            self.watch()
            self.verify_drive(profile, last)
            guard = Guard(self.bus, phase, c)
            points = route["segments"][phase]
            prev = last
            self.log("begin", pocket=label, phase=phase)
            last = self.execute(phase, prev, points, guard)
            adjust(route, phase, last, c)
            self.log("reached", pocket=label, phase=phase, position=last, contact=guard.hit)
            if phase == "LIFT":
                # Update the tray target before leaving the pickup area; never steer while closing.
                v = self.sense("transfer", guard, last)
                place = dstmap.apply(v[2:4])
                revised = corrected(doc, pick, place)
                adjust(revised, "GRASP", route["segments"]["GRASP"][-1], c)
                require(revised["segments"]["LIFT"][-1] == last, "경로 갱신 불연속")
                route = revised
                self.anchor = v
                self.log("updated", pocket=label, place=place.tolist())
        self.sense("seated", Guard(self.bus, "RETURN", c), last)
        self.log("confirmed", pocket=label)
        self.anchor = None

    def check_start(self, job):
        # Check the complete empty tray and the first bearing before the first write.
        require([doc["pocket"] for doc, *_ in job] == POCKETS, "전체 순서 불일치")
        self.end = time.monotonic() + self.cfg["cycle_timeout_s"]
        self.label = "A1"
        self.anchor = None
        self.watch()
        start = job[0][0]["segments"]["START"][0]
        require(distance(ready(self.bus, job[0][1]), start) <= 2, "A1 시작점 오차")
        for _, profile, *_ in job:
            self.verify_drive(profile, start)
            self.watch()
        guard = Guard(self.bus, "ABOVE", limits(job[0][1]))

        def poll():
            self.watch()
            require(
                distance(sample(self.bus, 1, GUARD), start) <= 2
                and values(self.bus, "Goal_Position") == start
                and not any(values(self.bus, "Moving")),
                "전체 포켓 검사 중 시작점 이탈",
            )
            guard.observe(start, final=True)

        for doc, profile, src, dst in job:
            label = doc["pocket"]
            try:
                vec = acquire(
                    self.cam,
                    self.tracker,
                    label,
                    "before",
                    poll,
                    self.cfg["supply_timeout_s"] if label == "A1" else 2.0,
                )
                route = corrected(doc, src.apply(vec[:2]), dst.apply(vec[2:4]))
                verify_envelope(route, limits(profile))
            except (ValueError, TimeoutError) as exc:
                raise ValueError("시작 전 검사 실패 " + label + " " + str(exc)) from exc
        poll()
        self.log("start_checked", count=len(job))

    def batch(self, job):
        self.check_start(job)
        for row in job:
            self.cycle(*row)
        self.log("complete", count=len(job))


def session(folder, loaded, run=False):
    cfg, tracker, job = loaded

    def log(event, **data):
        line = json.dumps(dict(t_ns=time.time_ns(), event=event, **data), ensure_ascii=False)
        print(line, flush=True)

    try:
        with (
            monitored_relay(parse_relay(cfg["relay"])) as interlock,
            Camera(cfg["camera"]) as cam,
            device() as bus,
        ):
            rt = Runtime(bus, cam, tracker, cfg, interlock, log)
            rt.rehearse(job)
            interlock()
            if not run:
                print("A1 첫 명령 직전 검사 통과. 모터 목표 전송 0건. 적재 검증은 별도입니다.")
                return
            require(sys.stdin.isatty() and sys.stdout.isatty(), "현장 터미널 필요")
            require(
                input("작업 구역 격리와 독립 정지 확인 후 RUN A1-B6 입력 > ") == "RUN A1-B6", "취소"
            )
            interlock()
            current, tracker, job = load_cell(folder)
            require(current == cfg, "점검 후 설정 변경. 다시 검사하세요.")
            # Never reuse observed poses after waiting for the operator.
            Runtime(bus, cam, tracker, current, interlock, log).batch(job)
    except BaseException as exc:
        log("aborted", reason=str(exc) or type(exc).__name__)
        raise


def main():
    import start

    return start.main(default_offline=True)


if __name__ == "__main__":
    sys.exit(main())
