"""Optional measured contact envelope. Never infers a force from servo ticks."""

import time

from so101 import AXES, GUARD, distance, require, sample, validate, values


def limits(profile):
    if "contact" not in profile:
        return None
    c = profile["contact"]
    require(c.get("verified_on_device") is True, "실물 접촉 범위 미검증")
    caps = c["abs_load_max"]
    require(
        set(caps) == set(AXES) and all(type(n) is int and 0 < n < 1024 for n in caps.values()),
        "축별 하중 한계 오류",
    )
    fields = ["open_max", "hold_min", "touch_min", "grip_min_tick", "grip_max_tick"]
    require(all(type(c[k]) is int for k in fields), "실측 정수값 필요")
    require(
        0 <= c["open_max"] < c["hold_min"] <= c["touch_min"] < caps["gripper"], "접촉 범위 오류"
    )
    require(0 < c["grip_min_tick"] <= c["grip_max_tick"] < 4096, "파지 위치 범위 오류")
    return c


def verify_envelope(doc, c):
    if not c:
        return
    seg = doc["segments"]
    low = seg["GRASP"][-1][5]
    high = seg["DESCEND"][-1][5]
    require(low <= c["grip_min_tick"] <= c["grip_max_tick"] < high - 8, "검증 경로 밖 접촉 구간")
    require(seg["RELEASE"][-1][5] > c["grip_max_tick"] + 8, "해제 가능 폭 부족")
    for phase, sign in [("GRASP", -1), ("RELEASE", 1)]:
        p = high if phase == "GRASP" else low
        for q in seg[phase]:
            require((q[5] - p) * sign >= 0, "집게 이동 방향 반전")
            p = q[5]


def adjust(doc, phase, actual, c):
    path = doc["segments"]
    expected = path[phase][-1]
    if actual == expected:
        return
    require(
        c
        and phase == "GRASP"
        and expected[:5] == actual[:5]
        and expected[5] <= actual[5]
        and c["grip_min_tick"] <= actual[5] <= c["grip_max_tick"],
        "검증된 파지 범위 밖에서 정지",
    )
    # Use the first confirmed contact width, never issue a narrower goal.
    for name in ("GRASP", "LIFT", "TRANSFER", "INSERT", "LOWER", "RELEASE"):
        path[name] = [p[:5] + [max(p[5], actual[5])] for p in path[name]]
    validate(doc, doc["pocket"])


class Guard:
    def __init__(self, bus, phase, c):
        self.bus = bus
        self.phase = phase
        self.c = c
        self.hit = False

    def read(self):
        data = values(self.bus, "Present_Load")
        for name, v in zip(AXES, data, strict=True):
            require(abs(v) < self.c["abs_load_max"][name], name + " 부하 초과. 추가 전송 중단")
        return abs(data[5])

    def observe(self, target, final=False):
        c = self.c
        load = self.read()
        if self.phase == "GRASP":
            if load >= c["touch_min"]:
                begin = time.monotonic()
                require(
                    c["grip_min_tick"] <= target[5] <= c["grip_max_tick"], "예상 위치 밖 선접촉"
                )
                for _ in range(3):
                    time.sleep(0.02)
                    q = sample(self.bus, 1, GUARD)
                    require(
                        distance(q, target) <= 2
                        and c["grip_min_tick"] <= q[5] <= c["grip_max_tick"]
                        and values(self.bus, "Goal_Position") == target,
                        "접촉 위치 불안정",
                    )
                    require(self.read() >= c["hold_min"], "일시 접촉. 파지 미확인")
                require(time.monotonic() - begin < 0.35, "접촉 판독 지연")
                self.hit = True
            elif final or self.hit:
                require(self.hit and load >= c["hold_min"], "파지 접촉 미확인")
        elif self.phase in ("LIFT", "TRANSFER", "INSERT", "LOWER"):
            require(load >= c["hold_min"], "파지 부하 이탈")
        elif self.phase != "RELEASE" or final:
            require(load <= c["open_max"], "예상 밖 접촉 또는 미분리")
        return self.hit
