"""Exercise production Runtime with simulated images and in-memory bus. No hardware."""

import tempfile
from pathlib import Path
from unittest.mock import patch

import numpy as np

from alignment import load_cell
from automatic import Runtime
from so101 import POCKETS
from test_live import Servos, Source, data, fixtures


def simulate(virtual_bus=None):
    if virtual_bus is not None:
        import re

        if not re.fullmatch(r"/dev/pts/\d+", virtual_bus.port):
            raise ValueError("Demo only accepts a Linux PTY")
    cfg, empty, full = data()
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        fixtures(folder)
        cfg, tracker, job = load_cell(folder)

    def frames():
        current = empty.copy()
        for _ in range(36):
            yield current
        for i, p in enumerate(POCKETS):
            current = current.copy()
            current[405:495, 710:810] = np.roll(
                empty[405:495, 710:810], 1 if i % 2 == 0 else -1, axis=1
            )
            for _ in range(6):
                yield current
            current = current.copy()
            x, y = cfg["regions"]["pockets"][p]
            current[y - 17 : y + 17, x - 17 : x + 17] = full[y - 17 : y + 17, x - 17 : x + 17]
            current[405:495, 710:810] = full[405:495, 710:810]
            for _ in range(3):
                yield current

    cam = Source(frames())
    cam.frame = empty
    servo = Servos() if virtual_bus is None else virtual_bus
    events = []

    def report(event, **kw):
        events.append((event, kw))
        if event == "observed":
            print(kw["pocket"], "입력 보정", kw["pick"], end=" ")
        if event == "confirmed":
            print("안착 확인")

    r = Runtime(servo, cam, tracker, cfg, lambda: None, report)
    print("모의 장치 시험 · 실물 전송 없음")
    if virtual_bus is None:
        with patch("time.sleep"):
            r.batch(job)
        print("모의 서보 전송", len(servo.writes), "회")
    else:
        r.batch(job)
    assert [d["pocket"] for ev, d in events if ev == "confirmed"] == POCKETS
    print("완료 단계", sum(e == "reached" for e, _ in events))


if __name__ == "__main__":
    simulate()
