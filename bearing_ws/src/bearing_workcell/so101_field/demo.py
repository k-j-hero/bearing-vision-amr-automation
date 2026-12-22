"""Exercise production Runtime with simulated images and in-memory bus. No hardware."""

import tempfile
from pathlib import Path
from unittest.mock import patch

import numpy as np

from alignment import load_cell
from automatic import Runtime
from so101 import POCKETS
from test_live import Servos, Source, data, fixtures


def simulate(virtual_bus=None, *, manual_feed=False, repeat=False):
    if virtual_bus is not None:
        import re

        if not re.fullmatch(r"/dev/pts/\d+", virtual_bus.port):
            raise ValueError("Demo only accepts a Linux PTY")
    manual_feed = manual_feed or repeat
    cfg, empty, full = data()
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        fixtures(folder)
        cfg, tracker, job = load_cell(folder)

    def batch_frames():
        current = empty.copy()
        initial = current
        if manual_feed:
            initial = current.copy()
            initial[405:495, 710:810] = full[405:495, 710:810]
        for _ in range(36):
            yield initial
        for i, p in enumerate(POCKETS):
            if manual_feed:
                waiting = current.copy()
                waiting[405:495, 710:810] = full[405:495, 710:810]
                yield waiting
                yield waiting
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

    cfg.update(protected_tray_exchange_verified=True, tray_reload_timeout_s=60)

    def frames():
        yield from batch_frames()
        if repeat:
            yield from [full] * 3
            ready = empty.copy()
            ready[405:495, 710:810] = full[405:495, 710:810]
            yield from [ready] * 3
            yield from batch_frames()

    class DemoComplete(Exception):
        pass

    cam = Source(frames())
    cam.frame = empty
    servo = Servos() if virtual_bus is None else virtual_bus
    events = []

    def report(event, **kw):
        events.append((event, kw))
        if event == "waiting_for_bearing":
            print(kw["pocket"], "베어링 대기")
        if event == "observed":
            print(kw["pocket"], "입력 보정", kw["pick"], end=" ")
        if event == "confirmed":
            print("안착 확인")
        if event == "empty_trays_confirmed":
            print("두 트레이 비움 확인. A1 재개")
        if repeat and event == "complete" and sum(e == "complete" for e, _ in events) == 2:
            raise DemoComplete

    def run():
        if repeat:
            try:
                r.repeat(job, lambda: None)
            except DemoComplete:
                pass
        else:
            r.batch(job)

    r = Runtime(servo, cam, tracker, cfg, lambda: None, report, manual_feed=manual_feed)
    print("모의 장치 시험 · 실물 전송 없음")
    if virtual_bus is None:
        with patch("time.sleep"):
            run()
        print("모의 서보 전송", len(servo.writes), "회")
    else:
        run()
    assert [d["pocket"] for ev, d in events if ev == "confirmed"] == POCKETS * (2 if repeat else 1)
    print("완료 단계", sum(e == "reached" for e, _ in events))


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manual-feed", action="store_true")
    parser.add_argument("--repeat", action="store_true")
    args = parser.parse_args()
    simulate(manual_feed=args.manual_feed, repeat=args.repeat)
