"""In-memory software tests, never open any Linux device."""

import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2 as cv
import numpy as np

from alignment import corrected, digest, field_files, load_cell
from automatic import Runtime
from live_vision import Camera, Tracker
from so101 import AXES, POCKETS
from test_lab import Fake, example


def data():
    pts = {p: [350 + 65 * (i % 3), 120 + 65 * (i // 3)] for i, p in enumerate(POCKETS)}
    rois = {
        "pockets": pts,
        "pick": [760, 450],
        "base": [[870, 170], [980, 300], [927, 180]],
        "marker": [[650, 450], [650, 530], [570, 530]],
        "A": [[320, 45], [405, 45], [530, 45]],
        "B": [[320, 390], [420, 390], [520, 390]],
    }
    cfg = {
        "version": 1,
        "reviewed_for_automatic_motion": True,
        "protected_cell_verified": True,
        "feeder_isolated": True,
        "camera": "/dev/v4l/by-id/SOFTWARE-TEST-ONLY",
        "relay": {"chip": "/dev/gpiochip9999", "offset": 99999, "active_level": 0},
        "match_min": 0.78,
        "class_gap": 0.08,
        "stable_px": 0.55,
        "drift_px": 0.6,
        "seat_px": 0.7,
        "empty_mae": 12,
        "supply_timeout_s": 10,
        "cycle_timeout_s": 200,
        "step_interval_s": 0.025,
        "regions": rois,
    }
    rng = np.random.default_rng(123)
    empty = rng.integers(40, 180, size=(720, 1280), dtype=np.uint8)
    full = empty.copy()
    for x, y in pts.values():
        full[y - 17 : y + 17, x - 17 : x + 17] = rng.integers(0, 220, size=(34, 34))
    full[425:475, 735:785] = 135
    return cfg, empty, full


def fixtures(folder):
    cfg, e, f = data()
    cv.imwrite(str(folder / "empty.png"), e)
    cv.imwrite(str(folder / "full.png"), f)
    spec = {
        "observations": [
            [x, y, x, y, 0, 0, 0] for x, y in [(0, 0), (2, 0), (-2, 0), (0, 2), (0, -2)]
        ],
        "radius_px": 1.3,
        "max_delta_tick": 2,
    }
    maps = {"shared_pick": spec}
    for label in POCKETS:
        raw = folder / (label + ".json")
        raw.write_text(json.dumps(example(label)))
        contact = {
            "verified_on_device": True,
            "abs_load_max": dict.fromkeys(AXES, 160),
            "open_max": 8,
            "hold_min": 25,
            "touch_min": 40,
            "grip_min_tick": 2178,
            "grip_max_tick": 2181,
        }
        p = {
            "pocket": label,
            "route_sha256": digest(raw),
            "contact": contact,
            "velocity_limit": dict.fromkeys(AXES, 100),
            "acceleration_limit": dict.fromkeys(AXES, 100),
            "independent_stop_tested": True,
            "clearance_verified": True,
            "grip_verified": True,
            "start_supported": True,
            "cell_exclusive": True,
        }
        (folder / (label + ".review.json")).write_text(json.dumps(p))
        maps[label] = {"pick": "shared_pick", "place": spec}
    (folder / "maps.json").write_text(json.dumps(maps))
    cfg["sha256"] = {k: digest(folder / k) for k in field_files()}
    (folder / "cell.json").write_text(json.dumps(cfg))


class Source:
    def __init__(self, frames):
        self.frames = iter(frames)
        self.frame = None
        self.seq = 0

    def latest(self):
        return self.seq, time.monotonic(), self.frame

    def next(self, *a):
        self.frame = next(self.frames)
        self.seq += 1
        return self.latest()


class Servos(Fake):
    def sync_write(self, *a, **kw):
        super().sync_write(*a, **kw)
        self.reg["Present_Load"] = [0] * 5 + [45 if self.reg["Goal_Position"][5] <= 2180 else 0]


class LiveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg, cls.empty, cls.full = data()
        cls.tracker = Tracker(cls.empty, cls.full, cls.cfg)

    def job(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            fixtures(folder)
            return load_cell(folder)

    def test_camera_contract(self):
        tracker = self.tracker
        v = tracker.observe(self.empty, "A1", "before")
        self.assertLess(np.max(abs(v)), 1e-5)
        tracker.observe(self.full, "B6", "seated")
        with self.assertRaises(ValueError):
            tracker.observe(self.full, "B6", "before")
        with self.assertRaises(ValueError):
            tracker.observe(self.empty, "A1", "seated")
        with self.assertRaises(ValueError):
            tracker.observe(np.zeros_like(self.empty), "A1", "before")
        tmp = self.empty.copy()
        tmp[410:490, 720:800] = self.full[410:490, 720:800]
        self.assertIsNone(tracker.observe(tmp, "A1", "before"))

    def test_pixel_to_goal(self):
        _cfg, tr, job = self.job()
        doc, _, a, b = job[0]
        frame = self.empty.copy()
        frame[405:495, 710:810] = np.roll(frame[405:495, 710:810], 1, axis=1)
        v = tr.observe(frame, "A1", "before")
        path = corrected(doc, a.apply(v[:2]), b.apply([0, 1]))["segments"]
        s = doc["segments"]
        self.assertEqual(path["GRASP"][-1][0], s["GRASP"][-1][0] + 1)
        self.assertEqual(path["RELEASE"][-1][1], s["RELEASE"][-1][1] + 1)
        self.assertEqual(path["RETURN"][-1], s["RETURN"][-1])
        with self.assertRaises(ValueError):
            a.apply([2, 0])
        with self.assertRaises(ValueError):
            b.apply([0, np.nan])

    def test_stale(self):
        cam = Camera("non-device")
        cam.last = (1, time.monotonic() - 1, self.empty)
        with self.assertRaises(ValueError):
            cam.latest()

    def test_stops_pre_write(self):
        cfg, tr, job = self.job()
        servo = Servos()
        cam = Source([self.empty] * 3)
        cam.frame = self.empty

        def trip():
            raise ValueError("relay loss")

        unit = Runtime(servo, cam, tr, cfg, trip, lambda *a, **k: None)
        with self.assertRaisesRegex(ValueError, "relay loss"):
            unit.batch(job)
        self.assertFalse(servo.writes)

    def test_changed_artifact(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            fixtures(d)
            (d / "B6.review.json").write_text("{}")
            with self.assertRaisesRegex(ValueError, "변경"):
                load_cell(d)

    def test_load_during_run(self):
        cfg, tr, job = self.job()
        servo = Servos()
        cam = Source([self.empty] * (36 + 6))
        cam.frame = self.empty

        def log(event, **k):
            if k.get("phase") == "LIFT" and event == "begin":
                servo.reg["Present_Load"] = [0] * 6

        unit = Runtime(servo, cam, tr, cfg, lambda: None, log)
        with patch("time.sleep"), self.assertRaisesRegex(ValueError, "파지 부하 이탈"):
            unit.batch(job)
        self.assertEqual(servo.writes[-1]["gripper"], 2180)

    def test_relay_drop_after_read(self):
        cfg, tr, job = self.job()
        servo = Servos()
        cam = Source([self.empty] * (36 + 6))
        cam.frame = self.empty

        def relay():
            if len(servo.writes) >= 3:
                raise ValueError("relay loss")

        unit = Runtime(servo, cam, tr, cfg, relay, lambda *a, **k: None)
        with patch("time.sleep"), self.assertRaisesRegex(ValueError, "relay loss"):
            unit.batch(job)
        self.assertEqual(len(servo.writes), 3)

    def test_12_measured_cycles(self):
        cfg, tr, job = self.job()
        servo = Servos()
        log = []

        def frames():
            current = self.empty.copy()
            for _ in range(36):
                yield current
            for p in POCKETS:
                for _ in range(6):
                    yield current
                x, y = cfg["regions"]["pockets"][p]
                current = current.copy()
                current[y - 17 : y + 17, x - 17 : x + 17] = self.full[
                    y - 17 : y + 17, x - 17 : x + 17
                ]
                current[410:490, 720:800] = self.full[410:490, 720:800]
                for _ in range(3):
                    yield current
                current = current.copy()
                current[410:490, 720:800] = self.empty[410:490, 720:800]

        cam = Source(frames())
        cam.frame = self.empty
        unit = Runtime(servo, cam, tr, cfg, lambda: None, lambda event, **k: log.append((event, k)))
        with patch("time.sleep"):
            unit.batch(job)
        self.assertEqual([d["pocket"] for ev, d in log if ev == "confirmed"], POCKETS)
        self.assertEqual(min(q["gripper"] for q in servo.writes), 2180)
        self.assertEqual(len([k for ev, k in log if ev == "reached"]), 132)
        self.assertEqual(log[-1][0], "complete")

    def test_seat_failure_blocks_next(self):
        cfg, tr, job = self.job()
        bus = Servos()
        cam = Source([self.empty] * (36 + 9))
        cam.frame = self.empty
        events = []
        rt = Runtime(bus, cam, tr, cfg, lambda: None, lambda event, **d: events.append((event, d)))
        with patch("time.sleep"), self.assertRaisesRegex(ValueError, "점유"):
            rt.batch(job)
        self.assertTrue(bus.writes)
        self.assertEqual({d["pocket"] for ev, d in events if "pocket" in d}, {"A1"})
        self.assertNotIn("complete", [ev for ev, d in events])

    def test_camera_lost_during_motion(self):
        cfg, tr, job = self.job()
        bus = Servos()
        cam = Source([self.empty] * (36 + 6))
        cam.frame = self.empty
        latest = cam.latest

        def lose():
            if len(bus.writes) >= 2:
                raise TimeoutError("영상 정지")
            return latest()

        cam.latest = lose
        rt = Runtime(bus, cam, tr, cfg, lambda: None, lambda *a, **k: None)
        with patch("time.sleep"), self.assertRaises(TimeoutError):
            rt.batch(job)
        self.assertEqual(len(bus.writes), 2)

    def test_drive_settings_loss(self):
        cfg, tr, job = self.job()
        bus = Servos()
        cam = Source([self.empty] * (36 + 6))
        cam.frame = self.empty

        def log(ev, **k):
            if ev == "observed":
                bus.reg["Goal_Velocity"] = [0] * 6

        rt = Runtime(bus, cam, tr, cfg, lambda: None, log)
        with patch("time.sleep"), self.assertRaisesRegex(ValueError, "속도"):
            rt.batch(job)
        self.assertFalse(bus.writes)

    def test_actual_corrected_commands(self):
        cfg, tr, job = self.job()
        bus = Servos()
        before = self.empty.copy()
        before[405:495, 710:810] = np.roll(self.empty[405:495, 710:810], 1, axis=1)
        shifted = before.copy()
        shifted[26:230, 290:560] = np.roll(before[26:230, 290:560], 1, axis=0)
        cfg["drift_px"] = 1.0
        # Shift is first seen at the stationary lift checkpoint.
        cam = Source([before] * (36 + 3) + [shifted] * 3 + [self.full] * 3)
        cam.frame = before
        events = []

        def log(ev, **d):
            events.append((ev, d))
            if ev == "reached" and d["phase"] == "RELEASE":
                raise RuntimeError("test finished")

        rt = Runtime(bus, cam, tr, cfg, lambda: None, log)
        with patch("time.sleep"), self.assertRaisesRegex(RuntimeError, "test finished"):
            rt.batch(job)
        seen = {d["phase"]: d["position"] for ev, d in events if ev == "reached"}
        self.assertEqual(seen["DESCEND"][0], 2021)
        self.assertEqual(seen["LOWER"][1], 2001)
        self.assertEqual(seen["GRASP"][-1], 2180)


if __name__ == "__main__":
    unittest.main()
