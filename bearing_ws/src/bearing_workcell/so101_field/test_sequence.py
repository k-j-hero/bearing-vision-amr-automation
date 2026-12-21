import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from sequence import load_job, run_job
from so101 import AXES, POCKETS
from supervised import fingerprint
from test_lab import example


class BatchChecks(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        for label in POCKETS:
            self.save(label, example(label))
        self.job = load_job(self.dir)

    def save(self, label, route):
        p = self.dir / (label + ".json")
        p.write_text(json.dumps(route))
        profile = {k: dict.fromkeys(AXES, 100) for k in ["velocity_limit", "acceleration_limit"]}
        profile.update(
            pocket=label,
            route_sha256=fingerprint(p.read_bytes()),
            independent_stop_tested=True,
            clearance_verified=True,
            grip_verified=True,
            start_supported=True,
            cell_exclusive=True,
        )
        (self.dir / (label + ".review.json")).write_text(json.dumps(profile))

    def dry(self, confirm):
        self.events = []

        def play(label, phase, last, path):
            self.events.append((label, phase))
            return path[-1]

        return run_job(self.job, play, confirm, lambda *a: None)

    def test_12_cycles(self):
        self.assertEqual(self.dry(lambda *a: True), 12)
        self.assertEqual(len(self.events), 132)
        self.assertEqual(self.events[-1], ("B6", "RETURN"))

    def test_reject_mismatched_start(self):
        route = example("A5")
        route["segments"]["START"][0][0] += 1
        self.save("A5", route)
        with self.assertRaisesRegex(ValueError, "연결점"):
            load_job(self.dir)

    def test_stop_at_failed_grasp(self):
        with self.assertRaises(ValueError):
            self.dry(lambda l, p: (l, p) != ("A2", "GRASP"))
        self.assertEqual(self.events[-1], ("A2", "GRASP"))

    def test_no_continue_on_seat_failure(self):
        with self.assertRaises(ValueError):
            self.dry(lambda l, p: (l, p) != ("B3", "SEATED"))
        self.assertEqual(self.events[-1], ("B3", "RETURN"))

    def test_reject_missing_last_before_first(self):
        self.job.pop()
        with self.assertRaises(ValueError):
            self.dry(lambda *a: True)
        self.assertFalse(self.events)

    def test_missing_live_folder(self):
        with self.assertRaises(FileNotFoundError):
            load_job(self.dir / "absent")

    def test_modified_path(self):
        with (self.dir / "B6.json").open("a") as fp:
            fp.write(" ")
        with self.assertRaises(ValueError):
            load_job(self.dir)

    def test_capture_is_not_motion(self):
        from so101 import capture, validate
        from test_lab import Fake

        b = Fake()
        b.reg["Torque_Enable"] = [0] * 6
        path = self.dir / "measurement.json"
        with patch("time.sleep"), patch("builtins.print"):
            capture(b, "B3", path)
            with self.assertRaises(ValueError):
                capture(b, "B3", path)
        with self.assertRaises(ValueError):
            validate(json.loads(path.read_bytes()), "B3")
        self.assertEqual(b.writes, [])
