import tempfile
import time
import unittest
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import Mock, patch

import preflight
from alignment import load_cell
from automatic import Runtime
from test_live import Servos, Source, data, fixtures


class Checks(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.bus = Servos()

    def test_inspect_with_missing_cell_and_no_relay(self):
        with patch("preflight.device", return_value=nullcontext(self.bus)) as connect:
            r = preflight.run(self.d, online=True)
        connect.assert_called_once()
        codes = {v["code"] for v in r.rows}
        self.assertTrue(
            {"relay", "cell.json", "route.missing", "motor.ticks", "camera.references"} <= codes
        )
        self.assertFalse(self.bus.writes)

    def test_offline_evidence(self):
        with patch("preflight.device") as dev:
            r = preflight.run(self.d, snapshot=True)
        dev.assert_not_called()
        codes = {v["code"] for v in r.rows if v["state"] == "BLOCK"}
        self.assertTrue(
            {
                "history.wrist.A2",
                "history.wrist.A5",
                "history.design.A6",
                "history.design.B3",
                "history.camera.marker",
                "history.camera.B3",
                "motor.range",
                "motor.torque",
                "motor.speed",
                "motor.hold",
                "motor.acceleration",
            }
            <= codes
        )

    def setup_rt(self, frames):
        fixtures(self.d)
        cfg, tr, job = load_cell(self.d)
        cam = Source(frames)
        cam.frame = data()[1]
        rt = Runtime(self.bus, cam, tr, cfg, lambda: None, lambda *a, **k: None)
        rt.end = time.monotonic() + 20
        return rt, job

    def test_last_pocket_blocked_no_first_move(self):
        cfg, empty, full = data()
        x, y = cfg["regions"]["pockets"]["B6"]
        empty[y - 17 : y + 17, x - 17 : x + 17] = full[y - 17 : y + 17, x - 17 : x + 17]
        rt, job = self.setup_rt([empty] * 36)
        with self.assertRaisesRegex(ValueError, "B6"):
            rt.batch(job)
        self.assertFalse(self.bus.writes)

    def test_late_drive_profile_rejected_before_a1(self):
        rt, job = self.setup_rt([])
        job[-1][1]["velocity_limit"]["gripper"] = 5
        with self.assertRaisesRegex(ValueError, "속도"):
            rt.batch(job)
        self.assertFalse(self.bus.writes)

    def test_delayed_stop(self):
        rt, _job = self.setup_rt([])
        guard = Mock()
        self.bus.reg["Moving"] = [1] * 6

        def observe(q, final):
            self.bus.reg["Moving"] = [0] * 6

        guard.observe.side_effect = observe
        rt.settle(self.bus.reg["Goal_Position"], guard)
        self.assertEqual(
            [x.kwargs["final"] for x in guard.observe.call_args_list], [False, True, True, True]
        )

    def test_moving_timeout(self):
        rt, _job = self.setup_rt([])
        self.bus.reg["Moving"] = [1] * 6
        with self.assertRaises(TimeoutError):
            rt.settle(self.bus.reg["Goal_Position"], Mock())
        self.assertFalse(self.bus.writes)

    def test_wrong_goal_no_retry(self):
        rt, _job = self.setup_rt([])
        self.bus.reg["Goal_Position"] = [0] * 6
        with self.assertRaisesRegex(ValueError, "목표"):
            rt.settle(self.bus.reg["Present_Position"], Mock())
        self.assertFalse(self.bus.writes)
