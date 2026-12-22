"""Only recorded images, generated test files and virtual motors."""
import json
import tempfile
import unittest
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import Mock, patch
from types import SimpleNamespace

import cv2 as cv
import numpy as np

import automatic
from a1 import check_seat, locate, rehearse, survey
from alignment import digest, field_files, load_cell
from jetson_bus import JetsonBus, signed
from offsets import ref
from live_vision import Tracker
from so101 import AXES, PHASES, POCKETS, load
from test_live import Servos, Source, data, fixtures


class Trial(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        fixtures(self.d)
        cfg = load(self.d / "cell.json")
        cfg["a1_only"] = True
        del cfg["regions"]["B"]
        for p in POCKETS[1:]:
            del cfg["regions"]["pockets"][p]
            for ext in (".json", ".review.json"):
                (self.d / (p + ext)).unlink()
        cfg["sha256"] = {name: digest(self.d / name) for name in field_files(a1_only=True)}
        (self.d / "cell.json").write_text(json.dumps(cfg))
        self.loaded = load_cell(self.d, a1_only=True)
        self.bus = Servos()
        _, self.empty, self.full = data()

    def launch(self, answer, final, virtual_bus=None):
        if virtual_bus is not None:
            import re
            if not re.fullmatch(r"/dev/pts/\d+", virtual_bus.port):
                raise ValueError("PTY only")
        cam = Source([self.empty] * 15 + [final] * 3)
        cam.frame = self.empty
        with (
            patch("automatic.Camera", return_value=nullcontext(cam)),
            patch("automatic.site_contact", return_value=nullcontext(lambda: True)),
            patch("sys.stdin.isatty", return_value=True),
            patch("sys.stdout.isatty", return_value=True),
            patch("time.sleep") if virtual_bus is None else nullcontext(),
            patch("builtins.input", return_value=answer),
            patch("builtins.print") as output,
        ):
            automatic.session(self.d, self.loaded, run=True, a1_only=True,
                              open_bus=lambda: nullcontext(virtual_bus or self.bus))
        return [json.loads(c.args[0]) for c in output.call_args_list]

    def test_rehearse_with_torque_off_and_unconfigured_relay(self):
        cfg = self.loaded[0]
        cfg.update(reviewed_for_automatic_motion=False, protected_cell_verified=False,
                   feeder_isolated=False, relay={"chip": None, "offset": None, "active_level": None})
        (self.d / "cell.json").write_text(json.dumps(cfg))
        self.bus.reg["Torque_Enable"] = [0] * 6
        cam = Source([self.empty] * 3)
        cam.frame = self.empty
        with (
            patch("a1.device", return_value=nullcontext(self.bus)) as open_bus,
            patch("a1.Camera", return_value=nullcontext(cam)),
            patch("automatic.site_contact", side_effect=AssertionError("relay opened")),
            patch("time.sleep"),
        ):
            rehearse(self.d, cfg)
        open_bus.assert_called_once_with()
        self.assertFalse(self.bus.writes)
        with self.assertRaisesRegex(ValueError, "자동 운전 검증"):
            load_cell(self.d, a1_only=True)

    def test_missing_route_stops_before_opening_devices(self):
        (self.d / "A1.json").unlink()
        with patch("a1.device") as open_bus, patch("a1.Camera") as camera:
            with self.assertRaisesRegex(ValueError, "A1.json 없음"):
                rehearse(self.d, self.loaded[0])
        open_bus.assert_not_called()
        camera.assert_not_called()

    def test_single_session(self):
        # Only A1 changes, all other pockets stay empty.
        final = self.empty.copy()
        final[95:145, 325:375] = self.full[95:145, 325:375]
        final[425:475, 735:785] = self.full[425:475, 735:785]
        events = self.launch("RUN A1", final)
        self.assertTrue(self.bus.writes)
        self.assertEqual([e["phase"] for e in events if e["event"] == "reached"], PHASES[1:])
        self.assertEqual({e["pocket"] for e in events if "pocket" in e}, {"A1"})
        self.assertEqual(events[-1]["event"], "complete")
        self.assertEqual(events[-1]["count"], 1)

    def test_scan_occupied(self):
        t = self.loaded[1]
        pos = survey(self.full, t)
        np.testing.assert_allclose(pos, [t.rois["pockets"]["A1"]], atol=0.1)
        still_supplied = self.full.copy()
        still_supplied[425:475, 735:785] = self.empty[425:475, 735:785]
        with self.assertRaises(ValueError):
            survey(still_supplied, t)

    def test_missing_part_at_end(self):
        with self.assertRaisesRegex(ValueError, "점유"):
            self.launch("RUN A1", self.empty)

    def test_reject_same_reference(self):
        with self.assertRaisesRegex(ValueError, "점유"):
            check_seat(self.d, self.loaded[0], self.empty)

    def test_wrong_confirmation(self):
        with self.assertRaisesRegex(ValueError, "취소"):
            self.launch("RUN A1-B6", self.full)
        self.assertFalse(self.bus.writes)

    def test_batch_cannot_use_single(self):
        with self.assertRaisesRegex(ValueError, "불일치"):
            load_cell(self.d)
        with self.assertRaisesRegex(ValueError, "불일치"):
            automatic.session(self.d, self.loaded, run=True)

    def test_no_extra_rows(self):
        cfg, tr, job = self.loaded
        unit = automatic.Runtime(self.bus, None, tr, cfg, lambda: None, print)
        with self.assertRaisesRegex(ValueError, "순서"):
            unit.batch(job * 2)
        self.assertFalse(self.bus.writes)


class AdapterTests(unittest.TestCase):
    def test_diagnostic_has_no_write(self):
        port = Mock()
        bus = JetsonBus(port, 0.05)
        with self.assertRaises(ValueError):
            bus.sync_write("Goal_Position", dict.fromkeys(AXES, 2100), normalize=False)
        port._positions.assert_not_called()

    def test_no_torque_command(self):
        port = Mock()
        bus = JetsonBus(port, 0.05, allow_goals=True)
        with self.assertRaises(ValueError):
            bus.sync_write("Torque_Enable", dict.fromkeys(AXES, 1), normalize=False)
        port._positions.assert_not_called()

    def test_signed(self):
        self.assertEqual(signed(3979, 11), -1931)
        self.assertEqual(signed(1069, 10), -45)
        with self.assertRaises(ValueError):
            signed(2048, 10)

    def test_noisy_offset_is_measured_only_in_a1(self):
        tracker = SimpleNamespace(empty=ref, rois={"pick": [991, 508]},
                                  cfg={"match_min": 0.8, "stable_px": 0.55})
        img = cv.warpAffine(ref, np.float32([[1, 0, -3.5], [0, 1, 6.35]]), (1280, 720))
        noise = np.random.default_rng(3).normal(0, 15, ref.shape)
        shifted = np.clip(img + noise, 0, 255).astype(np.uint8)
        with self.assertRaises(ValueError):
            Tracker.source(tracker, shifted, None)
        tracker.cfg["a1_only"] = True
        np.testing.assert_allclose(Tracker.source(tracker, shifted, None), [-3.5, 6.35], atol=0.25)
        with self.assertRaises(ValueError):
            Tracker.source(tracker, np.zeros_like(ref), None)

    def test_scan(self):
        pick, a1 = locate(ref)
        np.testing.assert_allclose(pick, [991, 508], atol=0.1)
        np.testing.assert_allclose(a1, [620, 364], atol=0.1)
        moved = ref.copy()
        moved[430:590, 900:1080] = np.roll(moved[430:590, 900:1080], -12, axis=1)
        np.testing.assert_allclose(locate(moved)[0], pick + [-12, 0], atol=0.1)
        moved[430:590, 900:1080] = 128
        with self.assertRaises(ValueError):
            locate(moved)
