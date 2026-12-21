"""No devices. Run the Jetson protocol over local pipes and startup on fake servos."""

import io
import json
import sys
import tempfile
import time
import unittest
from contextlib import nullcontext, redirect_stderr, redirect_stdout
from pathlib import Path
from unittest.mock import patch

import automatic
import start
from jetson_reader import config_candidates
from relay import JetsonFeedback, parse_relay, site_contact
from test_live import Servos, Source, data, fixtures


class FeedbackTests(unittest.TestCase):
    spec = {"type": "jetson_gpio", "chip": "/dev/gpiochip9999", "offset": 5000, "active_level": 0}

    def test_invalid_mapping(self):
        for field, v in [("offset", None), ("chip", "bad"), ("active_level", True), ("offset", -1)]:
            with self.assertRaises((ValueError, TypeError)):
                parse_relay({**self.spec, field: v})
        self.assertIsInstance(parse_relay(self.spec), JetsonFeedback)

    def test_find_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d / "permit.json").write_text('{"chip":null,"offset":null,"active_level":null}')
            (d / "cell.json").write_text(json.dumps({"relay": self.spec}))
            rows = list(config_candidates([d, d]))
            self.assertEqual(len(rows), 2)
            self.assertEqual(sum(x["line"] is not None for x in rows), 1)

    def monitor(self, script):
        cmd = [sys.executable, "-B", "-u", "-c", script]
        stub = patch("jetson.command", return_value=cmd)
        stub.start()
        self.addCleanup(stub.stop)
        return site_contact(parse_relay(self.spec))

    def test_remote_loss_latched(self):
        script = """import sys,time
from jetson_reader import serve
start=time.monotonic()
serve(lambda:int(.18<time.monotonic()-start<.26),0,sys.stdin.buffer,sys.stdout.buffer)
"""
        with self.monitor(script) as active:
            self.assertTrue(active())
            time.sleep(0.32)
            self.assertFalse(active())
            self.assertFalse(active())

    def test_unasserted_at_connect(self):
        with self.assertRaises((ValueError, ConnectionError)):
            with self.monitor("print('READY');print('STOP')"):
                self.fail("unexpected enable")

    def test_timeout_or_wrong_response(self):
        for answer in ["time.sleep(1)", "print('OK 5')"]:
            script = "import time; print('READY'); input(); " + answer
            with self.assertRaises((ValueError, ConnectionError)):
                with self.monitor(script):
                    self.fail("unexpected enable")

    def test_lost_ssh(self):
        script = "import time;print('READY');print('OK '+input());time.sleep(.06)"
        with self.monitor(script) as active:
            time.sleep(0.2)
            self.assertFalse(active())


class StartupTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        fixtures(self.d)
        self.bus = Servos()
        self.enabled = True
        _, e, _f = data()
        self.frames = Source([e] * 80)
        self.frames.frame = e
        self.output = io.StringIO()
        self.output.isatty = lambda: True

    def launch(self, run=False, answer=None):
        with (
            patch("automatic.Camera", return_value=nullcontext(self.frames)),
            patch("automatic.device", return_value=nullcontext(self.bus)),
            patch("automatic.site_contact", return_value=nullcontext(lambda: self.enabled)),
            patch("sys.stdin.isatty", return_value=True),
            patch("time.sleep"),
            patch("builtins.input", side_effect=answer) as ask,
            redirect_stdout(self.output),
            redirect_stderr(self.output),
        ):
            code = start.main(argv=[str(self.d)] + (["--run"] if run else []))
        self.assertEqual(self.bus.writes, [])
        return code, ask

    def test_rehearsal_does_not_write(self):
        with patch.object(automatic, "move", side_effect=AssertionError("move invoked")):
            code, ask = self.launch()
        self.assertEqual(code, 0, self.output.getvalue())
        ask.assert_not_called()
        self.assertIn("checked_before_write", self.output.getvalue())

    def test_wrong_motor_state_before_prompt(self):
        self.bus.reg["Torque_Enable"] = [0] * 6
        code, ask = self.launch(True)
        self.assertEqual(code, 2)
        ask.assert_not_called()

    def test_interlock_lost_during_confirmation(self):
        def drop(_):
            self.enabled = False
            return "RUN A1-B6"

        code, ask = self.launch(True, drop)
        ask.assert_called_once()
        self.assertEqual(code, 2)
        self.assertIn("방호 입력 상실", self.output.getvalue())

    def test_changed_route_during_confirmation(self):
        def change(_):
            (self.d / "B6.json").write_text("{}")
            return "RUN A1-B6"

        code, ask = self.launch(True, change)
        ask.assert_called_once()
        self.assertEqual(code, 2)
        self.assertIn("검토 이후 변경", self.output.getvalue())

    def test_cancel(self):
        code, ask = self.launch(True, lambda _: "")
        ask.assert_called_once()
        self.assertEqual(code, 2)
        self.assertIn("취소", self.output.getvalue())
