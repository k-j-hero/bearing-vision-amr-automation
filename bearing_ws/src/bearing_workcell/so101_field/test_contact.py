import unittest
from unittest.mock import patch

from contact import AXES, Guard, adjust, limits, validate, verify_envelope
from supervised import advance
from test_lab import Fake, example


class ContactTests(unittest.TestCase):
    def setUp(self):
        self.bus = Fake()
        self.c = {
            "verified_on_device": True,
            "abs_load_max": dict.fromkeys(AXES, 160),
            "hold_min": 25,
            "open_max": 8,
            "touch_min": 40,
            "grip_min_tick": 2178,
            "grip_max_tick": 2181,
        }
        self.route = example()
        self.pos = self.route["segments"]["GRASP"][-1][:5] + [2180]
        self.bus.reg.update(
            Present_Position=self.pos, Goal_Position=self.pos, Present_Load=[0] * 5 + [45]
        )
        self.g = Guard(self.bus, "GRASP", self.c)

    def test_contact(self):
        verify_envelope(self.route, limits({"contact": self.c}))
        self.assertTrue(self.g.observe(self.pos))
        adjust(self.route, "GRASP", self.pos, self.c)
        validate(self.route, "A1")
        for seg in ["GRASP", "LIFT", "TRANSFER", "INSERT", "LOWER", "RELEASE"]:
            self.assertTrue(all(q[5] >= 2180 for q in self.route["segments"][seg]))
        self.assertEqual(self.route["segments"]["RELEASE"][-1][5], 2190)

    def test_early_contact_no_extra_goal(self):
        with (
            patch("sys.stdin.fileno", return_value=8),
            patch("termios.tcgetattr"),
            patch("termios.tcsetattr"),
            patch("tty.setcbreak"),
            patch("select.select", side_effect=[([], [], []), ([8], [], [])]),
            patch("os.read", return_value=b" "),
        ):
            self.assertEqual(
                advance(self.bus, self.pos, self.route["segments"]["GRASP"], self.g), self.pos
            )
        self.assertFalse(self.bus.writes)

    def test_outside_width(self):
        with self.assertRaises(ValueError):
            self.g.observe(self.pos[:5] + [2187])

    def test_wall(self):
        self.bus.reg["Present_Load"][2] = -165
        with self.assertRaises(ValueError):
            self.g.observe(self.pos)

    def test_missing_grip(self):
        self.bus.reg["Present_Load"] = [0] * 6
        with self.assertRaises(ValueError):
            self.g.observe(self.pos, True)

    def test_lost(self):
        self.bus.reg["Present_Load"] = [0] * 6
        with self.assertRaises(ValueError):
            Guard(self.bus, "TRANSFER", self.c).observe(self.pos)

    def test_unreleased(self):
        with self.assertRaises(ValueError):
            Guard(self.bus, "RELEASE", self.c).observe(self.pos, True)

    def test_early_obstacle(self):
        with self.assertRaises(ValueError):
            Guard(self.bus, "DESCEND", self.c).observe(self.pos)

    def test_unverified(self):
        self.c["verified_on_device"] = False
        with self.assertRaises(ValueError):
            limits({"contact": self.c})

    def test_bad_limits(self):
        self.c["touch_min"] = 1000
        with self.assertRaises(ValueError):
            limits({"contact": self.c})
