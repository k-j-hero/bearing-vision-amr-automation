"""All tests use memory, no serial port."""

import unittest
from dataclasses import make_dataclass
from unittest.mock import patch

import supervised as run
from so101 import (
    AXES,
    CAL,
    OLD,
    PHASES,
    POCKETS,
    PORT,
    ROOT,
    Path,
    converted,
    identify,
    load,
    margins,
    monitor,
    stable,
    teach,
    validate,
)


def example(label="A1"):
    q = [2000] * 5 + [2190]
    seg = {"START": [q]}
    for name in PHASES[1:]:
        q = q.copy()
        if name in ("GRASP", "RELEASE"):
            q[5] += 12 if name == "RELEASE" else -12
        elif name == "RETURN":
            seg[name] = [seg["START"][0]]
            continue
        else:
            q[0] += 10 if name in ("ABOVE", "DESCEND", "TRANSFER", "INSERT", "LOWER") else -10
        seg[name] = [q]
    seg["RETURN"] = [[2010] + q[1:], seg["START"][0]]
    return {
        "format": "live-teach-1",
        "calibration": CAL,
        "pocket": label,
        "board": PORT,
        "segments": seg,
    }


class Fake:
    def __init__(self):
        self.writes = []
        self.reg = {
            "Present_Position": [2000] * 5 + [2190],
            "Goal_Position": [2000] * 5 + [2190],
            "Torque_Enable": [1] * 6,
            "Goal_Velocity": [10] * 6,
            "Acceleration": [10] * 6,
        }
        self.cal = CAL

    def read_calibration(self):
        cls = make_dataclass("C", list(CAL[AXES[0]]))
        return {k: cls(**v) for k, v in self.cal.items()}

    def sync_read(self, key, normalize):
        if normalize:
            raise RuntimeError()
        return dict(zip(AXES, self.reg.get(key, [0] * 6)))

    def sync_write(self, key, vals, normalize):
        if normalize or key != "Goal_Position":
            raise RuntimeError()
        self.writes.append(vals)
        self.reg[key] = self.reg["Present_Position"] = [vals[a] for a in AXES]


class Tests(unittest.TestCase):
    def setUp(self):
        self.bus = Fake()
        self.q = self.bus.reg["Present_Position"]
        self.nxt = [2002] + self.q[1:]
        self.p = {k: dict.fromkeys(AXES, 100) for k in ["velocity_limit", "acceleration_limit"]}

    def test_history(self):
        self.assertEqual([k for k in POCKETS if min(margins(converted(k))) < 0], ["A2"])
        self.assertEqual(converted("A2")[3], 2861)
        self.assertEqual(margins(converted("A5"))[3], 5)

    def test_teach_and_validate(self):
        import contextlib
        import io
        import tempfile

        doc = example()
        stream = [q for seg in list(doc["segments"].values())[1:] for q in seg]
        stops = [seg[-1] for seg in doc["segments"].values()]
        keys = [([], [], [])] * 0
        for seg in list(doc["segments"].values())[1:]:
            keys.extend([([], [], [])] * (len(seg) - 1))
            keys.append(([1], [], []))
        with (
            tempfile.TemporaryDirectory() as folder,
            patch("sys.stdin.isatty", return_value=True),
            patch("so101.stable", side_effect=stops),
            patch("so101.sample", side_effect=stream),
            patch("select.select", side_effect=keys),
            patch("builtins.input", return_value=""),
            contextlib.redirect_stdout(io.StringIO()),
        ):
            out = Path(folder) / "capture.json"
            teach(self.bus, "A1", out)
            validate(load(out), "A1")
            self.assertFalse(self.bus.writes)

    def test_approved_profile_bound_to_file(self):
        p = dict(
            self.p,
            pocket="A1",
            route_sha256=run.fingerprint(b"first"),
            independent_stop_tested=True,
            clearance_verified=True,
            grip_verified=True,
            start_supported=True,
            cell_exclusive=True,
        )
        run.check_profile(p, b"first", "A1")
        with self.assertRaises(ValueError):
            run.check_profile(p, b"changed", "A1")
        with self.assertRaises(ValueError):
            run.check_profile(p, b"first", "B1")

    def test_archive(self):
        live = load(ROOT / "data/readback.json")
        for a in AXES:
            row = live[a]
            raw = row["homing_raw"]
            self.assertEqual(CAL[a]["homing_offset"], -(raw & 2047) if raw & 2048 else raw)
            self.assertEqual(
                (row["low"], row["high"], row["motor_id"]),
                tuple(CAL[a][k] for k in ("range_min", "range_max", "id")),
            )
            self.assertFalse(row["torque"])

    def test_cycle12(self):
        for name in POCKETS:
            doc = example(name)
            validate(doc, name)
            b = Fake()
            prev = self.q
            for phase in PHASES[1:]:
                for step in run.increments(prev, doc["segments"][phase]):
                    run.move(b, prev, step)
                    prev = step
            self.assertEqual(prev, self.q)
            self.assertTrue(b.writes)

    def test_no_writes(self):
        identify(self.bus)
        with patch("time.sleep"):
            stable(self.bus)
        self.assertEqual(self.bus.writes, [])

    def test_invalid(self):
        for stage, index, x in [
            ("LOWER", 3, 2861),
            ("GRASP", 0, 2022 + 10),
            ("RELEASE", 5, 2160),
            ("START", 3, True),
            ("TRANSFER", 0, 2600),
            ("INSERT", 5, 2200),
        ]:
            doc = example()
            doc["segments"][stage][0][index] = x
            with self.assertRaises(ValueError):
                validate(doc, "A1")
        doc = example()
        with self.assertRaises(ValueError):
            validate(doc, "B1")
        del doc["segments"]["INSERT"]
        with self.assertRaises(ValueError):
            validate(doc, "A1")

    def test_refuse_template(self):
        with self.assertRaises(ValueError):
            run.check_profile(load(ROOT / "profile.template.json"), b"", "A1")

    def test_stale_calibration(self):
        self.bus.cal = {**CAL, "gripper": OLD["gripper"]}
        with self.assertRaises(ValueError):
            identify(self.bus)

    def test_stop(self):
        for key, value in [
            ("Torque_Enable", 0),
            ("Status", 1),
            ("Present_Position", 2100),
            ("Goal_Position", 2100),
        ]:
            b = Fake()
            b.reg[key] = [value] * 6
            with self.assertRaises(ValueError):
                run.move(b, self.q, self.nxt)
            self.assertFalse(b.writes)
        self.bus.sync_read = lambda *a, **k: {}
        with self.assertRaises(ValueError):
            run.move(self.bus, self.q, self.nxt)
        self.assertFalse(self.bus.writes)

    def test_speed(self):
        for reg, x in [
            ("Goal_Velocity", 0),
            ("Acceleration", 254),
            ("Goal_Time", 1),
            ("Operating_Mode", 1),
        ]:
            b = Fake()
            b.reg[reg] = [x] * 6
            with self.assertRaises(ValueError):
                run.ready(b, self.p)
            self.assertFalse(b.writes)

    def test_io_error(self):
        with patch.object(self.bus, "sync_read", side_effect=ConnectionError):
            with self.assertRaises(ConnectionError):
                run.move(self.bus, self.q, self.nxt)
        self.assertFalse(self.bus.writes)


if __name__ == "__main__":
    unittest.main()


class MonitorTests(unittest.TestCase):
    def test_monitor_reports_outside_limit_while_teach_sample_rejects(self):
        bus = Fake()
        bus.reg["Present_Position"][3] = 2865
        with patch("so101.select.select", return_value=([None], [], [])), patch("builtins.print") as output:
            monitor(bus, "A1")
        self.assertIn("wrist_flex 2865틱 (교시 866~2827틱)", str(output.call_args_list))
        with self.assertRaisesRegex(ValueError, "wrist_flex"):
            stable(bus)
        self.assertFalse(bus.writes)
