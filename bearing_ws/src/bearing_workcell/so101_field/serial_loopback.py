"""Exercise LeRobot or Jetson transport exclusively on a Linux PTY."""

import os
import pty
import select
import struct
import threading
import tty
from unittest.mock import patch

import so101
from so101 import AXES, CAL, ROOT, load, values
from supervised import move


def run(full=False, *, jetson_a1=False, jetson_manual=False, repeat=False):
    jetson_manual = jetson_manual or repeat
    master, slave = pty.openpty()
    tty.setraw(slave)
    path = os.ttyname(slave)
    if not path.startswith("/dev/pts/"):
        raise RuntimeError("PTY required")
    stored = load(ROOT / "data/readback.json")
    regs = {}
    for i, axis in enumerate(AXES, 1):
        raw = stored[axis]
        calibration = CAL[axis]
        offset = calibration["homing_offset"]
        # Keep the synthetic snapshot valid for the active calibration, even
        # when the historical readback file describes a different one.
        raw["tick"] = min(max(raw["tick"], calibration["range_min"]), calibration["range_max"])
        regs[i] = bytearray(128)
        for j, v in [
            (3, 777),
            (9, calibration["range_min"]),
            (11, calibration["range_max"]),
            (31, offset if offset >= 0 else 2048 - offset),
            (56, raw["tick"]),
        ]:
            struct.pack_into("<H", regs[i], j, v)
        regs[i][5] = i
        regs[i][41] = raw["acceleration"]
    packets = []
    stopped = threading.Event()

    def frame(i, payload):
        reply = bytes([i, 2 + len(payload), 0]) + payload
        return b"\xff\xff" + reply + bytes([(~sum(reply)) & 255])

    def reply(cmd):
        i, fn = cmd[2], cmd[4]
        p = cmd[5:-1]
        packets.append(fn)
        if fn == 1:
            return frame(i, b"")
        if fn == 2:
            return frame(i, regs[i][p[0] : p[0] + p[1]])
        if fn == 130:
            return b"".join(frame(a, regs[a][p[0] : p[0] + p[1]]) for a in p[2:])
        if fn == 131 and p[:2] == bytes([42, 2]):
            for j in range(2, len(p), 3):
                a = p[j]
                regs[a][42:44] = regs[a][56:58] = p[j + 1 : j + 3]
                if a == 6:
                    regs[a][60] = 45 if int.from_bytes(p[j + 1 : j + 3], "little") <= 2180 else 0
            return b""
        raise RuntimeError("unexpected packet")

    def serve():
        buf = b""
        while not stopped.is_set():
            if not select.select([master], [], [], 0.04)[0]:
                continue
            buf += os.read(master, 1024)
            while len(buf) >= 4 and len(buf) >= 4 + buf[3]:
                n = 4 + buf[3]
                packet, buf = buf[:n], buf[n:]
                os.write(master, reply(packet))

    t = threading.Thread(target=serve, daemon=True)
    t.start()
    try:
        from contextlib import ExitStack

        with ExitStack() as stack:
            with patch.object(so101, "PORT", path):
                if jetson_a1 or jetson_manual:
                    import serial
                    from bearing_workcell import field_arm
                    from jetson_bus import JetsonBus

                    port = stack.enter_context(serial.Serial(path, baudrate=field_arm._BAUD,
                                                             timeout=field_arm._period()))
                    bus = JetsonBus(field_arm._Bus(port), field_arm._period(), allow_goals=True)
                    so101.identify(bus)
                else:
                    bus = stack.enter_context(so101.device())
                import tempfile
                from contextlib import nullcontext
                from pathlib import Path

                from preflight import run as inspect

                with (
                    patch("preflight.device", return_value=nullcontext(bus)),
                    tempfile.TemporaryDirectory() as tmp,
                ):
                    report = inspect(Path(tmp), online=True)
                    assert any(
                        row["code"] == "relay" and row["state"] == "BLOCK" for row in report.rows
                    )
                    observed = next(
                        row["detail"] for row in report.rows if row["code"] == "motor.raw"
                    )
                assert all(observed[a]["tick"] == stored[a]["tick"] for a in AXES)
                assert set(packets) <= {1, 2, 130}
                print("PTY only. Read-only inspection, zero writes.", len(packets), "packets")
                last = [2000] * 5 + [2190]
                for a, x in enumerate(last, 1):
                    regs[a][40] = 1
                    for j in (42, 56):
                        struct.pack_into("<H", regs[a], j, x)
                target = [2001] + last[1:]
                assert move(bus, last, target)
                assert values(bus, "Present_Position") == target
            assert packets.count(131) == 1
            if full or jetson_a1 or jetson_manual:
                for a, x in enumerate(last, 1):
                    regs[a][41] = 10
                    regs[a][46] = 10
                    for j in (42, 56):
                        struct.pack_into("<H", regs[a], j, x)
                if jetson_a1:
                    from test_a1 import Trial

                    trial = Trial()
                    try:
                        trial.setUp()
                        events = trial.launch("RUN A1", trial.full, virtual_bus=bus)
                        assert [e["pocket"] for e in events if e["event"] == "confirmed"] == ["A1"]
                        assert events[-1]["count"] == 1 and events[-1]["event"] == "complete"
                        print("PTY only. Jetson transport, one A1 cycle complete.")
                    finally:
                        trial.doCleanups()
                else:
                    from demo import simulate

                    simulate(bus, manual_feed=jetson_manual, repeat=repeat)
        print("PTY only. Packet counts", {n: packets.count(n) for n in set(packets)})
    finally:
        stopped.set()
        t.join(0.2)
        os.close(slave)
        os.close(master)


if __name__ == "__main__":
    import sys

    run(
        "--batch" in sys.argv,
        jetson_a1="--jetson-a1" in sys.argv,
        jetson_manual="--jetson-manual" in sys.argv,
        repeat="--jetson-repeat" in sys.argv,
    )
