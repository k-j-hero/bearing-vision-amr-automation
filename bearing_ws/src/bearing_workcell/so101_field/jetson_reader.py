"""Self-contained Jetson reader. No servo code. Discovery never requests a GPIO."""

import json
import os
import re
import select
import sys
import time
from contextlib import contextmanager
from pathlib import Path

HOME = Path.home()
ARCHIVED_LIB = (
    HOME
    / "part-a-20261212/logs/dev/handoff-1219-41cce58-DCXLIjxj/gpio/usr/lib/python3/dist-packages"
)


def gpio():
    try:
        import gpiod
    except ModuleNotFoundError:
        if not ARCHIVED_LIB.is_dir():
            raise
        sys.path.append(str(ARCHIVED_LIB))
        import gpiod
    return gpiod


def config_candidates(roots):
    seen = set()
    for root in roots:
        if not root.is_dir():
            continue
        for base, dirs, files in os.walk(root):
            dirs[:] = [
                d
                for d in dirs
                if not d.startswith(".")
                and d
                not in ("node_modules", "build", "install", "__pycache__", "venv", "site-packages")
            ]
            for name in ("permit.json", "cell.json"):
                p = Path(base) / name
                if name not in files or p in seen or p.is_symlink():
                    continue
                seen.add(p)
                result = {"file": str(p), "line": None}
                try:
                    if not p.is_file() or p.stat().st_size > 131072:
                        continue
                    spec = json.loads(p.read_text(encoding="utf8"))
                    if name == "cell.json":
                        spec = spec["relay"]
                    chip, n, level = (spec[k] for k in ("chip", "offset", "active_level"))
                    if (
                        type(chip) is str
                        and re.fullmatch(r"/dev/gpiochip[0-9]+", chip)
                        and type(n) is int
                        and n >= 0
                        and type(level) is int
                        and level in (0, 1)
                    ):
                        result["line"] = [chip, n, level]
                except (KeyError, TypeError, ValueError, OSError):
                    pass
                yield result


def discover():
    try:
        module = gpio().__file__
    except Exception as e:
        module = str(e)
    chips = sorted(str(p) for p in Path("/dev").glob("gpiochip*") if p.is_char_device())
    return {
        "chips": chips,
        "gpiod": module,
        "python": sys.executable,
        "files": list(
            config_candidates(
                [
                    HOME / "part-a-20261212/logs/dev",
                    HOME / "Downloads/Ubuntu_setting",
                    HOME / "projects/bearing-part-a-20261212/logs/dev",
                ]
            )
        ),
    }


@contextmanager
def pin(chip, n):
    if not re.fullmatch(r"/dev/gpiochip[0-9]+", chip) or type(n) is not int or n < 0:
        raise ValueError("Invalid GPIO")
    g = gpio()
    if hasattr(g, "request_lines"):
        from gpiod.line import Direction, Value

        cfg = g.LineSettings(direction=Direction.INPUT)
        with g.request_lines(chip, consumer="so101-feedback", config={n: cfg}) as req:
            yield lambda: int(req.get_value(n) == Value.ACTIVE)
    else:
        c = g.Chip(chip)
        try:
            line = c.get_line(n)
            line.request(consumer="so101-feedback", type=g.LINE_REQ_DIR_IN)
            try:
                yield line.get_value
            finally:
                line.release()
        finally:
            c.close()


def serve(read, level, source, sink):
    # A loss stays latched even between notebook requests. No queued periodic reports.
    previous = time.monotonic()
    budget = 5.0
    last_request = previous
    sink.write(b"READY\n")
    sink.flush()
    while True:
        now = time.monotonic()
        if now - previous > 0.12 or now - last_request > budget or read() != level:
            sink.write(b"STOP\n")
            sink.flush()
            return
        previous = now
        if select.select([source], [], [], 0.005)[0]:
            seq = source.readline(32)
            if not seq:
                return
            if not re.fullmatch(rb"[0-9]{1,18}\n", seq) or read() != level:
                return
            sink.write(b"OK " + seq)
            sink.flush()
            last_request = time.monotonic()
            budget = 0.25


def main():
    mode = sys.argv[1]
    if mode == "find":
        print(json.dumps(discover()))
        return
    chip, n, level = sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
    if level not in (0, 1):
        raise ValueError("Invalid level")
    with pin(chip, n) as read:
        if mode == "watch":
            for _ in range(300):
                print(read(), flush=True)
                time.sleep(0.1)
        elif mode == "monitor":
            serve(read, level, sys.stdin.buffer, sys.stdout.buffer)
        else:
            raise ValueError("Unsupported mode")


if __name__ == "__main__":
    main()
