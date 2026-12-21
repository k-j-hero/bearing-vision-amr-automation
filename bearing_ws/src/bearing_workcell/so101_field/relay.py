"""Read one reviewed, independent motion-permit contact. Never drive an output."""

import re
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from pathlib import Path
from threading import Lock


@dataclass(frozen=True)
class UsbFeedback:
    port: str


@dataclass(frozen=True)
class JetsonFeedback:
    line: "PermitLine"


def parse_relay(spec):
    if spec.get("type") == "jetson_gpio":
        if set(spec) != {"type", "chip", "offset", "active_level"} or any(
            v is None for v in spec.values()
        ):
            raise ValueError("Jetson 방호선 미확정. python3 jetson.py 로 현장 기록 조회")
        return JetsonFeedback(PermitLine(spec["chip"], spec["offset"], spec["active_level"]))
    if spec.get("type") == "usb_cts":
        port = spec.get("port")
        if not isinstance(port, str) or not re.fullmatch(
            r"/dev/serial/by-id/[a-zA-Z0-9_.:+-]+", port
        ):
            raise ValueError("Independent USB feedback device required")
        return UsbFeedback(port)
    return PermitLine(**spec)


@dataclass(frozen=True)
class PermitLine:
    chip: str
    offset: int
    active_level: int

    def __post_init__(self):
        if (
            not isinstance(self.chip, str)
            or not re.fullmatch(r"/dev/gpiochip[0-9]+", self.chip)
            or type(self.offset) is not int
            or self.offset < 0
            or type(self.active_level) is not int
            or self.active_level not in (0, 1)
        ):
            raise ValueError("Verify permit GPIO device, line offset and active level")


@contextmanager
def site_contact(line):
    """libgpiod v1/v2. A lost read or deassertion latches off for this session."""
    if isinstance(line, JetsonFeedback):
        from jetson import monitor

        with monitor(line.line) as active:
            yield active
        return
    if isinstance(line, UsbFeedback):
        import array
        import fcntl
        import os
        import termios

        from so101 import PORT

        path = Path(line.port)
        if not path.is_char_device() or path.samefile(PORT):
            raise ValueError("Separate protective relay feedback required")
        fd = os.open(line.port, os.O_NOCTTY | os.O_RDONLY | os.O_NONBLOCK)
        try:
            bit = array.array("i", [0])
            lock = Lock()
            valid = True

            def active():
                nonlocal valid
                with lock:
                    if not valid:
                        return False
                    try:
                        fcntl.ioctl(fd, termios.TIOCMGET, bit, True)
                        valid = bool(bit[0] & termios.TIOCM_CTS)
                    except OSError:
                        valid = False
                    return valid

            yield active
        finally:
            os.close(fd)
        return
    import gpiod

    if not isinstance(line, PermitLine):
        raise TypeError("Expected verified permit line")
    with ExitStack() as stack:
        if hasattr(gpiod, "request_lines"):
            from gpiod.line import Direction, Value

            settings = gpiod.LineSettings(direction=Direction.INPUT)
            pins = stack.enter_context(
                gpiod.request_lines(
                    line.chip, consumer="bearing-site-permit", config={line.offset: settings}
                )
            )

            def asserted():
                return pins.get_value(line.offset) == Value(line.active_level)
        else:
            chip = gpiod.Chip(line.chip)
            stack.callback(chip.close)
            pin = chip.get_line(line.offset)
            pin.request(consumer="bearing-site-permit", type=gpiod.LINE_REQ_DIR_IN)
            stack.callback(pin.release)

            def asserted():
                return pin.get_value() == line.active_level

        valid = True
        lock = Lock()

        def permitted():
            nonlocal valid
            with lock:
                try:
                    valid = valid and asserted() is True
                except Exception:
                    valid = False
                return valid

        yield permitted
