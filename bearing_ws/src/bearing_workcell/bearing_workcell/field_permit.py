"""Read one reviewed, independent motion-permit contact. Never drive an output."""
from contextlib import contextmanager, ExitStack
from dataclasses import dataclass
import re
from threading import Lock


@dataclass(frozen=True)
class PermitLine:
    chip: str
    offset: int
    active_level: int

    def __post_init__(self):
        if (not isinstance(self.chip, str) or not re.fullmatch(r'/dev/gpiochip[0-9]+', self.chip)
                or type(self.offset) is not int or self.offset < 0
                or type(self.active_level) is not int or self.active_level not in (0, 1)):
            raise ValueError('Verify permit GPIO device, line offset and active level')


@contextmanager
def site_contact(line):
    """libgpiod v1/v2. A lost read or deassertion latches off for this session."""
    import gpiod

    if not isinstance(line, PermitLine):
        raise TypeError('Expected verified permit line')
    with ExitStack() as stack:
        if hasattr(gpiod, 'request_lines'):
            from gpiod.line import Direction, Value
            settings = gpiod.LineSettings(direction=Direction.INPUT)
            pins = stack.enter_context(gpiod.request_lines(
                line.chip, consumer='bearing-site-permit', config={line.offset: settings}))

            def asserted():
                return pins.get_value(line.offset) == Value(line.active_level)
        else:
            chip = gpiod.Chip(line.chip)
            stack.callback(chip.close)
            pin = chip.get_line(line.offset)
            pin.request(consumer='bearing-site-permit', type=gpiod.LINE_REQ_DIR_IN)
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
