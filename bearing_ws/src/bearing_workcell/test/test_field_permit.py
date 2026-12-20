"""Input-only libgpiod fakes. Never access the GPIO chip or start a hardware session."""
from contextlib import nullcontext
from copy import deepcopy
from enum import IntEnum
import sys
from types import SimpleNamespace as NS

import pytest
from bearing_workcell import field_host
from bearing_workcell.field_permit import PermitLine, site_contact


@pytest.mark.parametrize('chip,line,active', [
    ('/tmp/a', 4, 1), ('/dev/gpiochip0', -1, 1), ('/dev/gpiochip0', False, 0),
    ('/dev/gpiochip0', 1, None), ('/dev/gpiochip0', 1, 2), ('/dev/gpiochip0', 1, True)])
def test_no_default_line(chip, line, active):
    with pytest.raises(ValueError):
        PermitLine(chip, line, active)


@pytest.mark.parametrize('v2', [False, True])
@pytest.mark.parametrize('active', [0, 1])
@pytest.mark.parametrize('fault', ['open', 'error'])
def test_latched_input_only(monkeypatch, v2, active, fault):
    calls = []
    readings = iter([active, fault, active])

    class Value(IntEnum):
        INACTIVE = 0
        ACTIVE = 1

    def read(*args):
        data = next(readings)
        if data == 'error':
            raise OSError('test read failure')
        return Value(1-active if data == 'open' else data)

    if v2:
        def request(chip, consumer, config):
            assert config == {7: 'INPUT'}
            calls.append('input')
            return nullcontext(NS(get_value=read))
        api = NS(LineSettings=lambda direction: direction, request_lines=request)
        monkeypatch.setitem(sys.modules, 'gpiod.line', NS(Direction=NS(INPUT='INPUT'), Value=Value))
    else:
        def request(consumer, type):
            assert type == 'INPUT'
            calls.append('input')
        pin = NS(request=request, get_value=read, release=lambda: calls.append('release'))
        api = NS(Chip=lambda _: NS(get_line=lambda i: pin if i == 7 else None,
                                   close=lambda: calls.append('close')), LINE_REQ_DIR_IN='INPUT')
    monkeypatch.setitem(sys.modules, 'gpiod', api)
    with site_contact(PermitLine('/dev/gpiochip999999', 7, active)) as allowed:
        assert allowed() and not allowed() and not allowed()
    assert calls == (['input'] if v2 else ['input', 'release', 'close'])


def test_cli_never_arms_from_an_incomplete_request():
    with pytest.raises(SystemExit):
        field_host.main(['run', '--manifest', 'fake', '--approved-sha256', 'fake', '--config', 'fake'])


def test_no_looser_limits():
    base = deepcopy(field_host.CFG)
    config = deepcopy(base)
    config['system']['mode'] = 'real'
    config['safety_limits']['so101_max_vel_scale'] = 1
    with pytest.raises(ValueError, match='safety limit'):
        field_host.activate(config)
    assert base == field_host.CFG
