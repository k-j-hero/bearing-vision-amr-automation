"""No hardware or routable network in these tests."""
import asyncio
from contextlib import asynccontextmanager
from copy import deepcopy
from enum import Enum
import importlib.util
from pathlib import Path
import sys
import time
from types import SimpleNamespace

from pymodbus.client import ModbusTcpClient
import pytest
import yaml

from bearing_workcell import field_conveyor as field


@pytest.fixture
def config():
    path = Path(__file__).resolve().parents[2] / 'bearing_interfaces/config/config.yaml'
    return yaml.safe_load(path.read_text())


@pytest.fixture
def measured(config):
    # Synthetic test inputs only. This device path is never opened.
    return dict(chip='/dev/gpiochip999999',
                offsets=dict(enable=10, step=11, direction=12, fault=13, estop=14),
                active_levels=dict(enable=0, step=1, direction=0, fault=0, estop=1),
                confirmed_step_pulses=config['conveyor']['step_pulses'],
                start_hz=120, cruise_hz=330, ramp_pulses=100,
                min_phase_us=100, setup_ms=5, settle_ms=100)


class MemoryMotor:
    def __init__(self):
        self.enabled = self.high = False
        self.edges = []
        self.now = 0.
        self.problem = None

    def check(self):
        if self.problem:
            raise self.problem

    def enable(self):
        assert not self.enabled
        self.enabled = True

    def disable(self):
        self.enabled = self.high = False

    def step(self, level):
        assert self.enabled and level != self.high
        self.high = level
        self.edges.append((level, self.now))

    def advance(self, duration):
        self.now += duration


def test_profile(config, measured):
    p = field.Profile.load(config, measured)
    motor = MemoryMotor()
    field.drive(motor, p, lambda output: output and output(), clock=lambda: motor.now, delay=motor.advance)
    periods = list(p.periods())
    assert len(motor.edges) == 2*config['conveyor']['step_pulses']
    assert all(active == (i % 2 == 0) for i, (active, _) in enumerate(motor.edges))
    assert periods == pytest.approx(periods[::-1])
    assert periods[0] > periods[1] > periods[p.ramp] == pytest.approx(1/p.cruise)
    assert min(periods) >= 1/config['conveyor']['max_step_freq_hz']
    assert motor.edges[0][1] >= p.setup
    assert motor.now == pytest.approx(p.nominal_seconds())
    assert not motor.enabled and not motor.high


def test_frequency_ceiling(config, measured):
    # Team values: real_cell_135_live.yaml and conveyor_calib.json, 200 mm in 6.228 s.
    config['conveyor'].update(step_pulses=9950, max_step_freq_hz=2000)
    config['timeouts_ms']['conveyor_step'] = 12000
    live = dict(measured, confirmed_step_pulses=9950, start_hz=333, cruise_hz=2000, ramp_pulses=500)
    profile = field.Profile.load(config, live)
    assert min(profile.periods()) == pytest.approx(1 / 2000)
    assert 4.9 < profile.nominal_seconds() < 6.3
    with pytest.raises(ValueError):
        field.Profile.load(config, dict(live, min_phase_us=251))
    config['timeouts_ms']['conveyor_step'] = 12001
    with pytest.raises(ValueError):
        field.Profile.load(config, live)


@pytest.mark.parametrize('cap,cruise', [(350, 351), (2000, 2001), (2001, 2001)])
def test_reject_frequency_over_limit(config, measured, cap, cruise):
    config['conveyor']['max_step_freq_hz'] = cap
    with pytest.raises(ValueError):
        field.Profile.load(config, dict(measured, cruise_hz=cruise))


@pytest.mark.parametrize('key,value', [
    ('confirmed_step_pulses', 0), ('confirmed_step_pulses', 900),
    ('start_hz', None), ('start_hz', False), ('start_hz', float('nan')),
    ('ramp_pulses', 401), ('settle_ms', 5000), ('min_phase_us', 1800),
    ('setup_ms', -1), ('setup_ms', float('inf'))])
def test_bad_profile(config, measured, key, value):
    with pytest.raises(ValueError):
        field.Profile.load(config, dict(measured, **{key:value}))


def test_unmeasured_wiring(measured):
    assert field.Wiring.load(measured).offsets == measured['offsets']
    for key in ('chip', 'offsets', 'active_levels'):
        with pytest.raises(ValueError):
            field.Wiring.load(dict(measured, **{key:None}))
    for kind, key, value in [('offsets', 'fault', -1), ('offsets', 'direction', 10),
                             ('active_levels', 'enable', None), ('active_levels', 'step', True)]:
        bad = deepcopy(measured)
        bad[kind][key] = value
        with pytest.raises(ValueError):
            field.Wiring.load(bad)


def test_output_opt_in(config, measured, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(field, 'gpio_lines', lambda *_: pytest.fail('GPIO access'))
    cfg = tmp_path/'config.yaml'
    cfg.write_text(yaml.safe_dump(config))
    wiring = tmp_path/'wiring.yaml'
    wiring.write_text(yaml.safe_dump(measured))
    argv = ['--config', str(cfg), '--wiring', str(wiring)]
    field.main(argv)
    assert 'unopened' in capsys.readouterr().out
    with pytest.raises(SystemExit):
        field.main(argv + ['--enable-output'])
    config['system']['mode'] = 'real'
    cfg.write_text(yaml.safe_dump(config))
    field.main(argv)
    measured['offsets']['enable'] = None
    wiring.write_text(yaml.safe_dump(measured))
    with pytest.raises(SystemExit):
        field.main(argv + ['--enable-output'])


@pytest.mark.parametrize('version', [1, 2])
def test_gpio_polarity_and_release(measured, monkeypatch, version):
    """Substitute both distro GPIO APIs even on a laptop with no gpiod module."""
    wiring = field.Wiring.load(measured)
    capture = []
    sensors = [1, 0]
    if version == 2:
        level = Enum('Value', {'ACTIVE': 1, 'INACTIVE': 0})
        pins = wiring.offsets

        class Request:
            def __init__(self, **kwargs):
                self.set_values({k:v.output_value for k, v in kwargs['config'].items()
                                 if v.direction == 'out'})

            def __enter__(self):
                return self

            def __exit__(self, *args):
                capture.append('close')

            def get_value(self, key):
                return level(sensors[0 if key == pins['fault'] else 1])

            def set_values(self, values):
                capture.append([values[pins[k]].value for k in ('enable','step','direction')])

        api = SimpleNamespace(request_lines=lambda chip, **kw: Request(**kw),
                              LineSettings=SimpleNamespace)
        monkeypatch.setitem(sys.modules, 'gpiod.line', SimpleNamespace(
            Direction=SimpleNamespace(OUTPUT='out', INPUT='in'), Value=level))
    else:
        class Lines:
            def request(self, **args):
                if args['type'] == 'out':
                    capture.append(args['default_vals'])

            def release(self):
                pass

            def get_values(self):
                return sensors

            def set_values(self, values):
                capture.append(values)

        api = SimpleNamespace(Chip=lambda name: SimpleNamespace(get_lines=lambda pins: Lines(),
                                                               close=lambda: capture.append('close')),
                              LINE_REQ_DIR_OUT='out', LINE_REQ_DIR_IN='in')
    monkeypatch.setitem(sys.modules, 'gpiod', api)
    with field.gpio_lines(wiring) as gpio:
        gpio.enable()
        gpio.step(True)
        sensors[1] = 1
        with pytest.raises(RuntimeError, match='E-stop'):
            gpio.check()
        sensors[:] = [0, 0]
        with pytest.raises(RuntimeError, match='driver'):
            gpio.check()
    assert capture == [[1,0,0], [0,0,0], [0,1,0], [1,0,0], 'close']


@pytest.fixture
def fast(config, measured):
    # Short virtual stroke for loopback, never used to open GPIO.
    config['conveyor']['step_pulses'] = measured['confirmed_step_pulses'] = 3
    measured.update(ramp_pulses=1, setup_ms=1, settle_ms=1)
    return field.Profile.load(config, measured)


@asynccontextmanager
async def loopback(profile, config):
    net = dict(config['network'], conveyor_modbus_host='127.0.0.1',
               cell_modbus_host='127.0.0.1', conveyor_modbus_port=0)
    motor = MemoryMotor()
    regs = field.FeedRegisters(motor, profile)
    server = field.ConveyorServer(regs, net)
    assert await asyncio.wait_for(server.listen(), profile.io_timeout)
    try:
        host, port = server.transport.sockets[0].getsockname()[:2]
        yield host, port, regs
    finally:
        regs.disconnect()
        await asyncio.wait_for(server.shutdown(), profile.io_timeout)
        await regs.drain()


def test_modbus_tcp_100_reqs(config, fast):
    unit = config['network']['conveyor_modbus_unit_id']

    def exercise(host, port):
        client = ModbusTcpClient(host, port=port, timeout=fast.io_timeout, retries=0)
        assert client.connect()

        def write(value):
            assert not client.write_register(0, value, slave=unit).isError()

        def read():
            result = client.read_holding_registers(1, 1, slave=unit)
            assert not result.isError()
            return result.registers[0]

        try:
            assert client.write_register(1, 3, slave=unit).isError()
            assert client.write_registers(0, [1, 3], slave=unit).isError()
            for _ in range(100):
                write(0)
                assert read() == field.State.IDLE
                write(1)
                write(1)
                deadline = time.perf_counter() + fast.step_timeout
                while (state := read()) == field.State.MOVING:
                    assert time.perf_counter() < deadline
                    time.sleep(.002)
                assert state == field.State.DONE
                write(1)
                assert read() == field.State.DONE
                write(0)
                assert read() == field.State.IDLE
        finally:
            client.close()

    async def run():
        async with loopback(fast, config) as (host, port, regs):
            await asyncio.to_thread(exercise, host, port)
            assert regs.sequence == 100
            assert len(regs.driver.edges) == 2*fast.pulses*100
            assert not regs.driver.enabled and not regs.driver.high
            assert regs.fault is None

    asyncio.run(run())


def write(regs, value):
    regs.setValues(6, 0, [value])


def read(regs):
    return regs.getValues(3, 1)[0]


def start(regs):
    write(regs, 0)
    assert read(regs) == field.State.IDLE
    write(regs, 1)
    assert read(regs) == field.State.MOVING


@pytest.mark.parametrize('case', ['command', 'input', 'fault', 'gpio_error', 'timeout',
                                   'expired_poll', 'disconnect', 'shutdown', 'unsupported'])
def test_in_flight_stop_latches(config, measured, case):
    async def run():
        profile = field.Profile.load(config, measured)
        motor = MemoryMotor()
        now = [0.]
        regs = field.FeedRegisters(motor, profile, clock=lambda: now[0])
        start(regs)
        async def wait_step():
            while not motor.edges:
                await asyncio.sleep(.001)
        await asyncio.wait_for(wait_step(), profile.io_timeout)
        if case == 'command':
            write(regs, 0)
        elif case == 'unsupported':
            write(regs, 2)
        elif case == 'input':
            motor.problem = RuntimeError('E-stop')
        elif case == 'fault':
            motor.problem = RuntimeError('driver fault')
        elif case == 'gpio_error':
            motor.problem = OSError('GPIO input failed')
        elif case == 'timeout':
            now[0] = profile.step_timeout
        elif case == 'expired_poll':
            now[0] = profile.io_timeout
            assert read(regs) == field.State.FAULT
        elif case == 'shutdown':
            regs.trip('Server shutdown')
        else:
            regs.disconnect()
        await asyncio.wait_for(regs.drain(), profile.io_timeout)
        assert len(motor.edges) < profile.pulses*2
        assert not motor.enabled and not motor.high
        assert read(regs) == field.State.FAULT
        motor.problem = None
        write(regs, 0)
        assert read(regs) == field.State.FAULT
        write(regs, 1)
        assert read(regs) == field.State.FAULT and regs.sequence == 1
        if case in ('timeout', 'expired_poll', 'disconnect'):
            assert regs.fault.startswith('COM_TIMEOUT')
    asyncio.run(run())


@pytest.mark.parametrize('fault', ['no_reset', 'no_read', 'expired', 'new_client',
                                   'unsupported', 'unconfirmed_done', 'duplicate_after_done'])
def test_no_unrequested_feed(fast, fault):
    async def run():
        now = [0.]
        regs = field.FeedRegisters(MemoryMotor(), fast, clock=lambda: now[0])
        if fault in ('unconfirmed_done', 'duplicate_after_done'):
            start(regs)
            await regs.drain()
            assert regs.state == field.State.DONE
            if fault == 'unconfirmed_done':
                regs.disconnect()
            else:
                assert read(regs) == field.State.DONE
            write(regs, 0)
            read(regs)
        elif fault != 'no_reset':
            write(regs, 0)
            if fault != 'no_read':
                read(regs)
            if fault == 'expired':
                now[0] = fast.io_timeout
            elif fault == 'new_client':
                regs.disconnect()
        write(regs, 2 if fault == 'unsupported' else 1)
        assert read(regs) == field.State.FAULT
        assert regs.sequence == int(fault in ('unconfirmed_done', 'duplicate_after_done'))
    asyncio.run(run())


def test_socket_loss_and_new_owner(config, measured):
    async def run():
        profile = field.Profile.load(config, measured)
        async with loopback(profile, config) as (host, port, regs):
            client = ModbusTcpClient(host, port=port, timeout=profile.io_timeout, retries=0)
            unit = config['network']['conveyor_modbus_unit_id']
            def request():
                assert client.connect()
                assert not client.write_register(0, 0, slave=unit).isError()
                assert client.read_holding_registers(1, 1, slave=unit).registers == [0]
                assert not client.write_register(0, 1, slave=unit).isError()
            try:
                await asyncio.to_thread(request)
                await asyncio.sleep(.02)
                reader, other = await asyncio.open_connection(host, port)
                assert await asyncio.wait_for(reader.read(1), profile.io_timeout) == b''
                other.close()
                await other.wait_closed()
                assert read(regs) == field.State.MOVING
            finally:
                client.close()
            await asyncio.wait_for(regs.drain(), profile.io_timeout)
            assert 'disconnected' in regs.fault
            assert regs.state == field.State.FAULT and not regs.driver.enabled
    asyncio.run(run())


def test_master_client_100_cycles_and_stop(config, fast):
    """Real team client from this checkout, private TCP listener and virtual outputs."""
    source = (Path(__file__).resolve().parents[2] /
              'bearing_logistics/bearing_logistics_py/modbus_client.py')
    spec = importlib.util.spec_from_file_location('team_conveyor_client', source)
    master = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(master)

    async def run():
        async with loopback(fast, config) as (host, port, regs):
            controller = master.ModbusTcpConveyorClient(
                host, port, unit_id=config['network']['conveyor_modbus_unit_id'],
                io_timeout_ms=config['timeouts_ms']['modbus_io'],
                step_timeout_ms=config['timeouts_ms']['conveyor_step'])
            try:
                await asyncio.to_thread(controller.reset_startup)
                for _ in range(100):
                    await asyncio.to_thread(controller.step_feed)
                assert regs.sequence == 100
                assert len(regs.driver.edges) == 2*fast.pulses*100
                assert regs.state == field.State.IDLE
                await asyncio.to_thread(controller.reset_startup)
                await asyncio.to_thread(controller._write_cmd, master.CMD_STEP_REQ)
                await asyncio.to_thread(controller.emergency_stop)
                await asyncio.wait_for(regs.drain(), fast.io_timeout)
                assert regs.state == field.State.FAULT
                assert not regs.driver.enabled and not regs.driver.high
                with pytest.raises(master.ConveyorFaultError):
                    await asyncio.to_thread(controller.step_feed)
                assert regs.sequence == 101
            finally:
                controller.close()
    asyncio.run(run())


def test_software_stop_bound_during_slow_pulse(config, measured):
    # A deliberately long setup is divided into short interruptible waits.
    p = field.Profile.load(config, dict(measured, setup_ms=100))
    motor = MemoryMotor()
    def guard(output):
        if motor.now >= .007:
            raise RuntimeError('Stop')
        if output:
            output()
    with pytest.raises(RuntimeError, match='Stop'):
        field.drive(motor, p, guard, clock=lambda: motor.now, delay=motor.advance)
    assert motor.now - .007 < .0021
    assert not motor.edges and not motor.enabled


@pytest.mark.parametrize('failure', ['enable', 'edge', 'disable', 'settle'])
def test_driver_error_never_becomes_done(fast, failure):
    class FailedMotor(MemoryMotor):
        def enable(self):
            super().enable()
            if failure == 'enable':
                raise OSError('Enable write')

        def step(self, level):
            super().step(level)
            if failure == 'edge':
                raise OSError('STEP write')

        def disable(self):
            super().disable()
            if failure == 'disable':
                raise OSError('ENA write')
            if failure == 'settle':
                self.problem = RuntimeError('Fault during settling')

    async def run():
        motor = FailedMotor()
        regs = field.FeedRegisters(motor, fast)
        start(regs)
        await asyncio.wait_for(regs.drain(), fast.io_timeout)
        assert read(regs) == field.State.FAULT
        assert not motor.enabled and not motor.high
    asyncio.run(run())


def test_silent_master_stops_even_if_event_loop_is_busy(config, measured):
    # Virtual clock advances without any status polling. Duplicate commands do not count.
    async def run():
        now = [0.]
        p = field.Profile.load(config, measured)
        regs = field.FeedRegisters(MemoryMotor(), p, clock=lambda: now[0])
        start(regs)
        await asyncio.sleep(.02)
        now[0] = p.io_timeout
        write(regs, 1)
        await asyncio.wait_for(regs.drain(), p.io_timeout)
        assert regs.state == field.State.FAULT
        assert regs.fault.startswith('COM_TIMEOUT')
        assert not regs.driver.enabled
    asyncio.run(run())
