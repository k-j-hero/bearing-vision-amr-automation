"""Part A field conveyor. No ROS/Gazebo dependency or GPIO access on import."""
import argparse
import asyncio
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from enum import IntEnum
from ipaddress import IPv4Address
import logging
import math
from pathlib import Path
import re
import signal
from threading import RLock
from time import perf_counter, sleep

from pymodbus.datastore import ModbusServerContext, ModbusSlaveContext
from pymodbus.server import ModbusTcpServer
from pymodbus.server.async_io import ModbusServerRequestHandler
import yaml


def positive(name, value, *, integer=False):
    if (type(value) not in (int, float) or (integer and type(value) is not int)
            or value <= 0 or not math.isfinite(value)):
        raise ValueError(f'Invalid {name}')
    return value


# Team bench run 2026-12-22: no stall from 500 to 2000 Hz, 9950 pulses in 6.23 s, 12 s limit.
MAX_HZ, MAX_STEP_S = 2000, 12


@dataclass(frozen=True)
class Profile:
    """A measured, fixed-direction trapezoid. Time in seconds, frequency in Hz."""
    pulses: int
    start: float
    cruise: float
    ramp: int
    setup: float
    settle: float
    io_timeout: float
    step_timeout: float

    @classmethod
    def load(cls, config, field):
        belt = config['conveyor']
        times = config['timeouts_ms']
        if belt['mode'] != 'static':
            raise ValueError('Only stop-and-pick is supported')
        io = positive('modbus_io', times['modbus_io']) / 1000
        deadline = positive('conveyor_step', times['conveyor_step']) / 1000
        cap = positive('max_step_freq_hz', belt['max_step_freq_hz'])
        count = positive('step_pulses', belt['step_pulses'], integer=True)
        if count != positive('confirmed_step_pulses', field['confirmed_step_pulses'], integer=True):
            raise ValueError('Check the commissioned pulse count against config.yaml')
        start = positive('start_hz', field['start_hz'])
        cruise = positive('cruise_hz', field['cruise_hz'])
        ramp = positive('ramp_pulses', field['ramp_pulses'], integer=True)
        if (not start <= cruise <= cap <= MAX_HZ or 2*ramp >= count or
                count >= deadline*cruise or io > 1 or deadline > MAX_STEP_S):
            raise ValueError('Outside the field conveyor timing envelope')
        minimum = positive('min_phase_us', field['min_phase_us']) / 1e6
        if minimum > 0.5 / cruise:
            raise ValueError('Pulse too short for the driver')
        profile = cls(count, start, cruise, ramp,
                      positive('setup_ms', field['setup_ms']) / 1000,
                      positive('settle_ms', field['settle_ms']) / 1000, io, deadline)
        if profile.nominal_seconds() >= deadline:
            raise ValueError('Planned feed would exceed conveyor_step')
        return profile

    def periods(self):
        # v² = v0² + 2*a*s. Mirror the acceleration ramp at the stopping end.
        for index in range(self.pulses):
            pos = min(index, self.pulses-1-index, self.ramp) / self.ramp
            yield 1 / math.sqrt(self.start**2 + pos * (self.cruise**2 - self.start**2))

    def nominal_seconds(self):
        return self.setup + sum(self.periods()) + self.settle


@dataclass(frozen=True)
class Wiring:
    chip: str
    offsets: dict
    active: dict

    @classmethod
    def load(cls, field):
        chip, pins, levels = field['chip'], field['offsets'], field['active_levels']
        required = {'step', 'direction', 'enable', 'fault', 'estop'}
        if (not isinstance(chip, str) or not re.fullmatch(r'/dev/gpiochip[0-9]+', chip)
                or not isinstance(pins, dict) or not isinstance(levels, dict)
                or set(pins) != required or set(levels) != required
                or any(type(n) is not int or n < 0 for n in pins.values())
                or len(set(pins.values())) != len(required)
                or any(type(v) is not int or v not in (0, 1) for v in levels.values())):
            raise ValueError('Provide the verified GPIO chip, unique line offsets and polarities')
        return cls(chip, pins.copy(), levels.copy())


class GPIO:
    """Logical levels with explicit electrical polarity. The worker owns active I/O."""
    def __init__(self, write, read):
        self.write, self.read = write, read

    def check(self):
        fault, estop = self.read()
        if fault or estop:
            raise RuntimeError('E-stop input' if estop else 'Motor driver fault')

    def enable(self):
        self.write(False, True)

    def step(self, active):
        self.write(active, True)

    def disable(self):
        self.write(False, False)


@contextmanager
def gpio_lines(wiring):
    """Request inactive outputs before accepting a command. libgpiod v2 or distro v1."""
    import gpiod

    pins, active = wiring.offsets, wiring.active
    outputs = ('enable', 'step', 'direction')
    inputs = ('fault', 'estop')

    def levels(step, enable):
        return [active['enable'] if enable else 1-active['enable'],
                active['step'] if step else 1-active['step'], active['direction']]

    with ExitStack() as stack:
        if hasattr(gpiod, 'request_lines'):
            from gpiod.line import Direction, Value

            def values(step, enable):
                return {pins[name]: Value(level) for name, level in zip(outputs, levels(step, enable))}

            config = {p: gpiod.LineSettings(direction=Direction.OUTPUT, output_value=value)
                      for p, value in values(False, False).items()}
            config.update({pins[key]: gpiod.LineSettings(direction=Direction.INPUT) for key in inputs})
            lines = stack.enter_context(gpiod.request_lines(
                wiring.chip, consumer='bearing-conveyor', config=config))

            def write(step, enable):
                lines.set_values(values(step, enable))

            def read():
                return [lines.get_value(pins[k]) == Value(active[k]) for k in inputs]
        else:
            chip = gpiod.Chip(wiring.chip)
            stack.callback(chip.close)
            out = chip.get_lines([pins[k] for k in outputs])
            out.request(consumer='bearing-conveyor', type=gpiod.LINE_REQ_DIR_OUT,
                        default_vals=levels(False, False))
            stack.callback(out.release)
            sensors = chip.get_lines([pins[k] for k in inputs])
            sensors.request(consumer='bearing-conveyor', type=gpiod.LINE_REQ_DIR_IN)
            stack.callback(sensors.release)

            def write(step, enable):
                out.set_values(levels(step, enable))

            def read():
                return [value == active[k] for value, k in zip(sensors.get_values(), inputs, strict=True)]
        driver = GPIO(write, read)
        try:
            driver.check()
            yield driver
        finally:
            driver.disable()


def drive(driver, profile, guard, *, clock=perf_counter, delay=sleep):
    """Complete one supply. Never compensate a scheduler overrun with a pulse burst."""
    def check(output=None):
        driver.check()
        guard(output)

    def wait(seconds):
        until = clock() + seconds
        while True:
            check()
            remaining = until - clock()
            if remaining <= 0:
                return
            delay(min(remaining, 0.002))  # poll stop inputs even at low speed

    try:
        check(driver.enable)
        wait(profile.setup)
        for period in profile.periods():
            check(lambda: driver.step(True))
            wait(period/2)
            check(lambda: driver.step(False))
            wait(period/2)
    finally:
        driver.disable()
    wait(profile.settle)


class State(IntEnum):
    IDLE = 0
    MOVING = 1
    FAULT = 2
    DONE = 3


class FeedRegisters(ModbusSlaveContext):
    """One owner, one worker. A fault remains latched until a supervised restart."""
    def __init__(self, driver, profile, clock=perf_counter):
        super().__init__(zero_mode=True)
        self.driver, self.profile, self.clock = driver, profile, clock
        self.lock = RLock()
        self.state = State.IDLE
        self.command = 0
        self.last_status = None
        self.reset_seen = self.done_seen = False
        self.sequence = 0
        self.fault = None
        self.task = None

    def validate(self, fc_as_hex, address, count=1):
        if fc_as_hex == 3:
            return 0 <= address < 2 and 0 < count <= 2-address
        return fc_as_hex in (6, 16) and address == 0 and count == 1

    def trip(self, reason):
        with self.lock:
            if self.state != State.FAULT:
                self.fault = reason
                self.state = State.FAULT
                self.reset_seen = self.done_seen = False

    def disconnect(self):
        with self.lock:
            self.reset_seen = self.done_seen = False
            if self.state == State.MOVING:
                self.trip('COM_TIMEOUT: controller disconnected during feed')

    def _watchdog(self):
        now = self.clock()
        if now >= self.deadline or now - self.last_status >= self.profile.io_timeout:
            self.trip('COM_TIMEOUT: feed or controller status poll expired')

    def _guard(self, output):
        # Called by the GPIO worker independently of progress on the asyncio loop.
        with self.lock:
            self._watchdog()
            if self.state != State.MOVING:
                raise RuntimeError('Feed interrupted')
            if output is not None:
                output()  # serialize the last guard and edge against STOP

    async def _run(self):
        worker = asyncio.create_task(asyncio.to_thread(
            drive, self.driver, self.profile, self._guard))
        try:
            await asyncio.shield(worker)
        except asyncio.CancelledError:
            self.trip('Feed cancelled')
            await asyncio.gather(worker, return_exceptions=True)
            raise
        except Exception as exc:
            self.trip(f'Motor interrupted: {exc}')
        else:
            with self.lock:
                self._watchdog()
                if self.state == State.MOVING:
                    self.state = State.DONE

    def getValues(self, fc_as_hex, address, count=1):
        with self.lock:
            if fc_as_hex == 3 and address + count == 2:
                if self.state == State.MOVING:
                    self._watchdog()  # an already late poll cannot revive the motor
                self.last_status = self.clock()
                if self.state == State.DONE:
                    self.done_seen = True
            return [self.command, int(self.state)][address:address+count]

    def setValues(self, fc_as_hex, address, values):
        if fc_as_hex not in (6, 16) or not self.validate(fc_as_hex, address, len(values)):
            raise ValueError('Only a single command register is writable')
        with self.lock:
            self.command = values[0]
            if self.state == State.FAULT:
                return
            if self.command not in (0, 1):
                self.trip('Unsupported feed command')
            elif self.command == 0:
                if self.state == State.MOVING:
                    self.trip('Controller stop')
                elif self.state == State.DONE:
                    if not self.done_seen:
                        self.trip('Check unacknowledged part before resetting DONE')
                        return
                    self.state = State.IDLE
                    self.done_seen = self.reset_seen = False
                else:
                    self.reset_seen = True
                    self.last_status = None  # require a fresh IDLE read
            elif self.state == State.IDLE:
                now = self.clock()
                if (not self.reset_seen or self.last_status is None
                        or now-self.last_status >= self.profile.io_timeout):
                    self.trip('Missing or expired IDLE handshake')
                    return
                self.reset_seen = False
                self.last_status = now
                self.deadline = now + self.profile.step_timeout
                self.sequence += 1
                self.state = State.MOVING
                self.task = asyncio.create_task(self._run())
            # Ignore duplicate REQ while MOVING or DONE. Never queue another step.

    async def drain(self):
        if self.task is not None:
            await asyncio.shield(self.task)


class ControllerSession(ModbusServerRequestHandler):
    """pymodbus 3.6.x connection hooks. Reject other peers and stale queued requests."""
    def callback_connected(self):
        peer = self.transport.get_extra_info('peername')
        if not peer or peer[0] != self.server.master or self.server.owner is not None:
            self.close()
            return
        self.server.owner = self
        super().callback_connected()

    async def _async_execute(self, request, *addr):
        if self.server.owner is self:
            await super()._async_execute(request, *addr)

    def callback_disconnected(self, call_exc):
        if self.server.owner is self:
            self.server.owner = None
            self.server.registers.disconnect()
        super().callback_disconnected(call_exc)


class ConveyorServer(ModbusTcpServer):
    owner = None

    def __init__(self, registers, network):
        self.registers = registers
        self.master = network['cell_modbus_host']
        context = ModbusServerContext(
            slaves={network['conveyor_modbus_unit_id']: registers}, single=False)
        super().__init__(context, address=(network['conveyor_modbus_host'],
                                           network['conveyor_modbus_port']))

    def callback_new_connection(self):
        return ControllerSession(self)


async def serve(driver, profile, network, *, twin_destination=None):
    from .twin_belt import belt_stream
    registers = FeedRegisters(driver, profile)
    server = ConveyorServer(registers, network)
    done = asyncio.Event()
    loop = asyncio.get_running_loop()

    def stop():
        registers.trip('Server shutdown')
        done.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop)
    reported = False
    try:
        if not await asyncio.wait_for(server.listen(), profile.io_timeout):
            raise OSError('Cannot bind the conveyor address')
        with belt_stream(registers, twin_destination):
            while not done.is_set():
                # Check inputs at idle as well. Avoid concurrent access to gpiod's request.
                if registers.task is None or registers.task.done():
                    try:
                        driver.check()
                    except Exception as exc:
                        registers.trip(str(exc))
                    if registers.fault and not reported:
                        driver.disable()  # retry a failed inactive write, exit if it still fails
                        logging.error('Conveyor FAULT: %s', registers.fault)
                        reported = True
                await asyncio.sleep(0.005)
    finally:
        stop()
        try:
            await asyncio.wait_for(server.shutdown(), profile.io_timeout)
        finally:
            await registers.drain()
            for sig in (signal.SIGINT, signal.SIGTERM):
                loop.remove_signal_handler(sig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True, help='Team config.yaml')
    parser.add_argument('--wiring', type=Path, required=True, help='Local measured motor settings')
    parser.add_argument('--enable-output', action='store_true',
                        help='Explicitly allow motor commands from the configured master')
    parser.add_argument('--twin-destination', help='Optional observer IPv4:UDP-port, status only')
    args = parser.parse_args(argv)
    if args.twin_destination is not None:
        from .twin_belt import endpoint
        try:
            endpoint(args.twin_destination)
        except ValueError as exc:
            parser.error(str(exc))
    config = yaml.safe_load(args.config.read_text())
    field = yaml.safe_load(args.wiring.read_text())
    try:
        wiring = Wiring.load(field)
        profile = Profile.load(config, field)
        net = config['network']
        for key in ('cell_modbus_host', 'conveyor_modbus_host'):
            host = IPv4Address(net[key])
            if (not isinstance(net[key], str) or host.is_loopback or host.is_unspecified
                    or host.is_multicast or host.is_reserved or not host.is_private):
                raise ValueError('Expected a dedicated private IPv4 address')
        if (net['conveyor_modbus_host'] == net['cell_modbus_host']
                or positive('port', net['conveyor_modbus_port'], integer=True) > 65535
                or positive('unit', net['conveyor_modbus_unit_id'], integer=True) > 247):
            raise ValueError('Invalid controller or conveyor endpoint')
    except (KeyError, ValueError, TypeError) as exc:
        parser.error(f'Incomplete or invalid field settings: {exc}')
    if not args.enable_output:
        print(f'Configuration only. GPIO and TCP unopened. Nominal {profile.nominal_seconds():.3f} s.')
        return
    if config['system']['mode'] != 'real':
        parser.error('Field output requires an explicitly commissioned real configuration')
    with gpio_lines(wiring) as driver:
        asyncio.run(serve(driver, profile, net, twin_destination=args.twin_destination))


if __name__ == '__main__':
    main()
