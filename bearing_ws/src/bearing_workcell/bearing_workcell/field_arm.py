"""SO-101 single-turn STS3215 adapter. No auto-discovery or EEPROM writes.

Torque is switched on in one place only: FieldArm.take_hold, at the present position.
"""
import argparse
from contextlib import closing, contextmanager
from dataclasses import asdict, dataclass
import json
from math import isfinite, tau
from numbers import Real
from pathlib import Path
import struct
from threading import Event, Lock, RLock
from time import monotonic, time_ns

from .settings import ARM, BENCH, CFG, model, timeout

# HW-03 and STS3215 protocol 0. See FIELD_ARM.md for the register map.
_BAUD = 1_000_000
_TICK = tau / 4096
_READ = 0x02
_SYNC_WRITE = 0x83
_BROADCAST = 0xFE
_FIRST, _LAST = 3, 66
_GOAL = 42
_TORQUE, _ACC = 40, 41


class ArmFault(RuntimeError):
    """Abort this session. Send only the fixed project code to the controller."""
    def __init__(self, detail, code='JIG_GRASP_FAIL'):
        self.code = code
        super().__init__(f'{code}: {detail}')


class ArmTimeout(ArmFault, TimeoutError):
    pass


def _link_error(detail):
    return ArmTimeout(detail, 'COM_TIMEOUT')


def _remaining(end):
    seconds = end - monotonic()
    if not isfinite(seconds) or seconds <= 0:
        raise _link_error('Serial deadline expired')
    return seconds


def _period():
    # One complete six-axis sample must fit in one 20 Hz state period.
    return min(BENCH['poll_ms'] / 1000, timeout('pick_place_action'))


def _ids(values):
    ids = tuple(values)
    if (len(ids) != len(ARM) or any(type(i) is not int or not 1 <= i <= 252 for i in ids)
            or len(set(ids)) != len(ids)):
        raise ValueError('Specify six distinct validated STS3215 motor IDs')
    return ids


@dataclass(frozen=True)
class Axis:
    """Commissioned URDF-to-encoder mapping and validated native register ceilings."""
    motor_id: int
    zero_tick: int
    sign: int
    min_tick: int
    max_tick: int
    homing_raw: int
    velocity_limit: int
    acceleration_limit: int
    tolerance_tick: int
    max_step_tick: int

    def __post_init__(self):
        if (not all(type(x) is int for x in asdict(self).values())
                or not 1 <= self.motor_id <= 252 or self.sign not in (-1, 1)
                or not 0 <= self.min_tick <= self.zero_tick <= self.max_tick <= 4095
                or not 0 <= self.homing_raw <= 4095
                or not 0 < self.velocity_limit <= 32767
                or not 0 < self.acceleration_limit <= 254
                or not 0 <= self.tolerance_tick < self.max_step_tick <= self.max_tick-self.min_tick):
            raise ValueError('Invalid field calibration or motion limits')

    def angle(self, tick):
        if not self.min_tick <= tick <= self.max_tick:
            raise ArmFault('Position outside commissioned travel')
        return self.sign * (tick - self.zero_tick) * _TICK

    def encode(self, angle, bounds):
        if not isinstance(angle, Real) or isinstance(angle, bool) or not isfinite(angle):
            raise ArmFault('Expected a finite joint angle')
        lower, upper = bounds
        if not lower <= angle <= upper:
            raise ArmFault('Target outside URDF limits')
        tick = self.zero_tick + self.sign * round(angle / _TICK)
        if not lower <= self.angle(tick) <= upper:
            raise ArmFault('Quantized target outside URDF limits')
        return tick


def load_axes(path):
    config = json.loads(Path(path).read_text(encoding='utf-8'))
    if not isinstance(config, dict) or set(config) != set(ARM):
        raise ValueError('Expected a measured profile for exactly the six URDF joints')
    axes = tuple(Axis(**config[key]) for key in ARM)
    _ids(axis.motor_id for axis in axes)
    return axes


@dataclass(frozen=True)
class State:
    motor_id: int
    tick: int
    goal: int
    moving: bool
    torque: bool
    speed: int
    acceleration: int
    goal_time: int
    homing_raw: int
    low: int
    high: int


def _status(motor_id, payload):
    # Single-turn, position-control STS3215 only. No repair writes on mismatch.
    def byte(address):
        return payload[address - _FIRST]

    def word(address):
        return struct.unpack_from('<H', payload, address - _FIRST)[0]

    if word(3) != 777 or byte(5) != motor_id:
        raise ArmFault(f'Unexpected model or motor ID at {motor_id}')
    if byte(18) & 0x10 or byte(33) != 0 or word(56) > 4095:
        raise ArmFault(f'Unsupported feedback or operating mode at {motor_id}')
    if byte(65) or byte(40) not in (0, 1) or byte(66) not in (0, 1):
        raise ArmFault(f'Unhealthy STS3215 status at {motor_id}')
    return State(motor_id, word(56), word(42), bool(byte(66) or word(58) & 0x7fff),
                 bool(byte(40)), word(46), byte(41), word(44), word(31), word(9), word(11))


def _packet(motor_id, instruction, data):
    body = bytes([motor_id, len(data) + 2, instruction]) + data
    return b'\xff\xff' + body + bytes([(~sum(body)) & 255])


class _Bus:
    """One exclusive port, one outstanding request. No retries or port hopping."""
    def __init__(self, port):
        self.port = port

    @classmethod
    def open(cls):
        import serial
        port = serial.Serial(CFG['hardware_ports']['so101_serial'], baudrate=_BAUD,
                             timeout=_period(), write_timeout=_period(), exclusive=True)
        return cls(port)

    def close(self):
        self.port.close()

    def _send(self, packet, end):
        self.port.write_timeout = _remaining(end)
        if self.port.write(packet) != len(packet):
            raise _link_error('Short serial write')
        _remaining(end)

    def sample(self, ids, end):
        return tuple(state for state, _ in self.sample_frames(ids, end))

    def sample_frames(self, ids, end):
        """Retain the verified register block for standalone load monitoring."""
        count = _LAST - _FIRST + 1
        states = []
        self.port.reset_input_buffer()
        for motor_id in _ids(ids):
            self._send(_packet(motor_id, _READ, bytes([_FIRST, count])), end)
            self.port.timeout = _remaining(end)
            reply = self.port.read(count + 6)
            _remaining(end)
            if (len(reply) != count + 6 or reply[:4] != bytes([255, 255, motor_id, count + 2])
                    or sum(reply[2:]) & 255 != 255):
                raise _link_error(f'Invalid or missing reply from motor {motor_id}')
            if reply[4]:
                raise ArmFault(f'Motor {motor_id} error 0x{reply[4]:02x}')
            payload = reply[5:-1]
            states.append((_status(motor_id, payload), payload))
        return tuple(states)

    def _positions(self, ids, ticks, end, speeds=None):
        # SYNC_WRITE has no acknowledgement. Verify goal and position by reading back.
        if speeds is None:
            data = bytes([_GOAL, 2]) + b''.join(struct.pack('<BH', i, t)
                                               for i, t in zip(_ids(ids), ticks, strict=True))
        else:                           # goal, zero goal time, speed
            data = bytes([_GOAL, 6]) + b''.join(struct.pack('<BHHH', i, t, 0, v) for i, t, v in
                                               zip(_ids(ids), ticks, speeds, strict=True))
        self._send(_packet(_BROADCAST, _SYNC_WRITE, data), end)

    def _bytes(self, ids, address, value, end):
        """One byte to the same register of every motor. No acknowledgement: read back."""
        data = bytes([address, 1]) + b''.join(bytes([i, value]) for i in _ids(ids))
        self._send(_packet(_BROADCAST, _SYNC_WRITE, data), end)


def _bounds():
    urdf = model()
    return tuple(tuple(float(urdf.find(f"joint[@name='{name}']/limit").get(k))
                       for k in ('lower', 'upper')) for name in ARM)


def _angles(states, axes, bounds):
    result = []
    for state, axis, (low, high) in zip(states, axes, bounds, strict=True):
        if (state.motor_id != axis.motor_id or state.homing_raw != axis.homing_raw
                or not state.low <= axis.min_tick < axis.max_tick <= state.high <= 4095):
            raise ArmFault('Device calibration differs from approved profile')
        angle = axis.angle(state.tick)
        if not low <= angle <= high:
            raise ArmFault('Feedback outside URDF limits')
        result.append(angle)
    return tuple(result)


def teach(ids, axes=None):
    """Read one stationary sample. No goals, torque enable, or calibration writes."""
    ids = _ids(ids)
    if axes is not None and ids != tuple(a.motor_id for a in axes):
        raise ValueError('Motor order does not match the joint profile')
    with closing(_Bus.open()) as bus:
        states = bus.sample(ids, monotonic() + _period())
    if any(s.moving for s in states):
        raise ArmFault('Moving sample is not a teaching point')
    result = dict(zip(ARM, map(asdict, states), strict=True))
    if axes is not None:
        for key, angle in zip(ARM, _angles(states, axes, _bounds()), strict=True):
            result[key]['position_rad'] = angle
    return result


def _check_drive(states, axes):
    safety = CFG['safety_limits']
    speed = safety['so101_max_vel_scale']
    acceleration = safety['so101_max_acc_scale']
    if not all(type(s) in (float, int) and 0 < s <= .3 for s in (speed, acceleration)):
        raise ArmFault('Invalid team speed/acceleration scale')
    for state, axis in zip(states, axes, strict=True):
        # Read the configured register profile. Never enable torque or change drive tuning.
        if (not state.torque or state.goal_time or
                not 0 < state.speed <= axis.velocity_limit * speed or
                not 0 < state.acceleration <= axis.acceleration_limit * acceleration):
            raise ArmFault(f'Missing torque or unverified motion envelope at {state.motor_id}')


def _settled(states, axes, target):
    if any(s.goal != t for s, t in zip(states, target, strict=True)):
        raise ArmFault('Servo goal readback mismatch')
    return all(not s.moving and abs(s.tick-t) <= a.tolerance_tick
               for s, a, t in zip(states, axes, target, strict=True))


class FieldArm:
    """One position segment at a time. The caller owns the robot interlocks and path."""
    def __init__(self, axes, *, mode, permit=None):
        if mode != 'real':
            raise ValueError('FieldArm requires explicit real mode')
        self.axes = tuple(axes)
        self.ids = _ids(a.motor_id for a in self.axes)
        self.bounds = _bounds()
        self._permit = permit
        self._stopped = Event()
        self._dispatch = RLock()
        self._owner = Lock()
        self._closed = False
        self._estop = None
        self.latest_sample = None
        self.hold_verified = None
        try:
            self._bus = _Bus.open()
        except OSError as exc:
            raise _link_error('Cannot open the configured SO-101 port') from exc

    @property
    def interrupted(self):
        return self._stopped.is_set()

    @property
    def estop(self):
        return self._estop is not False

    def emergency(self, msg):
        # A false update never re-arms a stopped session.
        if msg.data is not False:
            self.interrupt()
        self._estop = msg.data

    def interrupt(self):
        # The I/O owner performs the hold, never a competing serial writer.
        with self._dispatch:
            self._stopped.set()

    stop = interrupt

    def _check(self, end):
        _remaining(end)
        if self.estop or not callable(self._permit) or self._permit() is not True:
            raise ArmFault('Missing emergency-stop state or motion permission')
        if self.interrupted:
            raise ArmFault('Motion session interrupted')
        _remaining(end)

    @contextmanager
    def _exclusive(self):
        if not self._owner.acquire(blocking=False):
            raise ArmFault('Serial operation already in progress')
        try:
            if self._closed or self.interrupted:
                raise ArmFault('Close and revalidate before opening a new session')
            yield
        except BaseException as exc:
            self.interrupt()
            if isinstance(exc, OSError) and not isinstance(exc, ArmFault):
                raise _link_error('Serial I/O failure') from exc
            raise
        finally:
            self._owner.release()

    def _sample(self, end):
        states = self._bus.sample(self.ids, min(end, monotonic()+_period()))
        angles = _angles(states, self.axes, self.bounds)
        # Immutable latest-only feedback. Observers never own or poll this serial port.
        self.latest_sample = (time_ns(), angles)
        return states, angles

    def read(self):
        """Read radians in ARM order, even with torque disabled."""
        with self._exclusive():
            return self._sample(monotonic()+_period())[1]

    def read_ready(self, clear_rad):
        """Read-only startup check. The taught clear pose and the drive must both be settled."""
        with self._exclusive():
            clear = tuple(clear_rad)
            if len(clear) != len(self.axes):
                raise ArmFault('Expected six taught clearance angles')
            ticks = tuple(axis.encode(q, bounds) for axis, q, bounds in
                          zip(self.axes, clear, self.bounds, strict=True))
            states, angles = self._sample(monotonic()+_period())
            _check_drive(states, self.axes)
            if not _settled(states, self.axes, ticks):
                raise ArmFault('Confirm a stationary arm at taught clearance before startup')
            return angles

    def take_hold(self, clear_ticks, reach, acceleration):
        """Torque on where the arm already rests. Sends no other position.

        The operator folds the arm by hand first. Every body axis must be within reach ticks
        of the clear pose, so the first planned segment starts where it was checked.
        """
        with self._exclusive():
            states, _ = self._sample(monotonic()+_period())
            if any(s.moving for s in states):
                raise ArmFault('Arm is moving. Hold it still and start again')
            away = {n: s.tick-t for n, s, t in zip(ARM[:-1], states, clear_ticks)}
            if max(map(abs, away.values())) > reach:
                raise ArmFault(f'Fold the arm to the start pose first. Ticks away: {away}')
            ticks = tuple(s.tick for s in states)
            end = monotonic()+_period()
            self._bus._bytes(self.ids, _ACC, acceleration, end)
            self._bus._positions(self.ids, ticks, end, [20]*len(ticks))
            ready, _ = self._sample(monotonic()+_period())
            if (any(s.goal != t or s.goal_time or s.acceleration != acceleration for s, t in zip(ready, ticks))
                    or max(abs(s.tick-t) for s, t in zip(ready[:-1], ticks)) > 10):
                raise ArmFault('Start values not accepted, or the arm moved. Torque was not requested')
            self._bus._bytes(self.ids, _TORQUE, 1, monotonic()+_period())
            until = monotonic()+1.
            while True:
                states, angles = self._sample(monotonic()+_period())
                if all(s.torque for s in states) and _settled(states, self.axes, ticks):
                    _check_drive(states, self.axes)
                    return angles
                if monotonic() > until:
                    raise ArmFault('Arm did not settle after torque on')
                self._stopped.wait(_period())

    def _hold(self):
        # A new healthy sample is mandatory. Never reuse the last commanded endpoint.
        self.hold_verified = False
        try:
            end = monotonic() + _period()
            states, _ = self._sample(end)
            _check_drive(states, self.axes)
            ticks = tuple(s.tick for s in states)
            self._bus._positions(self.ids, ticks, end)
            current, _ = self._sample(monotonic()+_period())
            _check_drive(current, self.axes)
            self.hold_verified = _settled(current, self.axes, ticks)
        except Exception:
            # A disconnected bus cannot guarantee a physical stop. Preserve the cause
            # from move(), lock out the session and expose an unverified hold.
            self.hold_verified = False

    def _trim(self, ticks, rounds, reach, end):
        """Offset the goals until static friction leaves the body axes within one tick.

        Port of trim_deadband from the team program. Like there, a remainder is not a fault.
        """
        offset, body = [0]*len(ticks), len(ticks)-1
        for _ in range(rounds):
            states, angles = self._sample(end)
            error = [t-s.tick for s, t in zip(states[:body], ticks)]
            if max(map(abs, error)) <= 1:
                return angles
            for i, e in enumerate(error):
                step = round(.9*e) or (e > 0)-(e < 0)
                offset[i] = max(-reach, min(reach, offset[i]+(step if abs(e) > 1 else 0)))
            goals = [max(a.min_tick, min(a.max_tick, t+o)) for a, t, o in zip(self.axes, ticks, offset)]
            self._check(end)
            with self._dispatch:
                if self.interrupted or self.estop:
                    raise ArmFault('Stop requested before trim')
                self._bus._positions(self.ids, goals, end, [90]*len(goals))
            rest = monotonic()+.32
            while monotonic() < rest:
                self._check(end)
                states, angles = self._sample(end)
                _check_drive(states, self.axes)
                self._stopped.wait(_period())
        return angles

    def move(self, target_rad, *, deadline, speed=None, slack=None, trim=None):
        """One bounded segment. deadline is an absolute monotonic timestamp.

        speed (ticks/s) is for the longest axis. The others slow down to arrive together.
        slack (ticks per axis) also accepts an axis that rests short of its goal for 0.4 s:
        friction on the body axes, the held part on the jaw. trim is (rounds, largest offset).
        """
        with self._exclusive():
            if not isfinite(deadline):
                raise _link_error('An action deadline is required')
            end = min(deadline, monotonic()+timeout('pick_place_action'))
            self._check(end)
            target = tuple(target_rad)
            if len(target) != len(self.axes):
                raise ArmFault('Expected six joint angles')
            ticks = tuple(a.encode(q, bound) for a, q, bound in
                          zip(self.axes, target, self.bounds, strict=True))
            sample_end = min(end, monotonic()+_period())
            start, _ = self._sample(sample_end)
            _check_drive(start, self.axes)
            for s, a, t in zip(start, self.axes, ticks, strict=True):
                pending = (s.moving or abs(s.goal-s.tick) > a.tolerance_tick if slack is None
                           else abs(s.goal-s.tick) > slack[self.axes.index(a)])
                if pending or abs(t-s.tick) > a.max_step_tick:
                    raise ArmFault('Moving, pending goal or excessive joint step')
            speeds = None
            if speed is not None:
                limit = min(a.velocity_limit for a in self.axes)*CFG['safety_limits']['so101_max_vel_scale']
                if type(speed) is not int or not 20 <= speed <= limit:
                    raise ArmFault('Speed outside the team limit')
                steps = [abs(t-s.tick) for s, t in zip(start, ticks, strict=True)]
                speeds = [max(20, round(speed*n/max(1, *steps))) for n in steps]
            attempted = False
            try:
                self._check(sample_end)
                with self._dispatch:
                    if self.interrupted or self.estop:
                        raise ArmFault('Stop requested before transmission')
                    _remaining(sample_end)
                    attempted = True
                    if speeds is None:
                        self._bus._positions(self.ids, ticks, sample_end)
                    else:
                        self._bus._positions(self.ids, ticks, sample_end, speeds)
                last, still = [s.tick for s in start], monotonic()
                while True:
                    cycle = monotonic()
                    self._check(end)
                    current, angles = self._sample(end)
                    _check_drive(current, self.axes)
                    done = _settled(current, self.axes, ticks)
                    if slack is not None:
                        # The moving flag can stay set on a stalled jaw, so watch the encoders.
                        if any(abs(s.tick-n) > 1 for s, n in zip(current, last)):
                            last, still = [s.tick for s in current], monotonic()
                        done = done or (monotonic()-still >= .4 and all(
                            abs(s.tick-t) <= n for s, t, n in zip(current, ticks, slack, strict=True)))
                    self._check(end)
                    if done and trim is not None:
                        angles = self._trim(ticks, *trim, end)
                        self._check(end)
                    if done:
                        with self._dispatch:
                            if self.interrupted or self.estop:
                                raise ArmFault('Stop requested at completion')
                            return angles
                    self._stopped.wait(max(0., min(end, cycle+_period())-monotonic()))
            except BaseException:
                self.interrupt()
                if attempted:
                    self._hold()
                raise

    def close(self):
        self.interrupt()
        if not self._owner.acquire(timeout=timeout('pick_place_action')):
            raise _link_error('Arm bus still in use')
        try:
            if not self._closed:
                self._closed = True
                self._bus.close()
        finally:
            self._owner.release()


def main(argv=None):
    parser = argparse.ArgumentParser(description='Read-only SO-101 joint teaching snapshot')
    parser.add_argument('--read', action='store_true', required=True,
                        help='Open only the configured serial device for one sample')
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--ids', type=int, nargs=len(ARM), metavar=ARM)
    source.add_argument('--profile', type=Path, help='Measured six-axis JSON profile')
    args = parser.parse_args(argv)
    try:
        axes = load_axes(args.profile) if args.profile else None
        ids = [a.motor_id for a in axes] if axes else args.ids
        print(json.dumps(teach(ids, axes), indent=2, allow_nan=False))
    except (OSError, TypeError, ValueError, ArmFault) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
