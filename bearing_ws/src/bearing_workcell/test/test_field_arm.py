"""Software bus only. Configuration values below are intentionally fictitious."""
from dataclasses import asdict, replace
import json
import struct

import pytest

from bearing_workcell import field_arm as arm


@pytest.fixture
def axes():
    return tuple(arm.Axis(i, 2000, 1 if (i // 10) % 2 else -1, 1200, 2800, 3, 100, 50, 2, 60)
                 for i in (12, 22, 32, 42, 52, 62))


class SerialDouble:
    def __init__(self, axes):
        self.ids = tuple(a.motor_id for a in axes)
        self.registers = {}
        self.output = []
        self.reads = []
        self.closed = False
        self.change = None
        for i in self.ids:
            r = self.registers[i] = bytearray(67)
            r[3:6] = bytes([9, 3, i])
            struct.pack_into('<HH', r, 9, 1100, 3000)
            r[31], r[40], r[41] = 3, 1, 7
            struct.pack_into('<HHH', r, 42, 2000, 0, 20)
            struct.pack_into('<H', r, 56, 2000)

    def reset_input_buffer(self):
        pass

    def close(self):
        self.closed = True

    def write(self, packet):
        assert not self.closed and packet[:2] == b'\xff\xff'
        assert sum(packet[2:]) & 255 == 255 and len(packet) == packet[3] + 4
        if packet[4] == 2:
            assert packet[5:-1] == bytes([3, 64])
            self.reads.append(packet[2])
        else:
            assert packet[2:7] == bytes([254, 22, 131, 42, 2])
            values = dict(struct.iter_unpack('<BH', packet[7:-1]))
            assert tuple(values) == self.ids
            self.output.append(values)
            for i, tick in values.items():
                struct.pack_into('<H', self.registers[i], 42, tick)
        return len(packet)

    def read(self, count):
        assert count == 70
        i = self.reads[-1]
        response = bytearray([255, 255, i, 66, 0]) + self.registers[i][3:]
        response.append(255 - (sum(response[2:]) & 255))
        if self.change:
            self.change(response)
        return bytes(response)


@pytest.fixture
def wire(axes, monkeypatch):
    fake = SerialDouble(axes)
    monkeypatch.setattr(arm._Bus, 'open', lambda: arm._Bus(fake))
    return fake


def test_raw_and_calibrated_read_only(axes, wire):
    struct.pack_into('<H', wire.registers[22], 56, 2010)
    assert 'position_rad' not in arm.teach(wire.ids)['shoulder_lift']
    wire.closed = False
    snapshot = arm.teach(wire.ids, axes)
    assert snapshot['shoulder_lift']['position_rad'] == pytest.approx(-10 * arm._TICK)
    assert tuple(snapshot) == arm.ARM
    assert wire.reads == list(wire.ids) * 2
    assert wire.closed and not wire.output


@pytest.mark.parametrize('ids', [[], [1]*6, [1, 2, 3, 4, 5, 254], [True, 2, 3, 4, 5, 6]])
def test_no_default_or_broadcast_addresses(ids, wire):
    with pytest.raises(ValueError):
        arm.teach(ids)
    assert not wire.reads and not wire.output


def test_read_cli_explicit(axes, wire, tmp_path, capsys):
    with pytest.raises(SystemExit):
        arm.main([])
    assert not wire.reads
    profile = tmp_path / 'fake.json'
    profile.write_text(json.dumps(dict(zip(arm.ARM, map(asdict, axes)))))
    arm.main(['--read', '--profile', str(profile)])
    assert json.loads(capsys.readouterr().out)['elbow_flex']['position_rad'] == 0.
    assert not wire.output
    profile.write_text('{}')
    with pytest.raises(ValueError):
        arm.load_axes(profile)


@pytest.mark.parametrize('address,value', [(3, 8), (5, 40), (18, 16), (31, 4), (33, 1),
                                            (57, 16), (58, 1), (65, 4), (66, 1)])
def test_no_teaching_with_bad_identity_motion_or_calibration(axes, wire, address, value):
    wire.registers[12][address] = value
    with pytest.raises(arm.ArmFault):
        arm.teach(wire.ids, axes)
    assert wire.closed and not wire.output


def test_no_serial_open_without_request(monkeypatch):
    import serial
    opened = []
    monkeypatch.setattr(serial, 'Serial', lambda *a, **kw: opened.append((a, kw)))
    with pytest.raises(SystemExit):
        arm.main(['--help'])
    assert not opened
    arm._Bus.open()
    ((device,), kwargs), = opened
    assert device == arm.CFG['hardware_ports']['so101_serial']
    assert kwargs['baudrate'] == 1_000_000 and kwargs['exclusive'] is True
    assert 0 < kwargs['timeout'] <= .05 and 0 < kwargs['write_timeout'] <= .05


class Stop:
    def __init__(self, data):
        self.data = data


@pytest.fixture
def driver(axes, wire):
    robot = arm.FieldArm(axes, mode='real', permit=lambda: True)
    robot.emergency(Stop(False))
    yield robot
    robot.close()


def request(robot, *, deadline=None):
    return robot.move([10 * arm._TICK] * 6, deadline=arm.monotonic()+1 if deadline is None else deadline)


def arrive(wire):
    for r in wire.registers.values():
        r[56:58] = r[42:44]


def test_move_uses_current_six_joint_feedback_and_never_writes_tuning(driver, wire):
    assert driver.read() == (0.,) * 6
    wire.change = lambda response: arrive(wire) if wire.output else None
    assert request(driver) == pytest.approx([10 * arm._TICK] * 6)
    assert wire.output == [dict(zip(wire.ids, [2010, 1990] * 3))]
    assert driver.hold_verified is None and not driver.interrupted


@pytest.mark.parametrize('reason', ['mode', 'no_permit', 'no_estop', 'stop', 'cleared', 'closed',
                                    'torque', 'speed', 'accel', 'unlimited', 'time', 'moving', 'unsettled'])
def test_refuses_unverified_actuation(axes, wire, reason):
    if reason == 'mode':
        with pytest.raises(ValueError):
            arm.FieldArm(axes, mode='sim')
        return
    driver = arm.FieldArm(axes, mode='real', permit=None if reason == 'no_permit' else lambda: True)
    if reason != 'no_estop':
        driver.emergency(Stop(False))
    if reason in ('stop', 'cleared'):
        driver.emergency(Stop(True))
        if reason == 'cleared':
            driver.emergency(Stop(False))
    if reason == 'closed':
        driver.close()
    edits = {'torque': (40, 0), 'speed': (46, 31), 'accel': (41, 16), 'unlimited': (46, 0),
             'time': (44, 1), 'moving': (66, 1), 'unsettled': (42, 4)}
    if reason in edits:
        pos, value = edits[reason]
        wire.registers[52][pos] = value
    with pytest.raises(arm.ArmFault):
        request(driver)
    assert driver.interrupted and not wire.output
    driver.close()


@pytest.mark.parametrize('scale', [.31, 0, -1, float('nan'), True])
def test_invalid_scales_block_motion(scale, driver, wire, monkeypatch):
    monkeypatch.setitem(arm.CFG['safety_limits'], 'so101_max_acc_scale', scale)
    with pytest.raises(arm.ArmFault):
        request(driver)
    assert not wire.output


@pytest.mark.parametrize('q', [float('inf'), float('nan'), -10., .2, True])
def test_step_urdf_and_nonfinite_rejections(q, driver, wire):
    with pytest.raises(arm.ArmFault):
        driver.move([q] * 6, deadline=arm.monotonic()+1)
    assert not wire.output


@pytest.mark.parametrize('fault', ['checksum', 'wrong_id', 'short', 'fault', 'timeout'])
def test_preflight_transport_fault_latches_and_never_retries(driver, wire, fault):
    def corrupt(response):
        if fault == 'short':
            response.pop()
        elif fault == 'timeout':
            raise OSError('unplugged')
        elif fault == 'checksum':
            response[5] ^= 1
        else:
            response[4 if fault == 'fault' else 2] ^= 1
            response[-1] = 255 - (sum(response[2:-1]) & 255)
    wire.change = corrupt
    with pytest.raises(arm.ArmFault) as exc:
        request(driver)
    assert exc.value.code == ('JIG_GRASP_FAIL' if fault == 'fault' else 'COM_TIMEOUT')
    assert driver.interrupted and not wire.output
    wire.change = None
    with pytest.raises(arm.ArmFault):
        request(driver)
    assert len(wire.reads) == 1 and not wire.output


def test_expired_action_is_not_dispatched(driver, wire):
    with pytest.raises(TimeoutError):
        request(driver, deadline=arm.monotonic()-1.)
    assert not wire.reads and not wire.output


def test_cancel_before_dispatch_blocks_write(driver, wire):
    wire.change = lambda response: driver.interrupt()
    with pytest.raises(arm.ArmFault):
        request(driver)
    assert not wire.output


@pytest.mark.parametrize('event', ['estop', 'interrupt', 'lost_permit', 'bad_echo', 'timeout', 'disconnect'])
def test_interruption_holds_actual_new_position_and_never_resumes(driver, wire, event, monkeypatch):
    # Trigger after dispatch, before success. A second sample yields a new position.
    stamp = [30.]
    monkeypatch.setattr(arm, 'monotonic', lambda: stamp[0])
    def during(response):
        if wire.output:
            if event == 'disconnect':
                raise OSError('USB lost')
            wire.change = None
            if event == 'estop':
                driver.emergency(Stop(True))
                driver.emergency(Stop(False))
            elif event == 'interrupt':
                driver.interrupt()
            elif event == 'lost_permit':
                driver._permit = lambda: False
            elif event == 'bad_echo':
                response[42-3+5] ^= 1
                response[-1] = 255 - (sum(response[2:-1]) & 255)
            elif event == 'timeout':
                stamp[0] += 2.
            for r in wire.registers.values():
                struct.pack_into('<H', r, 56, 2003)
    wire.change = during
    with pytest.raises(arm.ArmFault) as exc:
        request(driver)
    assert exc.value.code == ('COM_TIMEOUT' if event in ('timeout', 'disconnect') else 'JIG_GRASP_FAIL')
    assert driver.interrupted
    if event == 'disconnect':
        assert len(wire.output) == 1 and driver.hold_verified is False
    else:
        assert len(wire.output) == 2 and driver.hold_verified is True
        assert wire.output[-1] == dict.fromkeys(wire.ids, 2003)
    n = len(wire.reads)
    with pytest.raises(arm.ArmFault):
        request(driver)
    assert len(wire.reads) == n


def test_simultaneous_goals_rejected_by_single_owner(driver, wire):
    observed = []
    def other_goal(response):
        wire.change = None
        with pytest.raises(arm.ArmFault, match='in progress'):
            request(driver)
        observed.append(True)
        driver.interrupt()
    wire.change = other_goal
    with pytest.raises(arm.ArmFault):
        request(driver)
    assert observed == [True] and not wire.output


@pytest.mark.parametrize('key,value', [('motor_id', 254), ('sign', 0), ('max_tick', 4500),
                                       ('tolerance_tick', 60), ('zero_tick', 0), ('velocity_limit', 0)])
def test_bad_axis_input_rejected(axes, key, value):
    with pytest.raises(ValueError):
        replace(axes[0], **{key: value})


def test_real_pyserial_against_pseudoterminal(monkeypatch, axes):
    """Exercise actual pyserial byte framing through an OS pair, with no USB device."""
    from concurrent.futures import ThreadPoolExecutor
    from contextlib import closing
    import os
    import pty
    from select import select

    master, slave = pty.openpty()
    try:
        monkeypatch.setitem(arm.CFG['hardware_ports'], 'so101_serial', os.ttyname(slave))
        fake = SerialDouble(axes)

        def peer():
            for _ in range(13):  # 6 reads, one sync write, 6 replies
                packet = bytearray()
                while len(packet) < 4 or len(packet) < packet[3]+4:
                    assert select([master], [], [], 1)[0], 'Peer timed out'
                    packet.extend(os.read(master, (packet[3]+4 if len(packet) >= 4 else 4)-len(packet)))
                fake.write(packet)
                if packet[4] == 2:
                    os.write(master, fake.read(70))
                else:
                    arrive(fake)

        with closing(arm.FieldArm(axes, mode='real', permit=lambda: True)) as port:
            port.emergency(Stop(False))
            with ThreadPoolExecutor(max_workers=1) as pool:
                task = pool.submit(peer)
                assert request(port) == pytest.approx([10 * arm._TICK] * 6)
                task.result(timeout=1)
        assert len(fake.output) == 1 and len(fake.reads) == 12
    finally:
        os.close(slave)
        os.close(master)


def test_short_write_and_lost_hold_must_not_resume(driver, wire, monkeypatch):
    write = wire.write

    def lost(packet):
        if packet[4] == 131:
            return 0
        return write(packet)
    monkeypatch.setattr(wire, 'write', lost)
    with pytest.raises(arm.ArmTimeout, match='Short serial write'):
        request(driver)
    assert driver.interrupted and driver.hold_verified is False
    monkeypatch.setattr(wire, 'write', write)
    with pytest.raises(arm.ArmFault):
        request(driver)
    assert not wire.output


def test_stop_while_waiting_for_next_sample(driver, wire):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event
    seen = Event()

    def mark(response):
        if wire.output:
            seen.set()
    wire.change = mark
    with ThreadPoolExecutor(max_workers=1) as pool:
        job = pool.submit(request, driver)
        assert seen.wait(1)
        driver.interrupt()
        with pytest.raises(arm.ArmFault):
            job.result(timeout=1)
    assert driver.interrupted and driver.hold_verified
    assert len(wire.output) == 2 and wire.output[-1] == dict.fromkeys(wire.ids, 2000)


def test_clearance_read_checks_drive_without_writing(driver, wire):
    assert driver.latest_sample is None
    struct.pack_into('<H', wire.registers[12], 56, 2001)
    q = driver.read_ready([0.]*6)
    stamp, measured = driver.latest_sample
    assert stamp > 0 and measured == q
    assert q[0] == pytest.approx(arm._TICK)  # measured encoder, not goal register
    assert not wire.output and wire.reads == list(wire.ids)


@pytest.mark.parametrize('address,value', [(40, 0), (41, 0), (46, 255), (56, 2030),
                                            (42, 2001), (66, 1), (31, 0)])
def test_readiness_faults_latch_without_writing(driver, wire, address, value):
    struct.pack_into('<H' if address in (56, 42) else '<B', wire.registers[12], address, value)
    with pytest.raises(arm.ArmFault):
        driver.read_ready([0.]*6)
    assert driver.interrupted and not wire.output


class LooseDouble(SerialDouble):
    """Torque off. Obeys the one-byte and timed writes; optionally sags or ignores torque."""
    def __init__(self, axes, sag=0, deaf=False):
        super().__init__(axes)
        self.sag, self.deaf, self.log = sag, deaf, []
        for r in self.registers.values():
            r[40], r[41] = 0, 0
            struct.pack_into('<HHH', r, 42, 1500, 0, 0)         # stale goal far away
            struct.pack_into('<H', r, 56, 2010)

    def write(self, packet):
        if packet[4] == 2:
            return super().write(packet)
        address, size = packet[5:7]
        rows = [packet[k:k+size+1] for k in range(7, len(packet)-1, size+1)]
        assert packet[2] == 254 and packet[4] == 131 and tuple(r[0] for r in rows) == self.ids
        self.log.append((address, [bytes(r[1:]) for r in rows]))
        for row in rows:
            r = self.registers[row[0]]
            if address != 40 or not self.deaf:
                r[address:address+size] = row[1:]
            if address == 42 and self.sag:
                struct.pack_into('<H', r, 56, 2010+self.sag)
        return len(packet)


def loose(axes, monkeypatch, **kw):
    fake = LooseDouble(axes, **kw)
    monkeypatch.setattr(arm._Bus, 'open', lambda: arm._Bus(fake))
    return fake, arm.FieldArm(axes, mode='real', permit=lambda: True)


def test_torque_on_only_at_the_present_position(axes, monkeypatch):
    fake, robot = loose(axes, monkeypatch)
    robot.take_hold([2000]*6, 60, 7)
    assert [a for a, _ in fake.log] == [41, 42, 40]             # torque last
    assert all(struct.unpack('<HHH', row) == (2010, 0, 20) for row in fake.log[1][1])
    assert not robot.interrupted
    robot.close()


def test_no_write_when_the_arm_is_not_folded(axes, monkeypatch):
    fake, robot = loose(axes, monkeypatch)
    with pytest.raises(arm.ArmFault, match='Fold the arm'):
        robot.take_hold([2000, 1900, 2000, 2000, 2000, 2000], 60, 7)
    assert not fake.log


def test_no_torque_when_the_arm_sags_before_it(axes, monkeypatch):
    fake, robot = loose(axes, monkeypatch, sag=11)
    with pytest.raises(arm.ArmFault, match='Torque was not requested'):
        robot.take_hold([2000]*6, 60, 7)
    assert 40 not in [a for a, _ in fake.log]


def test_ignored_torque_request_is_a_fault(axes, monkeypatch):
    _, robot = loose(axes, monkeypatch, deaf=True)
    with pytest.raises(arm.ArmFault, match='did not settle'):
        robot.take_hold([2000]*6, 60, 7)
    assert robot.interrupted
