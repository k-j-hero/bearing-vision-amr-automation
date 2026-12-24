"""Part A bench recovery at the ROS callback and Modbus client boundaries."""
import asyncio
from time import monotonic
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
from sensor_msgs.msg import CameraInfo, Image

from bearing_workcell.camera import Camera
from bearing_workcell import check
from bearing_workcell.conveyor import GazeboBelt, Registers, State


@pytest.mark.parametrize('stop', ['reg0', 'estop', 'rapid_restart'])
@pytest.mark.parametrize('inflight', ['speed', 'position'])
def test_stop_preempts_slow_gazebo_io_without_consuming_part(stop, inflight):
    registers = Registers()
    registers.setValues(6, 0, [0])
    registers.setValues(6, 0, [1])
    step = registers.sequence
    belt = GazeboBelt(Mock(), '608ZZ', trial=2)
    stopped, zeroed, staged = [], [], []

    async def delay_reply():
        stopped.append(monotonic())
        if stop == 'estop':
            registers.emergency(True)
        else:
            registers.setValues(6, 0, [0])
        assert registers.state == State.FAULT
        if stop == 'rapid_restart':
            registers.setValues(6, 0, [0])
            registers.setValues(6, 0, [1])
        await asyncio.sleep(.120)
        pytest.fail('Motion stayed blocked on the delayed reply')

    async def set_body(name, xyz, speed, deadline):
        if name != 'tread':
            staged.append(name)
        elif speed and not stopped and inflight == 'speed':
            await delay_reply()
        elif not speed and stopped:
            zeroed.append(monotonic())

    async def position(name, deadline):
        if not stopped and inflight == 'position':
            await delay_reply()
        return belt.goal

    belt.set_body, belt.position = set_body, position

    async def run():
        def active(sequence):
            return registers.state == State.MOVING and registers.sequence == sequence

        await belt.feed(lambda: active(step), 1., 0., monotonic()+4.)
        assert len(zeroed) == 1 and 0 <= zeroed[0] - stopped[0] < .050
        assert belt.index == 0
        if stop != 'rapid_restart':
            registers.emergency(False)
            assert registers.state == State.FAULT
            registers.setValues(6, 0, [0])
            registers.setValues(6, 0, [1])
        assert active(step+1)
        await belt.feed(lambda: active(step+1), 1., 0., monotonic()+4.)
        assert belt.index == 1 and staged == ['bearing', 'bearing']

    asyncio.run(run())


@pytest.mark.parametrize('condition', ['stop', 'invalid', 'done'])
def test_feed_finishes_only_on_active_valid_measurement(condition):
    belt = GazeboBelt(Mock(), '608ZZ', trial=2)
    belt.set_body = AsyncMock()
    moving = True

    async def position(name, _deadline):
        nonlocal moving
        if name == 'bearing':
            if condition == 'stop':
                moving = False
            if condition == 'invalid':
                return (float('nan'), *belt.goal[1:])
        return belt.goal

    belt.position = position
    feed = belt.feed(lambda: moving, 1., 0., 1.)
    if condition == 'invalid':
        with pytest.raises(RuntimeError, match='outside pickup tolerance'):
            asyncio.run(feed)
    else:
        asyncio.run(feed)
    assert belt.index == int(condition == 'done')
    assert belt.set_body.await_args.args[2] == 0.


@pytest.mark.parametrize('invalid', [False, True])
def test_route_belt_samples_near_stop_and_never_commands_nan(monkeypatch, invalid):
    from bearing_workcell import conveyor
    from math import isfinite

    belt = GazeboBelt(Mock(), '608ZZ', route_feed=True)
    models = SimpleNamespace(model_names=['ut_608ZZ_0'])
    monkeypatch.setattr(conveyor, 'call', AsyncMock(return_value=models))
    poll = conveyor.BENCH['poll_ms']/1000
    x, y, z = belt.goal
    # The penultimate position is within one coarse polling interval of the
    # target, but still farther than one fast sample from the target.
    speed = y-belt.start[1]
    samples = [(x, y - speed*poll/5, z), (x, float('nan') if invalid else y, z), belt.goal]
    belt.position = AsyncMock(side_effect=samples)
    belt.set_body = AsyncMock()
    feed = belt.feed(lambda: True, 1., poll, monotonic()+4.)
    if invalid:
        with pytest.raises(RuntimeError, match='Invalid belt position'):
            asyncio.run(feed)
        assert belt.index == 0
    else:
        asyncio.run(feed)
        assert belt.index == 1
    assert [c.args[0] for c in belt.position.await_args_list[:2]] == ['tread', 'tread']
    name, xyz, speed, _ = belt.set_body.await_args.args
    assert name == 'tread' and speed == 0. and all(isfinite(v) for v in xyz)


@pytest.mark.parametrize('distance,remaining,expected', [
    (.006, .005, 2),  # include RPC travel, not just the 2 ms sleep
    (.025, .015, 3),  # delayed reply must not cause an early stop
])
def test_route_stop_uses_bounded_previous_tread_motion(monkeypatch, distance, remaining, expected):
    from bearing_workcell import conveyor

    belt = GazeboBelt(Mock(), '606ZZ', route_feed=True)
    models = SimpleNamespace(model_names=['ut_606ZZ_0'])
    monkeypatch.setattr(conveyor, 'call', AsyncMock(return_value=models))
    poll = conveyor.BENCH['poll_ms']/1000
    x, y, z = belt.goal
    speed = y-belt.start[1]
    samples = iter([remaining+distance, remaining, 0.])

    async def position(name, deadline):
        if name == 'tread':
            return x, y-speed*next(samples), z
        return belt.goal

    belt.position = AsyncMock(side_effect=position)
    belt.set_body = AsyncMock()
    asyncio.run(belt.feed(lambda: True, 1., poll, monotonic()+4.))
    assert [a.args[0] for a in belt.position.await_args_list] == ['tread']*expected+['ut_606ZZ_0']
    assert sum(a.args[0] != 'tread' for a in belt.set_body.await_args_list) == 1
    assert belt.index == 1


def test_mixed_feed_draws_one_seed_per_world_and_replays_every_entry(monkeypatch):
    from pathlib import Path
    import runpy

    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from bearing_workcell.conveyor import bearing_position, spawn_position

    launcher = Path(__file__).resolve().parents[1]/'launch'/'bench.launch.py'
    module = runpy.run_path(str(launcher))
    resolve = module['resolve_spawn_seed']
    context = LaunchContext()
    for action in module['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument) and action.name == 'spawn_seed':
            action.execute(context)
    default = context.launch_configurations['spawn_seed']
    draw = Mock(side_effect=[1218, 2**53-1])
    monkeypatch.setitem(resolve.__globals__, 'randbits', draw)
    assert resolve(default, False) == -1
    assert resolve('-1', True) == -1
    assert resolve('0', True) == 0
    assert resolve(str(2**63-1), True) == 2**63-1
    draw.assert_not_called()

    def batch(seed):
        return [spawn_position(bearing_position(0), seed, i) for i in range(18)]

    first, second = resolve(default, True), resolve(default, True)
    assert (first, second) == (1218, 2**53-1)
    assert batch(first) != batch(second)
    assert batch(first) == batch(resolve(str(first), True))
    assert batch(second) == batch(resolve(str(second), True))
    assert draw.call_count == 2
    for value, mixed in [('-2', True), (str(2**63), True), ('0', False), ('bad', True)]:
        with pytest.raises(ValueError):
            resolve(value, mixed)


def test_uniform_entry_draws_each_axis_independently(monkeypatch):
    from bearing_workcell import conveyor

    rng = Mock()
    rng.uniform.side_effect = [.012, -.006]
    monkeypatch.setattr(conveyor, 'Random', Mock(return_value=rng))
    start = (0., 0., .25)
    assert conveyor.spawn_position(start, 0, 1) == (.012, -.006, .25)
    dx, dy = conveyor.BENCH['spawn_half_range_m']
    assert [c.args for c in rng.uniform.call_args_list] == [(-dx, dx), (-dy, dy)]


def test_entry_offsets_fit_tread_and_replay_by_serial():
    from bearing_workcell.conveyor import BENCH, bearing_position, spawn_position
    from bearing_workcell.geometry import conveyor
    import xml.etree.ElementTree as ET

    xml = ET.fromstring('<sdf><world/></sdf>')
    conveyor(xml, ET.Element('link'))
    size = xml.findtext("world/model[@name='tread']/link/collision/geometry/box/size")
    width, length, _ = map(float, size.split())
    dx, dy = BENCH['spawn_half_range_m']
    radius = max(spec[1] for spec in BENCH['bearings'].values())/2
    assert (dx, dy) == (.015, .008)
    clearance = radius + BENCH['pick_tolerance_m']
    assert dx + clearance <= width / 2
    assert dy + clearance <= min(length / 2, BENCH['belt_end_margin_m'])
    for part in BENCH['bearings']:
        start = bearing_position(0, part)
        assert spawn_position(start, -1, 0) == start
        batch = [spawn_position(start, 1218, i) for i in range(18)]
        assert len(set(batch)) == 18
        assert batch[3] == spawn_position(start, 1218, 3)
        assert batch[3] != spawn_position(start, 0, 3)
        for x, y, z in batch:
            assert abs(x-start[0]) <= dx and abs(y-start[1]) <= dy and z == start[2]


@pytest.mark.parametrize('seed, mixed', [(-2, True), (0, False), (1218, False)])
def test_random_entry_requires_valid_seed_and_mixed_simulation(seed, mixed):
    with pytest.raises(ValueError, match='spawn_seed'):
        GazeboBelt(Mock(), '608ZZ', route_feed=mixed, spawn_seed=seed)


@pytest.mark.parametrize('limits', [(.05, .008), (.015, .012), (.015, -.008), (.015, float('nan'))])
def test_entry_rejects_invalid_ranges_and_reserves_stop_margin(monkeypatch, limits):
    from bearing_workcell import conveyor

    monkeypatch.setitem(conveyor.BENCH, 'spawn_half_range_m', limits)
    start = conveyor.bearing_position(0)
    assert conveyor.spawn_position(start, -1, 0) == start
    with pytest.raises(RuntimeError, match='Invalid simulated belt entry range'):
        conveyor.spawn_position(start, 1218, 0)


@pytest.mark.parametrize('seed', [-1, 1218])
def test_entry_offsets_do_not_move_tread_or_relax_stop_check(monkeypatch, seed):
    from bearing_workcell import conveyor

    belt = GazeboBelt(Mock(), '608ZZ', route_feed=True, spawn_seed=seed)
    models = SimpleNamespace(model_names=['ut_606ZZ_0'])
    monkeypatch.setattr(conveyor, 'call', AsyncMock(return_value=models))
    belt.set_body = AsyncMock()
    start = conveyor.bearing_position(0, '606ZZ')
    goal = conveyor.bearing_position(1, '606ZZ')
    entry = conveyor.spawn_position(start, seed, 0)
    limit = conveyor.BENCH['pick_tolerance_m']
    assert limit == .003
    expected = entry[0], entry[1] + (goal[1] - start[1]), goal[2]
    outside = (expected[0] + limit + .0001, *expected[1:])
    inside = (expected[0] + limit - .0001, *expected[1:])
    belt.position = AsyncMock(side_effect=[goal, outside, goal, inside])

    def feed():
        asyncio.run(belt.feed(lambda: True, 1., 0., monotonic()+4.))

    with pytest.raises(RuntimeError, match='outside pickup tolerance'):
        feed()
    assert belt.index == 0
    feed()
    assert belt.index == 1
    assert belt.start == start and belt.goal == goal
    messages = [c.args[0] for c in belt.logger.info.call_args_list]
    assert messages[-1].startswith('contact feed: xyz=') and messages[-1].endswith('error=2.900 mm')
    if seed != -1:
        from math import dist
        assert dist(goal, expected) > limit
        assert f'nominal_delta_mm={dist(goal, inside)*1000:.3f}' in messages[-2]
        assert 'transport_error_mm=2.900' in messages[-2]
    else:
        assert len(messages) == 2
    calls = belt.set_body.await_args_list
    assert [c.args[1] for c in calls if c.args[0] == 'ut_606ZZ_0'] == [entry, entry]
    assert all(c.args[1][0] == start[0] for c in calls if c.args[0] == 'tread')
    assert [c.args[1][:2] for c in calls if c.args[2]] == [start[:2]] * 2


def frame(message_type, stamp, frame_id='color'):
    message = message_type()
    message.header.stamp.sec, message.header.stamp.nanosec = stamp
    message.header.frame_id = frame_id
    return message


def deliver_pair(camera, stamp, frame_id='color'):
    camera.receive(frame(Image, stamp, frame_id))
    camera.receive(frame(CameraInfo, stamp, frame_id))


def test_fresh_pair_ignores_replays_and_delayed_messages(monkeypatch):
    camera = Camera(Mock())
    deliver_pair(camera, (8, 30))
    camera.receive(frame(CameraInfo, (8, 40)))  # unmatched until a newer pair is ready
    arrivals = iter([
        lambda: deliver_pair(camera, (8, 30)),
        lambda: deliver_pair(camera, (8, 29), 'another_frame'),
        lambda: deliver_pair(camera, (8, 50)),
    ])
    monkeypatch.setattr(camera.condition, 'wait', lambda seconds: next(arrivals)())
    image, info = camera.pair(fresh=True)
    assert image.header.stamp.nanosec == info.header.stamp.nanosec == 50
    camera.receive(frame(Image, (8, 40)))
    assert camera.pair() == (image, info)
    assert camera.received == 2


def test_capture_clock_reset_requires_new_session_for_lower_stamps():
    camera = Camera(Mock())
    deliver_pair(camera, (8, 30))
    deliver_pair(camera, (0, 0))
    camera.timeout = 0
    with pytest.raises(TimeoutError, match='COM_TIMEOUT'):
        camera.pair(fresh=True)
    assert camera.received == 1
    restarted_camera = Camera(Mock())
    deliver_pair(restarted_camera, (0, 0))
    assert restarted_camera.pair()[1].header.stamp.sec == 0


def modbus_client(*observed_states):
    client = Mock()
    client.read_holding_registers.side_effect = [
        SimpleNamespace(registers=[state], isError=lambda: False) for state in observed_states
    ]
    client.write_register.return_value.isError.return_value = False
    return client


def commands(client):
    return [call.args[1] for call in client.write_register.call_args_list]


def test_held_done_resumes_existing_part(monkeypatch):
    client = modbus_client(State.DONE, State.DONE, State.IDLE)
    monkeypatch.setattr(check, 'sleep', lambda seconds: None)
    assert check.feed(client) is None
    assert commands(client) == [0]


def test_held_done_failed_ack_does_not_feed():
    client = modbus_client(State.DONE, State.FAULT)
    with pytest.raises(RuntimeError, match='No IDLE'):
        check.feed(client)
    assert commands(client) == [0]


def test_stuck_done_ack_times_out_without_resupplying(monkeypatch):
    client = modbus_client(State.DONE, State.DONE, State.DONE)
    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(check, 'monotonic', lambda: clock.now)
    monkeypatch.setattr(check, 'sleep', lambda seconds: setattr(clock, 'now', check.timeout('modbus_io') + 1))
    with pytest.raises(TimeoutError, match='COM_TIMEOUT'):
        check.feed(client)
    assert commands(client) == [0]


@pytest.mark.parametrize('initial', [State.MOVING, State.FAULT])
def test_active_or_faulted_feed_is_left_alone(initial):
    client = modbus_client(initial)
    with pytest.raises(RuntimeError, match='not idle'):
        check.feed(client)
    assert commands(client) == []


def test_fault_during_feed_is_preserved():
    client = modbus_client(State.IDLE, State.IDLE, State.MOVING, State.FAULT)
    with pytest.raises(RuntimeError, match='FAULT'):
        check.feed(client)
    assert commands(client) == [0, 1]


def test_lost_reply_while_moving_does_not_acknowledge():
    client = modbus_client(State.IDLE, State.IDLE, State.MOVING)
    replies = list(client.read_holding_registers.side_effect)
    client.read_holding_registers.side_effect = [*replies, OSError('connection lost')]
    with pytest.raises(TimeoutError, match='COM_TIMEOUT'):
        check.feed(client)
    assert commands(client) == [0, 1]


def test_new_feed_reports_elapsed_time(monkeypatch):
    client = modbus_client(State.IDLE, State.IDLE, State.MOVING, State.MOVING,
                           State.DONE, State.DONE, State.IDLE)
    monkeypatch.setattr(check, 'sleep', lambda seconds: None)
    assert check.feed(client) >= 0
    assert commands(client) == [0, 1, 1, 0]


@pytest.mark.parametrize('stop_at,expected', [(1, []), (2, [0]), (3, [0, 1, 0])])
def test_guard_stops_mock_supply_on_usb_interruption(stop_at, expected):
    client = modbus_client(State.IDLE, State.IDLE, State.MOVING, State.MOVING)
    guard = Mock(side_effect=[None]*(stop_at-1) + [RuntimeError('E-stop')])
    with pytest.raises(RuntimeError, match='E-stop'):
        check.feed(client, guard=guard)
    assert commands(client) == expected
