"""Part A bench recovery at the ROS callback and Modbus client boundaries."""
import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
from sensor_msgs.msg import CameraInfo, Image

from bearing_workcell.camera import Camera
from bearing_workcell import check
from bearing_workcell.conveyor import GazeboBelt, State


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
