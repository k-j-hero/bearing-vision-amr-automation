"""D435i tests with a synthetic SDK only. Importable without ROS or a USB device."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from threading import Event
from time import monotonic, time_ns
from types import SimpleNamespace as NS

import numpy as np
import pytest

from bearing_workcell.field_camera import CameraFault, D435i, FRAME_ID


class FakeSDK:
    camera_info = NS(name='name', serial_number='serial_number')
    stream = NS(color='color')
    format = NS(rgb8='rgb8')
    timestamp_domain = NS(global_time='epoch', system_time='system')
    distortion = NS(brown_conrady='brown', inverse_brown_conrady='inverse',
                    modified_brown_conrady='modified', none='none')

    def __init__(self):
        self.name, self.serial_number = 'Intel RealSense D435I', 'camera-1'
        self.devices = [self]
        self.intr = NS(width=4, height=2, fx=4., fy=4., ppx=2., ppy=1.,
                       coeffs=[.05, 0., .001, .002, 0.], model='brown')
        self.pixels = np.zeros((2, 4, 3), np.uint8)
        self.pixels[0, 0] = (9, 7, 3)
        self.starts = self.stops = self.number = 0
        self.frozen = self.gone = self.no_color = False
        self.read_attempt = Event()
        self.domain = 'epoch'
        self.delay_ms = 0
        self.step = 1
        self.next_time = 0

    def context(self):
        return NS(query_devices=lambda: self.devices)

    def config(self):
        return self

    def pipeline(self, context):
        return self

    def enable_device(self, serial):
        self.selected = serial

    def enable_stream(self, *args):
        self.profile = args

    def start(self, config):
        assert config is self
        self.starts += 1
        profile = NS(format=lambda: self.format.rgb8, fps=lambda: 15,
                     as_video_stream_profile=lambda: NS(get_intrinsics=lambda: self.intr))
        return NS(get_device=lambda: self, get_stream=lambda color: profile)

    def stop(self):
        self.stops += 1

    def get_info(self, key):
        return getattr(self, key)

    def poll_for_frames(self):
        self.read_attempt.set()
        if self.gone:
            raise RuntimeError('Device disconnected')
        if self.frozen or monotonic() < self.next_time:
            return None
        self.next_time = monotonic() + .010
        self.number += self.step
        stamp = time_ns() / 1_000_000 - self.delay_ms
        color = NS(get_data=lambda: self.pixels, get_timestamp=lambda: stamp,
                   get_frame_number=lambda: self.number,
                   get_frame_timestamp_domain=lambda: self.domain)
        return NS(get_color_frame=lambda: None if self.no_color else color)


def camera(sdk, *, serial=None, timeout=.35):
    return D435i(4, 2, 15, timeout, serial=serial, sdk=sdk)


def test_cold_start_does_not_extend_live_frame_timeout():
    sdk = FakeSDK()
    reader = D435i(4, 2, 15, .1, sdk=sdk, startup_timeout_s=1.)
    sdk.next_time = monotonic() + .2
    with reader:
        assert reader.streaming()
        sdk.frozen = True
        with pytest.raises(CameraFault):
            reader.capture()
        assert reader.timeout == .1
    assert sdk.starts == sdk.stops == 1


def test_cold_start_is_bounded_even_without_a_first_frame():
    sdk = FakeSDK()
    sdk.frozen = True
    with pytest.raises(CameraFault, match='request budget'):
        with D435i(4, 2, 15, .5, sdk=sdk, startup_timeout_s=.1):
            pytest.fail('no exposure')
    assert sdk.starts == sdk.stops == 1


@pytest.mark.parametrize('age_ms', [-500, 500])
def test_cold_start_does_not_relax_rgb_age_check(age_ms):
    sdk = FakeSDK()
    sdk.delay_ms = age_ms
    with pytest.raises(CameraFault, match=r'frame=1, domain=epoch, age_ms=') as error:
        with D435i(4, 2, 15, .1, sdk=sdk, startup_timeout_s=1.):
            pytest.fail('invalid timestamp')
    assert ('age_ms=-' in str(error.value)) == (age_ms < 0)
    assert sdk.starts == sdk.stops == 1


def test_readiness_single_owner_rgb8_copy_and_distortion():
    sdk = FakeSDK()
    with camera(sdk) as reader:
        assert sdk.profile == ('color', 4, 2, 'rgb8', 15)
        assert sdk.selected == reader.serial == 'camera-1'
        other = FakeSDK()
        with pytest.raises(CameraFault):
            with camera(other):
                pytest.fail('second camera handle opened')
        assert other.starts == 0
        first = reader.capture()
        later = reader.capture()
        assert later.number > first.number and later.stamp_ns > first.stamp_ns
        reader.check(first)
        sdk.pixels[:] = 0
        assert not first.rgb.flags.writeable and first.rgb[0, 0].tolist() == [9, 7, 3]
        bgr, info = first.bgr_info()
        assert bgr[0, 0].tolist() == [3, 7, 9] and bgr.flags.c_contiguous
        assert info.k == (4., 0., 2., 0., 4., 1., 0., 0., 1.)
        assert info.d == tuple(sdk.intr.coeffs)
        assert info.header.frame_id == FRAME_ID
        assert info.header.stamp.sec*10**9 + info.header.stamp.nanosec == first.stamp_ns
        assert reader.read()[0].shape == (2, 4, 3)
    assert sdk.starts == sdk.stops == 1


@pytest.mark.parametrize('problem', ['unplugged', 'wrong_model', 'wrong_serial', 'ambiguous',
                                     'size', 'focal', 'distortion', 'invalid_d', 'pixel_type',
                                     'shape', 'missing_rgb', 'old', 'future', 'clock'])
def test_fault_during_connection_does_not_open_or_leave_usb_running(problem):
    sdk = FakeSDK()
    if problem == 'unplugged':
        sdk.devices = []
    elif problem == 'wrong_model':
        sdk.name = 'Intel RealSense D435'
    elif problem == 'wrong_serial':
        sdk.serial_number = 'alternate'
    elif problem == 'ambiguous':
        sdk.devices.append(sdk)
    elif problem == 'size':
        sdk.intr.width = 640
    elif problem == 'focal':
        sdk.intr.fx = 0.
    elif problem == 'distortion':
        sdk.intr.model = 'inverse'
    elif problem == 'invalid_d':
        sdk.intr.coeffs[0] = np.nan
    elif problem == 'pixel_type':
        sdk.pixels = sdk.pixels.astype(np.uint16)
    elif problem == 'shape':
        sdk.pixels = sdk.pixels[:, :, 0]
    elif problem == 'missing_rgb':
        sdk.no_color = True
    elif problem == 'old':
        sdk.delay_ms = 4000
    elif problem == 'future':
        sdk.delay_ms = -4000
    elif problem == 'clock':
        sdk.domain = 'hardware'
    with pytest.raises(CameraFault) as error:
        with camera(sdk, serial='camera-1', timeout=.08):
            pytest.fail('unusable source')
    assert error.value.fail_code == 'COM_TIMEOUT'
    assert sdk.starts == sdk.stops


@pytest.mark.parametrize('failure', ['unplug', 'silence', 'counter', 'clock', 'repeat'])
def test_loss_disallows_prior_result_and_recovery_requires_new_session(failure):
    sdk = FakeSDK()
    with camera(sdk, timeout=.15) as reader:
        old = reader.capture()
        if failure == 'unplug':
            sdk.gone = True
        elif failure == 'silence':
            sdk.frozen = True
        elif failure == 'counter':
            sdk.step = 0
        elif failure == 'clock':
            sdk.domain = 'hardware'
        else:
            sdk.delay_ms = 80
        with pytest.raises(CameraFault):
            reader.capture()
        with pytest.raises(CameraFault):
            reader.check(old)
        with pytest.raises(CameraFault):
            reader.capture(fresh=False)
    assert sdk.stops == 1
    with pytest.raises(CameraFault):
        reader.__enter__()
    with camera(FakeSDK()) as reopened:
        with pytest.raises(CameraFault):
            reopened.check(old)
        reopened.check(reopened.capture())


def test_stop_invalidates_result_and_wakes_pending_capture():
    sdk = FakeSDK()
    with camera(sdk, timeout=2.) as reader, ThreadPoolExecutor(max_workers=1) as pool:
        previous = reader.capture()
        sdk.frozen = True
        sdk.read_attempt.clear()
        assert sdk.read_attempt.wait(.5)
        pending = pool.submit(reader.capture)
        reader.stop('Emergency stop')
        with pytest.raises(CameraFault, match='Emergency stop'):
            pending.result(timeout=.5)
        with pytest.raises(CameraFault, match='Emergency stop'):
            reader.check(previous)
    assert sdk.stops == 1


def test_arrival_after_request_cannot_relabel_an_old_exposure():
    sdk = FakeSDK()
    sdk.delay_ms = 90
    with camera(sdk) as reader:
        requested = time_ns()
        frame = reader.capture()
        assert frame.stamp_ns > requested
        with pytest.raises(CameraFault):
            reader.capture(deadline=monotonic() - 1)
        with pytest.raises(CameraFault):
            reader.check(replace(frame, _received=monotonic()-2))
        with pytest.raises(CameraFault):
            reader.check(replace(frame, stamp_ns=time_ns()-2*10**9))


def test_ros_pair_decodes_through_existing_camera_without_usb():
    pytest.importorskip('sensor_msgs.msg')
    from bearing_workcell.camera import Camera
    from bearing_workcell.field_camera import INFO_TOPIC, RAW_TOPIC
    from bearing_workcell.settings import resolution

    class Receiver:
        callbacks = {}
        def create_subscription(self, msg_type, topic, callback, qos):
            self.callbacks[topic] = callback

    sdk = FakeSDK()
    sdk.intr.width, sdk.intr.height = resolution(False)
    sdk.intr.ppx, sdk.intr.ppy = sdk.intr.width / 2, sdk.intr.height / 2
    sdk.pixels = np.zeros((sdk.intr.height, sdk.intr.width, 3), np.uint8)
    sdk.pixels[0, 0] = (9, 7, 3)
    with D435i.from_team_config(sdk=sdk) as reader:
        assert reader.startup_timeout > reader.timeout
        frame = reader.capture()
        raw, info = frame.ros_pair()
        assert raw.header == info.header and raw.encoding == 'rgb8'
        assert raw.step == 3 * raw.width and raw.width == sdk.intr.width
        node = Receiver()
        consumer = Camera(node)
        node.callbacks[INFO_TOPIC](info)
        node.callbacks[RAW_TOPIC](raw)
        bgr, meta = consumer.read()
        assert np.array_equal(bgr, frame.bgr_info()[0])
        assert np.array_equal(meta.k, frame.k) and list(meta.d) == sdk.intr.coeffs


def test_repeated_open_does_not_cancel_real_owner():
    sdk = FakeSDK()
    with camera(sdk) as reader:
        with pytest.raises(CameraFault):
            reader.__enter__()
        reader.check(reader.capture())
    assert (sdk.starts, sdk.stops) == (1, 1)


def test_failure_invalidates_frame_before_sdk_release(monkeypatch):
    sdk = FakeSDK()
    closing, release = Event(), Event()

    def slow_release():
        closing.set()
        release.wait(.7)

    monkeypatch.setattr(sdk, 'stop', slow_release)
    with camera(sdk, timeout=1.) as reader:
        frame = reader.capture()
        sdk.gone = True
        try:
            assert closing.wait(.5)
            with pytest.raises(CameraFault, match='disconnected'):
                reader.check(frame)
        finally:
            release.set()


@pytest.mark.parametrize('scenario', ['success', 'stop', 'other_source'])
def test_local_publisher_stops_on_fault(monkeypatch, scenario):
    rclpy = pytest.importorskip('rclpy')
    from rclpy.qos import qos_profile_sensor_data
    from bearing_workcell.settings import NET
    from bearing_workcell.field_camera import INFO_TOPIC, RAW_TOPIC, publish_raw
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(NET['ros_domain_id']))
    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    published = []
    publishers = set()

    class Node:
        def count_publishers(self, topic):
            return int(topic in publishers) + int(scenario == 'other_source')

        def create_publisher(self, kind, topic, qos):
            assert qos == qos_profile_sensor_data
            publishers.add(topic)
            return NS(publish=lambda msg: published.append((topic, msg)))

        def create_subscription(self, kind, topic, callback, qos):
            assert topic == '/cell/emergency_stop'
            self.stop = callback

    def spin(node, timeout_sec):
        if scenario == 'stop' and published:
            node.stop(NS(data=True))
            node.stop(NS(data=False))

    monkeypatch.setattr(rclpy, 'spin_once', spin)
    with camera(FakeSDK()) as reader:
        if scenario == 'success':
            assert publish_raw(Node(), reader, frames=3) == 3
        else:
            with pytest.raises(CameraFault):
                publish_raw(Node(), reader, frames=3)
    pairs = dict(success=3, stop=1, other_source=0)[scenario]
    assert [t for t, msg in published] == [INFO_TOPIC, RAW_TOPIC]*pairs
    assert all(info.header == raw.header for (_, info), (_, raw) in zip(published[::2], published[1::2]))


def test_motion_monitor_requires_a_live_camera():
    stream = camera(FakeSDK())
    assert not stream.streaming()
    with stream:
        stream.capture()
        assert stream.streaming()
        stream.stop()
        assert not stream.streaming()
    assert not stream.streaming()
