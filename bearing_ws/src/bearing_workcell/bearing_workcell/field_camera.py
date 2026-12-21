"""Single-owner D435i colour capture. No ROS or RealSense imports until requested."""
from array import array
from dataclasses import dataclass
from math import isfinite
from socket import AF_UNIX, socket
from threading import Condition, Event, Thread
from time import monotonic, time_ns
from types import SimpleNamespace

import numpy as np


FRAME_ID = 'camera_d435i_optical_frame'
RAW_TOPIC = '/camera/color/image_raw'
INFO_TOPIC = '/camera/color/camera_info'


class CameraFault(TimeoutError):
    """No usable measurement. Discard coordinates, including in-flight results."""
    fail_code = 'COM_TIMEOUT'


@dataclass(frozen=True, eq=False)
class FieldFrame:
    rgb: np.ndarray
    stamp_ns: int
    number: int
    serial: str
    k: tuple
    d: tuple
    _session: object
    _received: float

    def bgr_info(self):
        """OpenCV image and CameraInfo fields for calibration and evidence, without ROS."""
        sec, ns = divmod(self.stamp_ns, 10**9)
        stamp = SimpleNamespace(sec=sec, nanosec=ns)
        header = SimpleNamespace(stamp=stamp, frame_id=FRAME_ID)
        h, w, _ = self.rgb.shape
        info = SimpleNamespace(height=h, width=w, header=header,
                               distortion_model='plumb_bob', k=self.k, d=self.d)
        return self.rgb[:, :, ::-1].copy(), info

    def ros_pair(self):
        """Build ROS-TOP-01/03 from the same exposure. Keep the original RGB order."""
        from sensor_msgs.msg import CameraInfo, Image
        h, w, _ = self.rgb.shape
        data = array('B')
        data.frombytes(memoryview(self.rgb).cast('B'))
        image = Image(height=h, width=w, encoding='rgb8', step=w*3, data=data)
        image.header.frame_id = FRAME_ID
        image.header.stamp.sec, image.header.stamp.nanosec = divmod(self.stamp_ns, 10**9)
        fx, _, cx, _, fy, cy, *_ = self.k
        info = CameraInfo(header=image.header, height=h, width=w,
                          distortion_model='plumb_bob', d=list(self.d), k=list(self.k),
                          r=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
                          p=[fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.])
        return image, info


def _intrinsics(rs, profile, width, height, fps):
    intr = profile.as_video_stream_profile().get_intrinsics()
    if ((intr.width, intr.height, profile.format(), profile.fps())
            != (width, height, rs.format.rgb8, fps)):
        raise CameraFault('Unexpected RGB profile')
    fx, fy, cx, cy = map(float, (intr.fx, intr.fy, intr.ppx, intr.ppy))
    k = (fx, 0., cx, 0., fy, cy, 0., 0., 1.)
    d = tuple(map(float, intr.coeffs))
    if (len(d) != 5 or not all(map(isfinite, k+d)) or min(fx, fy) <= 0
            or not (0 <= cx < width and 0 <= cy < height)):
        raise CameraFault('Invalid RGB intrinsics')
    # Never relabel inverse/modified distortion as OpenCV forward Brown.
    if intr.model != rs.distortion.brown_conrady and (
            any(d) or intr.model not in (rs.distortion.none, rs.distortion.inverse_brown_conrady,
                                          rs.distortion.modified_brown_conrady)):
        raise CameraFault('Unsupported RGB distortion. Check the calibrated profile')
    return k, d


class D435i:
    """One stream for inspection and seating. Each request waits for a later exposure.

    A stop or device fault latches until the owner closes this instance and explicitly
    starts a new one. A new session cannot make old measurements valid again.
    """

    @classmethod
    def from_team_config(cls, serial=None, *, sdk=None):
        from .settings import BENCH, VISION, resolution, timeout
        if (VISION['camera_model'], VISION['image_encoding']) != ('realsense_d435i', 'rgb8'):
            raise ValueError('Expected the D435i RGB8 profile')
        return cls(*resolution(False), BENCH['camera_rate_hz'], timeout('camera_frame'),
                   serial=serial, sdk=sdk, startup_timeout_s=BENCH['camera_startup_timeout_s'])

    def __init__(self, width, height, fps, timeout_s, *, serial=None, sdk=None,
                 startup_timeout_s=None):
        if startup_timeout_s is None:
            startup_timeout_s = timeout_s
        if (any(type(i) is not int or i <= 0 for i in (width, height, fps))
                or not isfinite(timeout_s) or timeout_s <= 0):
            raise ValueError('Expected a positive profile and camera timeout')
        if (type(startup_timeout_s) not in (int, float) or not isfinite(startup_timeout_s)
                or startup_timeout_s <= 0):
            raise ValueError('Expected a positive camera startup timeout')
        self.startup_timeout = startup_timeout_s
        self.width, self.height, self.fps = width, height, fps
        self.timeout = timeout_s
        self.serial = serial
        self.sdk = sdk
        self._session = object()
        self._stop = Event()
        self._changed = Condition()
        self._thread = None
        self._latest = None
        self._reason = None

    def _start(self, rs):
        context = rs.context()
        ids = [dev.get_info(rs.camera_info.serial_number) for dev in context.query_devices()
               if 'd435i' in dev.get_info(rs.camera_info.name).lower().split()]
        if self.serial is None and len(ids) == 1:
            self.serial = ids[0]
        if not self.serial or ids.count(self.serial) != 1:
            raise CameraFault('Expected one matching D435i. Check connection and serial')
        pipeline = rs.pipeline(context)
        cfg = rs.config()
        cfg.enable_device(self.serial)
        cfg.enable_stream(rs.stream.color, self.width, self.height, rs.format.rgb8, self.fps)
        profile = pipeline.start(cfg)
        try:
            if profile.get_device().get_info(rs.camera_info.serial_number) != self.serial:
                raise CameraFault('D435i serial changed')
            color = profile.get_stream(rs.stream.color)
            k, d = _intrinsics(rs, color, self.width, self.height, self.fps)
            return pipeline, k, d
        except BaseException:
            pipeline.stop()
            raise

    def __enter__(self):
        with self._changed:
            if self._thread is not None or self._stop.is_set():
                raise CameraFault('Use a new D435i session')
            # Include USB enumeration and SDK startup in a separate, bounded wait.
            end = monotonic() + self.startup_timeout
            boundary = time_ns()
            self._thread = Thread(target=self._acquire, daemon=True, name='d435i-rgb')
            self._thread.start()
        try:
            self._wait_frame(boundary, end)
        except BaseException:
            self.close()
            raise
        return self

    def __exit__(self, *_):
        self.close()

    def stop(self, reason='Stopped'):
        """Invalidate the current session immediately, also while a caller is waiting."""
        with self._changed:
            if not self._stop.is_set():
                self._reason = str(reason)
                self._latest = None
                self._stop.set()
                self._changed.notify_all()

    def close(self):
        self.stop('Closed')
        if self._thread is not None:
            self._thread.join(self.timeout)
            if self._thread.is_alive():
                raise CameraFault('D435i driver has not released its handle')

    def _acquire(self):
        try:
            # Ubuntu abstract socket. No stale lock file or second USB opener.
            with socket(AF_UNIX) as owner:
                owner.bind('\0bearing_workcell.d435i')
                rs = self.sdk
                if rs is None:
                    import pyrealsense2 as rs
                if self._stop.is_set():
                    return
                pipeline, k, d = self._start(rs)
                try:
                    self._pump(rs, pipeline, k, d)
                except Exception as exc:
                    # Driver shutdown may block. Cancel access to the last measurement first.
                    self.stop(f'D435i unavailable: {exc}')
                finally:
                    pipeline.stop()
        except Exception as exc:
            self.stop(f'D435i unavailable: {exc}')

    def _pump(self, rs, pipeline, k, d):
        last = monotonic()
        while not self._stop.is_set():
            frames = pipeline.poll_for_frames()
            now = monotonic()
            # Until the first valid frame, __enter__ owns the startup deadline.
            if self._latest is not None and now - last >= self.timeout:
                raise CameraFault('No fresh synchronized RGB frame')
            if not frames:
                self._stop.wait(1 / (self.fps * 8))
                continue
            color = frames.get_color_frame()
            if not color:
                raise CameraFault('Missing RGB frame')
            # A hardware-clock value is not an epoch stamp. Wait for global time
            # at initial startup, never silently switch clocks mid-stream.
            if color.get_frame_timestamp_domain() not in (rs.timestamp_domain.global_time,
                                                          rs.timestamp_domain.system_time):
                if self._latest is not None:
                    raise CameraFault('RGB clock synchronization lost')
                continue
            stamp = round(color.get_timestamp() * 1_000_000)
            number = color.get_frame_number()
            previous = self._latest
            if previous is not None and (number <= previous.number or stamp <= previous.stamp_ns):
                raise CameraFault('Repeated or regressed RGB counter or timestamp')
            age = (time_ns() - stamp) / 1e9
            if not 0 <= age < self.timeout:
                raise CameraFault(f'Stale or future RGB timestamp (frame={number}, '
                                  f'domain={color.get_frame_timestamp_domain()}, age_ms={age*1000:.3f})')
            pixels = np.asanyarray(color.get_data())
            if pixels.dtype != np.uint8 or pixels.shape != (self.height, self.width, 3):
                raise CameraFault('Invalid RGB buffer')
            rgb = pixels.copy(order='C')  # The SDK owns the original memory.
            rgb.setflags(write=False)
            frame = FieldFrame(rgb, stamp, number, self.serial, k, d, self._session, now)
            with self._changed:
                if self._stop.is_set():
                    return
                self._latest = frame
                last = now
                self._changed.notify_all()

    def streaming(self):
        """Use the newest exposure for the motion interlock, not the old pick photo."""
        with self._changed:
            if self._latest is None or self._thread is None or not self._thread.is_alive():
                return False
            try:
                self.check(self._latest)
                return True
            except CameraFault:
                return False

    def check(self, frame):
        """Recheck just before accepting an inference or publishing a measurement."""
        with self._changed:
            if self._stop.is_set():
                raise CameraFault(self._reason)
            if (frame._session is not self._session or monotonic()-frame._received >= self.timeout
                    or not 0 <= (time_ns()-frame.stamp_ns)/1e9 < self.timeout):
                raise CameraFault('Inactive or expired RGB measurement')

    def capture(self, deadline=None, *, fresh=True, after_ns=0):
        """Monotonic absolute deadline. Use fresh=False only for continuous ROS output."""
        start = monotonic()
        boundary = max(time_ns(), after_ns) if fresh else after_ns
        end = start + self.timeout
        if deadline is not None:
            if not isfinite(deadline):
                raise ValueError('Expected finite camera deadline')
            end = min(deadline, end)
        return self._wait_frame(boundary, end)

    def _wait_frame(self, boundary, end):
        with self._changed:
            while True:
                if self._thread is None or self._stop.is_set():
                    raise CameraFault(self._reason or 'Camera is not open')
                remaining = end - monotonic()
                if remaining <= 0:
                    raise CameraFault('No fresh RGB exposure within request budget')
                if self._latest is not None and self._latest.stamp_ns > boundary:
                    self.check(self._latest)
                    return self._latest
                self._changed.wait(remaining)

    def read(self, fresh=True):
        frame = self.capture(fresh=fresh)
        data = frame.bgr_info()
        self.check(frame)
        return data


def publish_raw(node, camera, *, frames=0):
    """Local ROS camera-only diagnostic. Both messages refer to one RGB capture."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Bool
    from .settings import local_only

    local_only()
    if node.count_publishers(RAW_TOPIC) or node.count_publishers(INFO_TOPIC):
        raise CameraFault('Camera topics already have a publisher')
    images = node.create_publisher(Image, RAW_TOPIC, qos_profile_sensor_data)
    infos = node.create_publisher(CameraInfo, INFO_TOPIC, qos_profile_sensor_data)
    stop_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(Bool, '/cell/emergency_stop',
                             lambda m: camera.stop('Emergency stop') if m.data else None, stop_qos)
    stamp = count = 0
    while rclpy.ok() and (not frames or count < frames):
        rclpy.spin_once(node, timeout_sec=0.)
        frame = camera.capture(fresh=False, after_ns=stamp)
        image, info = frame.ros_pair()
        rclpy.spin_once(node, timeout_sec=0.)
        camera.check(frame)
        if node.count_publishers(RAW_TOPIC) > 1 or node.count_publishers(INFO_TOPIC) > 1:
            raise CameraFault('Competing camera publisher')
        infos.publish(info)
        images.publish(image)
        stamp = frame.stamp_ns
        count += 1
    return count


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description='Local D435i RGB only. No actuator or simulation.')
    parser.add_argument('--serial', required=True, help='Physical D435i serial number')
    parser.add_argument('--frames', type=int, default=0, help='Stop after this many frames (0: continuous)')
    args = parser.parse_args(argv)
    if not args.serial.strip() or args.frames < 0:
        parser.error('Provide a D435i serial and a non-negative frame count')
    import rclpy
    from .settings import local_only

    local_only()
    rclpy.init(args=[])
    node = rclpy.create_node('part_a_d435i')
    try:
        with D435i.from_team_config(serial=args.serial) as camera:
            print(f'Published {publish_raw(node, camera, frames=args.frames)} RGB pairs', flush=True)
    except CameraFault as exc:
        raise SystemExit(f'{exc.fail_code} {exc}') from exc
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
