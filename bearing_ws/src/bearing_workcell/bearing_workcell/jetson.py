"""Run on Jetson. Only accepts the simulated USB stream, never opens a camera or robot."""
import argparse
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeout
from dataclasses import asdict
import hashlib
import os
from pathlib import Path
from threading import BoundedSemaphore, Lock
from time import monotonic, sleep, time, time_ns

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool
from bearing_interfaces.srv import InspectPart

from .camera import BELT_TOPIC, TOPIC, Camera, require_belt_profile
from .evidence import Evidence, InspectionTrace, metadata
from .hil import require_simulation, spinning, usb_environment
from .inspection import (INSPECT_TARGET_MS, Inspection, SimulationModel, confirm_weak_surface, estimate,
                         inspect, optical_retry, recapture_block)
from .settings import timeout


def check_source(node, *, belt=False):
    base = BELT_TOPIC if belt else TOPIC
    for topic in (base + '/image_raw/compressed', base + '/camera_info'):
        endpoints = node.get_publishers_info_by_topic(topic)
        if (len(endpoints) != 1 or endpoints[0].node_name != 'part_a_usb_camera'
                or (belt and endpoints[0].node_namespace != '/')):
            raise RuntimeError('Expected exactly one Part A simulation publisher on USB')


def prepare_model(path, warmup_roi, warmup_sha256):
    classifier = SimulationModel(path)
    if warmup_roi is not None:
        data = warmup_roi.read_bytes()
        if hashlib.sha256(data).hexdigest() != warmup_sha256 or not data.startswith(b'\x89PNG\r\n\x1a\n'):
            raise ValueError('Warm-up ROI checksum or PNG format mismatch')
        roi = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if roi is None or roi.shape[0] != roi.shape[1]:
            raise ValueError('Expected a square simulated inspection ROI')
        classifier.classify(roi)
        if not classifier.scores:
            raise ValueError('Warm-up ROI did not exercise the detection path')
        classifier.scores = []
    return classifier


class InspectionWorker:
    """Pin model startup and all triggered work to one thread, with no waiting queue."""
    def __init__(self, pool, model_path, warmup_roi=None, warmup_sha256=None):
        self.pool = pool
        self.classifier = pool.submit(prepare_model, model_path, warmup_roi, warmup_sha256).result()
        self.lock = Lock()
        self.active = None

    def capture(self, camera, start):
        details = {}
        pair = None
        try:
            deadline = monotonic() + timeout('camera_frame')
            pair = camera.pair(fresh=True)
            bgr, info = camera.decode(pair, deadline)
            decoded = monotonic()
            details['frame_wait_ms'] = round((decoded - start) * 1000, 2)
            result = inspect(bgr, info, self.classifier, details)
            details['inference_and_geometry_ms'] = result.step_ms
            limit = start + min((INSPECT_TARGET_MS - 1)/1000, timeout('inspect_service'))
            began = monotonic()
            if result.fail_code == 'VIS_GLARE_FAIL' and camera.native_png:
                if optical_retry(details):
                    return self.recapture(camera, limit, result, pair, details, bgr, since=decoded)
                if began < limit and confirm_weak_surface(details, self.classifier):
                    details['confirm_ms'] = round((monotonic() - began)*1000, 2)
                    return self.recapture(camera, limit, result, pair, details, bgr)
        except Exception as exc:
            details['error'] = str(exc)
            result = Inspection(fail_code='COM_TIMEOUT')
        return result, pair, details

    def recapture(self, camera, limit, result, pair, details, original_image, *, since=None):
        """A held part stays blocked unless a distinct fresh exposure also agrees."""
        original = metadata(pair[1])
        began = monotonic()
        # Reserve the measured cost of the first inspection before waiting on USB.
        frame_deadline = limit - details['inference_and_geometry_ms']/1000
        if began >= frame_deadline:
            details['recapture'] = 'insufficient_budget'
            return result, pair, details
        try:
            # During optical analysis the conveyor remains stopped. A new pair
            # may already have arrived. Keep the weak-score retry sequential.
            options = {} if since is None else {'since': since}
            new_pair = camera.pair(fresh=True, deadline=frame_deadline, **options)
            image, info = camera.decode(new_pair, frame_deadline)
            wait = round((monotonic() - began)*1000, 2)
            current = metadata(info)
            newer = current.pop('stamp_ns') > original.pop('stamp_ns')
            if not newer or current != original:
                details['recapture'] = 'camera_mismatch'
                return result, pair, details
            fresh = dict(frame_wait_ms=wait)
            candidate = inspect(image, info, self.classifier, fresh)
            fresh['inference_and_geometry_ms'] = candidate.step_ms
        except (TimeoutError, ValueError) as exc:
            details.update(recapture='unavailable', recapture_error=str(exc))
            return result, pair, details
        block = recapture_block(details, fresh, candidate, original_image, info, image)
        if monotonic() >= limit:
            block = 'budget_expired'
        if block is None:
            details.update(result=asdict(result))
            fresh.update(recapture='confirmed', alternate=details, _alternate_pair=pair)
            return candidate, new_pair, fresh
        fresh.update(result=asdict(candidate))
        details.update(recapture='unconfirmed', recapture_block=block,
                       alternate=fresh, _alternate_pair=new_pair)
        return result, pair, details

    def run(self, camera, start):
        deadline = start + timeout('inspect_service')
        with self.lock:
            if (self.active is not None and not self.active.done()) or monotonic() >= deadline:
                raise TimeoutError('COM_TIMEOUT: inspection busy or expired')
            job = self.active = self.pool.submit(self.capture, camera, start)
        try:
            answer = job.result(timeout=max(0., deadline-monotonic()))
        except FutureTimeout as exc:
            # Running GPU work cannot be interrupted. Its result belongs only to this request.
            raise TimeoutError('COM_TIMEOUT: inspection deadline exceeded') from exc
        if monotonic() > deadline:
            raise TimeoutError('COM_TIMEOUT: inspection deadline exceeded')
        return answer


class DebugImages:
    """One image per captured inspection, with a bounded queue independent of inference."""
    def __init__(self, node):
        from .debug_image import make_debug_image
        self.render = make_debug_image
        self.log = node.get_logger()
        self.publisher = node.create_publisher(
            CompressedImage, '/workcell/vision/debug_image',
            QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE,
                       reliability=ReliabilityPolicy.BEST_EFFORT))
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='part_a_debug')
        self.slots = BoundedSemaphore(2)

    def submit(self, pair, trace):
        if not self.slots.acquire(blocking=False):
            self.log.warning('Skipped debug image: renderer busy')
            return
        try:
            record = trace if isinstance(trace, InspectionTrace) else trace.copy()
            self.pool.submit(self.publish, pair, record)
        except RuntimeError as exc:
            self.slots.release()
            self.log.warning(f'Skipped debug image: {exc}')

    def publish(self, pair, trace):
        try:
            if isinstance(trace, InspectionTrace):
                trace = trace.snapshot()
            self.publisher.publish(self.render(pair, trace))
        except Exception as exc:
            self.log.warning(f'Skipped debug image: {exc}')
        finally:
            self.slots.release()

    def close(self):
        self.pool.shutdown(wait=True)


def register_inspection(node, camera, worker, writer, checksum, *, debug=None, source_check=None):
    """Invalidate any in-flight inference that overlaps an observed master stop."""
    def validate_source(provider):
        if source_check is None:
            check_source(provider, belt=getattr(camera, 'belt', False) is True)
        else:
            source_check(provider)

    lock = Lock()
    stopped = False
    stop_epoch = 0

    def on_stop(message):
        nonlocal stopped, stop_epoch
        with lock:
            stopped = message.data
            if stopped:
                # CLEAR_ESTOP permits new requests only, even after a short pulse.
                stop_epoch += 1

    def on_request(request, response):
        with lock:
            start = monotonic()
            blocked, epoch = stopped, stop_epoch
        pair = None
        trace = InspectionTrace(received_ns=time_ns(), mode='sim', model_sha256=checksum, trigger=request.trigger)
        result = Inspection()
        if request.trigger and not blocked:
            try:
                validate_source(node)
                result, pair, details = worker.run(camera, start)
                trace.update(details)
            except Exception as exc:
                trace['error'] = str(exc) or type(exc).__name__
                result = Inspection(fail_code='COM_TIMEOUT')
        if 'marker_focus' in trace:
            trace['focus_version'] = 1
        roi = trace.pop('roi', None)
        # A failed observer must not suppress the others or the final stop check.
        def observe_once(action):
            try:
                action()
            except Exception as exc:
                trace.setdefault('diagnostic_error', str(exc) or type(exc).__name__)

        if 'error' in trace:
            observe_once(lambda: node.get_logger().error(f"Inspection unavailable: {trace['error']}"))
        if debug and pair is not None:
            observe_once(lambda: debug.submit(pair, trace))
        if writer:
            observe_once(lambda: writer.submit(trace, pair, roi))
        observe_once(lambda: node.get_logger().info(f"Simulated inspection request {trace['received_ns']} processed"))

        # No callbacks, logging or GPU work between this decision and return.
        with lock:
            elapsed = monotonic()-start
            if request.trigger and (blocked or epoch != stop_epoch):
                trace['error'] = 'ESTOP active at request' if blocked else 'ESTOP during inspection'
                trace['discarded'] = True
                result = Inspection(fail_code='COM_TIMEOUT')
            elif request.trigger and elapsed > timeout('inspect_service'):
                trace.setdefault('error', 'COM_TIMEOUT: inspection deadline exceeded')
                trace['discarded'] = True
                result = Inspection(fail_code='COM_TIMEOUT')
            elif pair is not None and result.fail_code == 'COM_TIMEOUT':
                # A failed classifier can leave a valid-looking geometric pick in the trace.
                trace['discarded'] = True
            result.step_ms = round(elapsed*1000)
            for key, value in asdict(result).items():
                setattr(response, key, value)
            # Store the same field values handed to the ROS service.
            trace['result'] = {k: getattr(response, k) for k in response.get_fields_and_field_types()}
            trace.ready.set()
            return response

    node.create_subscription(Bool, '/cell/emergency_stop', on_stop,
                             QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_service(InspectPart, '/cell/inspect', on_request,
                        callback_group=ReentrantCallbackGroup())
    return on_request, on_stop


def serve(node, camera, worker, writer, checksum, *, debug_image=False):
    debug = DebugImages(node) if debug_image else None
    register_inspection(node, camera, worker, writer, checksum, debug=debug)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        node.get_logger().info('SIM ONLY /cell/inspect ready. No physical actuator is connected.')
        executor.spin()
    finally:
        executor.shutdown()
        if debug:
            debug.close()


def observe(node, camera, frames, wall_stamps, offset_ms):
    with spinning(node):
        limit = monotonic() + timeout('pick_place_action')
        while not camera.received and monotonic() < limit:
            sleep(0.05)
        check_source(node, belt=camera.belt)
        times, stamps, latencies = [], [], []
        for _ in range(frames):
            image, info = camera.read(fresh=True)
            now = time()
            stamp = info.header.stamp.sec + info.header.stamp.nanosec/1e9
            if stamps and stamp <= stamps[-1]:
                raise RuntimeError('Camera timestamps must increase')
            stamps.append(stamp)
            times.append(monotonic())
            if wall_stamps:
                latencies.append((now-stamp)*1000 - offset_ms)
        observation, _ = estimate(image, info)
        print(f'Jetson: {frames} synchronized {image.shape} pairs, '
              f'{(frames-1)/(times[-1]-times[0]):.2f} Hz, {observation}', flush=True)
        if latencies:
            print('Replay only, wall-clock arrival ms, min/median/p95/max',
                  np.round(np.percentile(latencies, [0, 50, 95, 100]), 2), flush=True)


def main(argv=None, *, camera_factory=Camera):
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=int, default=30)
    parser.add_argument('--replay-wall-time', action='store_true')
    parser.add_argument("--device-offset-ms", type=float, default=0.)
    parser.add_argument('--native', action='store_true', help='Require native-resolution, lossless Gazebo input')
    parser.add_argument('--belt', action='store_true', help='Use only the USB D435i belt camera (implies --native)')
    parser.add_argument('--record', action='store_true')
    parser.add_argument('--serve-sim', action='store_true')
    parser.add_argument('--debug-image', action='store_true', help='Publish ROS-TOP-04 for captured inspections')
    parser.add_argument('--warmup-roi', type=Path, help='Use one archived simulated ROI at model startup')
    parser.add_argument('--warmup-sha256', help='Expected SHA-256 of the archived PNG bytes')
    args = parser.parse_args(argv)
    if args.belt:
        require_belt_profile()
    options = dict(compressed=True, native_png=args.native or args.belt)
    if args.belt:
        options['belt'] = True
    if args.debug_image and not args.serve_sim:
        parser.error('--debug-image needs --serve-sim')
    if bool(args.warmup_roi) != bool(args.warmup_sha256) or (args.warmup_roi and not args.serve_sim):
        parser.error('Use --warmup-roi and --warmup-sha256 together with --serve-sim')
    if args.frames < 2:
        parser.error('At least two distinct frames are required')
    if args.serve_sim:
        require_simulation()
    os.environ.update(usb_environment('jetson'))
    if args.serve_sim:
        folder = Path.home()/'part-a-20261212/models'
        path = folder/'sim-mark-v1.pt'
        manifest = dict(row.split()[::-1] for row in (folder/'SHA256SUMS').read_text().splitlines())
        if hashlib.sha256(path.read_bytes()).hexdigest() != manifest[path.name]:
            raise ValueError('Synthetic checkpoint checksum mismatch')
    rclpy.init()
    node = rclpy.create_node('jetson_sim_vision')
    try:
        if args.serve_sim:
            writer = Evidence(folder.parent, node.get_logger().error) if args.record else None
            try:
                if writer:
                    print('Evidence:', writer.root, flush=True)
                with ThreadPoolExecutor(max_workers=1, thread_name_prefix='part_a_vision') as pool:
                    worker = InspectionWorker(pool, path, args.warmup_roi, args.warmup_sha256)
                    # The relay uses these subscriptions as its start gate. Do not
                    # fill the sensor queues while the model is still warming up.
                    camera = camera_factory(node, **options)
                    serve(node, camera, worker, writer, manifest[path.name], debug_image=args.debug_image)
            finally:
                if writer:
                    writer.close()
        else:
            camera = camera_factory(node, **options)
            observe(node, camera, args.frames, args.replay_wall_time, args.device_offset_ms)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
