"""Replay full-size RGB8 with CameraInfo on Jetson loopback; issue InspectPart at 1 Hz.

Only a private test namespace is used. Use the four native Gazebo captures for the
selected size. Measure process-to-process delivery, fresh-frame wait and GPU results.
"""
import argparse
from collections import Counter, OrderedDict
from dataclasses import asdict
from hashlib import sha256
import json
from math import tan
import multiprocessing as mp
import os
from pathlib import Path
import platform
import threading
import time
from uuid import uuid4

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from bearing_interfaces.srv import InspectPart
from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.inspection import SimulationModel, inspect, estimate
from bearing_workcell.settings import BENCH, timeout
from ros_stream_bench import compare, message, percentiles, stamp_ns


def socket_drops():
    """Kernel UDP drop counters for sockets belonging to this process only."""
    inodes = set()
    for fd in Path("/proc/self/fd").iterdir():
        try:
            link = os.readlink(fd)
        except OSError:
            continue
        if link.startswith("socket:["):
            inodes.add(link[8:-1])
    counts = {}
    for table in ("udp", "udp6"):
        for line in Path("/proc/net", table).read_text().splitlines()[1:]:
            fields = line.split()
            if fields[9] in inodes:
                counts[fields[9]] = int(fields[-1])
    return counts


def sensor_qos(reliable):
    if reliable:
        return QoSProfile(depth=qos_profile_sensor_data.depth, reliability=ReliabilityPolicy.RELIABLE)
    return qos_profile_sensor_data


def intrinsic(width, height):
    f = width/(2*tan(BENCH['camera_hfov_rad']/2))
    return CameraInfo(width=width, height=height, distortion_model='plumb_bob', d=[0.0]*5,
                      k=[f,0.,(width+1)/2,0.,f,(height+1)/2,0.,0.,1.])


class Sensor:
    def __init__(self, node, classifier, reliable):
        self.classifier = classifier
        self.changed = threading.Condition()
        self.rgb = OrderedDict()
        self.info = OrderedDict()
        self.received = []
        self.info_stamps = []
        self.samples = []
        self.latest = None
        # Default mutually exclusive callback group serializes the two sensor callbacks.
        self.work = ReentrantCallbackGroup()
        node.create_subscription(Image,'rgb',self.frame,sensor_qos(reliable))
        node.create_subscription(CameraInfo,'info',self.calibration,sensor_qos(reliable))
        node.create_service(InspectPart,'inspect',self.on_request,callback_group=self.work)
        self.gpu_lock = threading.Lock()

    def frame(self, image):
        stamp = stamp_ns(image)
        self.received.append((stamp, time.monotonic_ns(), len(image.data)))
        self.pair(stamp, image, self.rgb)

    def calibration(self, info):
        stamp = stamp_ns(info)
        self.info_stamps.append(stamp)
        self.pair(stamp, info, self.info)

    def pair(self, stamp, msg, cache):
        with self.changed:
            cache[stamp] = msg
            if stamp in self.rgb and stamp in self.info:
                rgb, info = self.rgb.pop(stamp), self.info.pop(stamp)
                if self.latest is None or stamp > self.latest[0]:
                    self.latest = stamp, rgb, info
                    self.changed.notify_all()
            while len(cache) > qos_profile_sensor_data.depth:
                cache.popitem(last=False)

    def on_request(self, req, response):
        start = time.monotonic_ns()
        response.part_type, response.verdict, response.fail_code = 'UNKNOWN','NONE','COM_TIMEOUT'
        record = {}
        try:
            with self.changed:
                ok = self.changed.wait_for(lambda: self.latest and self.latest[0] >= start,
                                           timeout('camera_frame'))
                if not ok:
                    return response
                stamp, rgb, info = self.latest
            before = time.monotonic_ns()
            arr = np.frombuffer(rgb.data,dtype=np.uint8).reshape(rgb.height,rgb.width,3)
            with self.gpu_lock:
                classified = inspect(cv2.cvtColor(arr,cv2.COLOR_RGB2BGR),info,self.classifier)
            for key,val in asdict(classified).items():
                setattr(response,key,val)
            end = time.monotonic_ns()
            record.update(fresh_stamp_ns=stamp, wait_ms=(before-start)/1e6,
                          process_ms=(end-before)/1e6, frame_to_result_ms=(end-stamp)/1e6)
        finally:
            response.step_ms = round((time.monotonic_ns()-start)/1e6)
            record.update(part=response.part_type, verdict=response.verdict, fail=response.fail_code,
                          service_ms=response.step_ms)
            self.samples.append(record)
        return response


def receive(prefix, warmup_path, reliable, ready, done, sender):
    try:
        root = Path.home()/'part-a-20261212/models'
        weight = root/'sim-mark-v1.pt'
        checksum = sha256(weight.read_bytes()).hexdigest()
        if not any(line.split()==[checksum,weight.name] for line in (root/'SHA256SUMS').read_text().splitlines()):
            raise ValueError('Invalid model checksum')
        classifier = SimulationModel(weight)
        preview = cv2.imread(str(warmup_path))
        h,w = preview.shape[:2]
        _,roi = estimate(preview,intrinsic(w,h))
        if roi is None:
            raise ValueError('Missing warmup ROI')
        classifier.classify(roi)
        rclpy.init()
        node = rclpy.create_node('sensor', namespace=prefix, enable_rosout=False)
        sensor = Sensor(node,classifier,reliable)
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        drops_before = socket_drops()
        ready.set()
        start_cpu = time.process_time()
        while not done.is_set():
            executor.spin_once(timeout_sec=.05)
        executor.shutdown()
        drops_after = socket_drops()
        udp_drops = sum(v - drops_before.get(k, 0) for k,v in drops_after.items())
        sender.send(dict(reader_socket_drops=udp_drops,frames=sensor.received, metadata=sensor.info_stamps,
                         inspections=sensor.samples, reader_cpu_s=time.process_time()-start_cpu,
                         weight_sha256=checksum))
        node.destroy_node()
        rclpy.shutdown()
    except BaseException as error:
        sender.send({'error': repr(error)})
        raise
    finally:
        sender.close()


def run(args):
    paths = sorted(args.frames.glob('*.png'))
    images = [cv2.imread(str(p)) for p in paths]
    if len(images)!=4 or any(im is None for im in images) or len({im.shape for im in images})!=1:
        raise ValueError('Exactly four matching native RGB input frames are required')
    h,w = images[0].shape[:2]
    frames = [message(cv2.cvtColor(im,cv2.COLOR_BGR2RGB),'rgb8') for im in images]
    info = intrinsic(w,h)
    info.header.frame_id = frames[0].header.frame_id
    prefix = '/part_a_raw_benchmark/run_'+uuid4().hex[:10]
    ctx = mp.get_context('spawn')
    reader, sender = ctx.Pipe(duplex=False)
    ready, done = ctx.Event(), ctx.Event()
    process = ctx.Process(target=receive,args=(prefix,paths[0],args.reliable,ready,done,sender))
    process.start()
    sender.close()
    rclpy.init()
    node = rclpy.create_node('driver', namespace=prefix, enable_rosout=False)
    pub = node.create_publisher(Image, 'rgb', sensor_qos(args.reliable))
    meta = node.create_publisher(CameraInfo,'info',sensor_qos(args.reliable))
    client = node.create_client(InspectPart,'inspect')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin,daemon=True)
    worker.start()
    try:
        wait_end = time.monotonic()+90
        while not ready.is_set():
            if not process.is_alive() or time.monotonic()>wait_end:
                raise RuntimeError('Could not initialize receiver')
            time.sleep(.1)
        deadline=time.monotonic()+10
        while not client.service_is_ready() or min(pub.get_subscription_count(),meta.get_subscription_count())<1:
            if time.monotonic()>=deadline:
                raise RuntimeError('DDS discovery failed')
            time.sleep(.05)
        sent, calls = [], []
        frame_no, request_no = 0, 0
        fps = args.fps
        origin = time.monotonic_ns()
        cpu_start = time.process_time()
        span_ns = args.seconds*10**9
        while frame_no < args.seconds*fps:
            target = origin + frame_no*10**9//fps
            time.sleep(max(0,(target-time.monotonic_ns())/1e9))
            now = time.monotonic_ns()
            tick = (now-origin)*fps//10**9
            if tick >= args.seconds*fps:
                break
            frame_no = max(frame_no,tick)
            if request_no < args.seconds and now-origin>=request_no*10**9+100_000_000:
                begin = time.monotonic_ns()
                future = client.call_async(InspectPart.Request(trigger=True))
                record = dict(start_ns=begin)
                def replied(result, slot=record):
                    response = result.result()
                    slot.update(client_ms=(time.monotonic_ns()-slot['start_ns'])/1e6,
                                outcome=response.part_type+'/'+response.verdict+'/'+response.fail_code)
                future.add_done_callback(replied)
                calls.append(record)
                request_no += 1
            frame = frames[frame_no%len(frames)]
            stamp = time.monotonic_ns()
            frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(stamp,10**9)
            info.header.stamp = frame.header.stamp
            meta.publish(info)
            pub.publish(frame)
            sent.append(stamp)
            frame_no += 1
        time.sleep(max(0,(origin+span_ns-time.monotonic_ns())/1e9))
        duration = (time.monotonic_ns()-origin)/1e9
        writer_cpu = time.process_time()-cpu_start
        time.sleep(timeout('inspect_service'))
        done.set()
        if not reader.poll(5):
            raise TimeoutError('Receiver did not send results')
        result = reader.recv()
        if 'error' in result:
            raise RuntimeError(result['error'])
        received = result.pop('frames')
        metadata = set(result.pop('metadata'))
        samples = result['inspections']
        result.update(host=platform.node(), scope='Jetson localhost CycloneDDS raw RGB8/CameraInfo plus simulation GPU InspectPart',
                      qos=('RELIABLE KEEP_LAST(5)' if args.reliable else 'sensor_data BEST_EFFORT KEEP_LAST(5)'), namespace=prefix, width=w,height=h,
                      expected_fps=fps, duration_s=duration, expected_frames=args.seconds*fps,
                      skipped_source_ticks=args.seconds*fps-len(sent),
                      complete_pairs=len(metadata & {r[0] for r in received}), info_received=len(metadata),
                      payload=compare(sent, received, len(frames[0].data), duration),
                      writer_cpu_s=writer_cpu, planned_calls=args.seconds, submitted_calls=len(calls),
                      client_request_ms=percentiles([r['client_ms'] for r in calls if 'client_ms' in r]),
                      client_outcomes=dict(Counter(r.get('outcome','NO_RESPONSE') for r in calls)),
                      service_timings={key:percentiles([x[key] for x in samples if key in x])
                                       for key in ['wait_ms','process_ms','service_ms','frame_to_result_ms']},
                      rmem_max=int(Path('/proc/sys/net/core/rmem_max').read_text()),
                      source_sha256={p.name:sha256(p.read_bytes()).hexdigest() for p in paths})
        dump(args.out, result, exclusive=True)
        print(json.dumps({k:result[k] for k in ['width','height','payload','complete_pairs','submitted_calls',
                                                 'client_outcomes','client_request_ms','service_timings']}),flush=True)
    finally:
        done.set()
        executor.shutdown()
        worker.join(2)
        node.destroy_node()
        rclpy.shutdown()
        process.join(4)
        if process.is_alive():
            process.terminate()
            process.join(4)
        reader.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frames',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--reliable',action='store_true',help='Paired reliable reader/writer diagnostic')
    parser.add_argument('--fps',type=int,choices=(15,30),default=15)
    parser.add_argument('--seconds',type=int,default=30)
    args=parser.parse_args()
    dev_path(args.out)
    if (args.out.exists() or args.seconds < 1 or os.environ.get('ROS_LOCALHOST_ONLY')!='1'
            or os.environ.get('RMW_IMPLEMENTATION')!='rmw_cyclonedds_cpp'):
        parser.error('Need unused output, positive duration and Jetson localhost environment')
    run(args)
