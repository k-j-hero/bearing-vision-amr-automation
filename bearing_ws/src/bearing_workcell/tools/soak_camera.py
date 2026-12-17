"""Bounded Jetson soak. Replay uncompressed ROS RGB8 in a separate process.
Inspections use the real Camera and GPU worker. No motor or public ROS endpoints.
"""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import ctypes
import gc
from hashlib import sha256
import json
import multiprocessing as mp
import os
import sys
from pathlib import Path
from time import monotonic, monotonic_ns, sleep
from uuid import uuid4

import cv2
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from bearing_workcell.camera import Camera
from bearing_workcell.evidence import dev_path
from bearing_workcell.hil import spinning
from bearing_workcell.jetson import InspectionWorker
from bearing_workcell.settings import BENCH, CFG, local_only, resolution, timeout
from jetson_ros_load import intrinsic, socket_drops
from ros_stream_bench import message, percentiles


def heap_stats():
    """glibc process totals. Free arena bytes remain owned by the allocator."""
    class Counters(ctypes.Structure):
        _fields_ = [(x,ctypes.c_size_t) for x in
                    'arena ordblks smblks hblks hblkhd usmblks fsmblks uordblks fordblks keepcost'.split()]
    libc = ctypes.CDLL(None)
    if not hasattr(libc,'mallinfo2'):
        return {}
    libc.mallinfo2.restype = Counters
    m = libc.mallinfo2()
    return dict(heap_used_kib=m.uordblks//1024,heap_free_kib=m.fordblks//1024,
                allocated_mmap_kib=m.hblkhd//1024)


def rss(pid):
    for line in Path(f'/proc/{pid}/status').read_text().splitlines():
        if line.startswith('VmRSS:'):
            return int(line.split()[1])
    raise RuntimeError('Missing VmRSS')


def stats():
    import torch
    stat = dict(x.split(':',1) for x in Path('/proc/self/status').read_text().splitlines())
    return dict(rss_kib=int(stat['VmRSS'].split()[0]), anon_kib=int(stat['RssAnon'].split()[0]),
                fd=len(list(Path('/proc/self/fd').iterdir())), threads=int(stat['Threads']),
                cuda_allocated=torch.cuda.memory_allocated(), cuda_reserved=torch.cuda.memory_reserved(),
                socket_drops=sum(socket_drops().values()), **heap_stats())


def profile():
    # Record identity only. A DDS profile can contain machine-specific data.
    uri = os.environ.get('CYCLONEDDS_URI', '').strip()
    return dict(dds_sha256=sha256(uri.encode()).hexdigest() if uri else None,
                rmw=os.environ.get('RMW_IMPLEMENTATION'),
                rmem_max=int(Path('/proc/sys/net/core/rmem_max').read_text()))


def publish(files, ns, ready, stop, count, only=False, ticks=None):
    frames = []
    for f in files:
        bgr = cv2.imread(str(f))
        if bgr is None or bgr.shape[:2] != resolution(False)[::-1]:
            raise ValueError('Expected raw 720p scenes')
        frames.append(message(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB),'rgb8'))
    info = intrinsic(*resolution(False))
    info.header.frame_id = frames[0].header.frame_id
    rclpy.init()
    node = rclpy.create_node('replay', namespace=ns, enable_rosout=False)
    try:
        rgb = node.create_publisher(Image,'rgb',qos_profile_sensor_data)
        meta = node.create_publisher(CameraInfo,'info',qos_profile_sensor_data)
        deadline = monotonic()+timeout('inspect_service')
        while not only and min(rgb.get_subscription_count(),meta.get_subscription_count()) < 1:
            if stop.is_set() or monotonic() >= deadline:
                raise TimeoutError('COM_TIMEOUT: discovery')
            sleep(.02)
        start, tick, fps = monotonic(), 0, BENCH['camera_rate_hz']
        ready.set()
        while not stop.wait(max(0.,start+tick/fps-monotonic())):
            tick = max(tick,int((monotonic()-start)*fps))
            if ticks is not None and tick >= ticks:
                stop.wait(timeout('inspect_service')+timeout('camera_frame'))
                break
            frame = frames[tick%len(frames)]
            frame.header.stamp.sec,frame.header.stamp.nanosec = divmod(monotonic_ns(),10**9)
            info.header.stamp = frame.header.stamp
            with count.get_lock():
                meta.publish(info)
                rgb.publish(frame)
                count.value += 1
            tick += 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def run(files, model, minutes, stage='inspect', save_dir=None, reclaim=False, *,
        warmup_roi=None, warmup_sha256=None, startup=False):
    local_only()
    if bool(warmup_roi) != bool(warmup_sha256) or ((warmup_roi or startup) and
            (stage != 'inspect' or CFG['system']['exp_tag'] != 'dev_test')):
        raise ValueError('Use a checked warmup ROI and inspection in dev_test')
    if CFG['system']['mode'] != 'sim' or len(files) != 4 or minutes < 1:
        raise ValueError('Use four simulated frames and a positive duration')
    digest = sha256(model.read_bytes()).hexdigest()
    if [digest,model.name] not in [s.split() for s in (model.parent/'SHA256SUMS').read_text().splitlines()]:
        raise ValueError('Model checksum mismatch')
    ns = '/camera_soak_'+uuid4().hex
    ctx = mp.get_context('spawn')
    ready, stop, count = ctx.Event(),ctx.Event(),ctx.Value('L',0)
    if stage == 'save':
        if save_dir is None:
            raise ValueError('Need new dev directory for storage control')
        dev_path(save_dir).mkdir()
    # A startup probe never produces a completed minute or counts as a soak.
    seconds = 6 if startup else 60
    windows = 1 if startup else minutes
    ticks = int(windows*seconds*BENCH['camera_rate_hz'])
    # The publishing-only control must have no matched readers, even after discovery.
    writer_ns = ns+'/unobserved' if stage=='publish' else ns
    child = ctx.Process(target=publish, args=(files,writer_ns,ready,stop,count,stage=='publish',ticks))
    rclpy.init()
    node = rclpy.create_node('observer', namespace=ns, enable_rosout=False,
          cli_args=['--ros-args','-r','/camera/color/image_raw:='+ns+'/rgb',
                    '-r','/camera/color/camera_info:='+ns+'/info'])
    camera = Camera(node)
    try:
        with ThreadPoolExecutor(max_workers=1) as pool, spinning(node):
            begin = monotonic()
            worker = (InspectionWorker(pool, model, warmup_roi, warmup_sha256)
                      if stage == 'inspect' else None)
            setup_ms = round((monotonic()-begin)*1000, 3)
            initial = stats()
            child.start()
            if not ready.wait(timeout('inspect_service')+timeout('pick_place_action')):
                raise TimeoutError('COM_TIMEOUT: no publisher')
            origin = monotonic()
            print(json.dumps(dict(phase='startup' if startup else 'start',model=digest,
                  setup_ms=setup_ms, warmup_sha256=warmup_sha256,
                  source=[sha256(p.read_bytes()).hexdigest() for p in files],
                  minutes=0 if startup else minutes, profile=profile(), stage=stage, planned=ticks,
                  publisher_rss_kib=rss(child.pid), **stats())),flush=True)
            for minute in range(windows):
                outcomes, durations, waits, inference = Counter(), [], [], []
                probes = []
                for k in range(seconds):
                    sleep(max(0.,origin+minute*seconds+k-monotonic()))
                    if not child.is_alive():
                        raise RuntimeError('Lost publisher')
                    probe = {}
                    start = monotonic()
                    try:
                        if stage in ('publish','receive'):
                            outcomes['sample'] += 1
                        elif stage in ('decode','save'):
                            pair = camera.pair(fresh=True)
                            bgr, _ = camera.decode(pair, start+timeout('camera_frame'))
                            if stage=='save' and not cv2.imwrite(str(save_dir/f'frame-{k%4}.png'), bgr):
                                raise OSError('Failed to write frame')
                            outcomes[stage] += 1
                            del pair,bgr
                        else:
                            result, pair, trace = worker.run(camera,start)
                            outcomes['/'.join((result.part_type,result.verdict,result.fail_code))]+=1
                            if 'frame_wait_ms' in trace:
                                waits.append(trace['frame_wait_ms'])
                                inference.append(result.step_ms)
                                if startup or (minute == k == 0):
                                    probe = dict(wait_decode_ms=waits[-1], vision_ms=inference[-1],
                                                 stamp_ns=pair[1].header.stamp.sec*10**9+
                                                 pair[1].header.stamp.nanosec,
                                                 outcome=[result.part_type, result.verdict, result.fail_code])
                            del pair,trace
                    except TimeoutError:
                        outcomes['COM_TIMEOUT'] += 1
                    durations.append((monotonic()-start)*1000)
                    if stage == 'inspect' and (startup or minute == k == 0):
                        probes.append(dict(index=k, elapsed_ms=durations[-1], **probe))
                sleep(max(0.,origin+(minute+1)*seconds-monotonic()))
                elapsed = round(monotonic()-origin,3)
                if not child.is_alive():
                    raise RuntimeError('Lost publisher')
                publisher_rss = rss(child.pid)
                if minute+1 == windows:
                    stop.set()
                    child.join(timeout('inspect_service'))
                    if child.exitcode != 0:
                        raise RuntimeError('Incomplete publisher shutdown')
                    with camera.condition:
                        if stage != 'publish':
                            camera.condition.wait_for(lambda: camera.received >= count.value,
                                                      timeout=timeout('camera_frame'))
                with count.get_lock(), camera.condition:
                    sample = dict(sent=count.value, pairs=camera.received, pending=len(camera.pending))
                if stage == 'publish' and sample['pairs']:
                    raise RuntimeError('Unexpected reader in publication control')
                print(json.dumps(dict(minute=0 if startup else minute+1, elapsed_s=elapsed,
                       probes=probes, **sample,
                       publisher_rss_kib=publisher_rss, fresh_ms=percentiles(waits) if waits else None,
                       vision_ms=percentiles(inference) if inference else None,
                       at_least_500_ms=sum(t>=500 for t in durations),
                       over_500_ms=sum(t > 500 for t in durations),
                       outcomes=outcomes, inspection_ms=percentiles(durations), **stats())),flush=True)
            if reclaim:
                # Only after the last sample, while the model and ROS node are still live.
                last = stats()
                unreachable = gc.collect()
                after_gc = stats()
                trimmed = ctypes.CDLL(None).malloc_trim(0)
                print(json.dumps(dict(initial=initial, before=last, unreachable=unreachable,
                                      after_gc=after_gc, trimmed=trimmed, after_trim=stats())),
                      file=sys.stderr, flush=True)
    finally:
        stop.set()
        if child.pid:
            child.join(timeout('inspect_service'))
            if child.is_alive():
                child.terminate()
                child.join(timeout('inspect_service'))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frames', type=Path)
    parser.add_argument('--model', type=Path, default=Path('models/sim-mark-v1.pt'))
    parser.add_argument('--minutes', type=int, default=30)
    parser.add_argument('--stage', choices=('publish','receive','decode','save','inspect'),default='inspect')
    parser.add_argument('--save-dir',type=Path)
    parser.add_argument('--reclaim', action='store_true')
    parser.add_argument('--warmup-roi', type=Path)
    parser.add_argument('--warmup-sha256')
    parser.add_argument('--startup', action='store_true',
                        help='Only six fresh requests at 1 Hz, separate from minute summaries')
    args = parser.parse_args()
    run(sorted(args.frames.glob('*.png')),args.model,args.minutes,args.stage,args.save_dir,args.reclaim,
        warmup_roi=args.warmup_roi, warmup_sha256=args.warmup_sha256, startup=args.startup)
