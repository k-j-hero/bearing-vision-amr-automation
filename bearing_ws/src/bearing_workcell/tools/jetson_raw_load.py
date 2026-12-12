"""On-board application load test using full raw frames and the actual Part A GPU model.

The replay thread represents a driver delivering decoded RGB8. ROS transport, physical
USB acquisition, driver color conversion, disk recording and robot motion are external.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
from math import tan
from pathlib import Path
from threading import Condition, Event, Thread
from time import monotonic, process_time, sleep
from types import SimpleNamespace

import cv2
import numpy as np

from bearing_workcell.inspection import SimulationModel, estimate
from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.settings import BENCH, timeout


def distribution(values):
    if len(values) == 0:
        return {}
    return dict(zip(['p50','p95','max'], np.percentile(values, [50,95,100]).round(2).tolist()))


def run(frames, intrinsic, classifier, fps, seconds, interval):
    changed = Condition()
    started = Event()
    latest = None
    published = []
    times = []
    deadline = monotonic() + 0.25 + seconds
    origin = deadline - seconds

    def stream():
        nonlocal latest
        for tick in range(fps * seconds):
            due = origin + tick / fps
            delay = due - monotonic()
            if delay > 0:
                sleep(delay)
            if monotonic() - due > 1 / fps:
                continue
            timestamp = monotonic()
            pixels = frames[tick % len(frames)].copy()
            with changed:
                latest = (tick, timestamp, pixels)
                changed.notify_all()
            published.append((tick, timestamp))
            started.set()

    before_cpu = process_time()
    thread = Thread(target=stream)
    thread.start()
    if not started.wait(timeout('camera_frame') + .5):
        raise TimeoutError('No input')
    next_request = origin
    last_processed = -1
    while monotonic() < deadline:
        if interval:
            sleep(max(0, next_request-monotonic()))
        if monotonic() >= deadline:
            break
        requested = monotonic()
        with changed:
            # The request must select a frame captured after it arrived.
            ready = changed.wait_for(lambda: latest and latest[0] > last_processed and
                                     latest[1] >= requested, min(timeout('camera_frame'),deadline-requested))
            if not ready:
                break
            last_processed, stamp, pixels = latest
        before = monotonic()
        bgr = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        result, roi = estimate(bgr, intrinsic)
        geometry_done = monotonic()
        verdict = classifier.classify(roi) if roi is not None else 'NONE'
        done = monotonic()
        times.append(dict(index=last_processed, part=result.part_type, verdict=verdict, fail=result.fail_code,
                          geometry_ms=(geometry_done-before)*1000, model_ms=(done-geometry_done)*1000,
                          frame_to_result_ms=(done-stamp)*1000, request_ms=(done-requested)*1000))
        if interval:
            next_request += interval
            while next_request < done:
                next_request += interval
    thread.join()
    return dict(input_hz=fps, duration_s=seconds, request_interval_s=interval,
                input_frames=len(published), scheduled=fps*seconds,
                input_MB_s=len(published)*frames[0].nbytes/seconds/1e6,
                measured_input_period_ms=distribution(np.diff([s for _,s in published])*1000),
                inspection_count=len(times), inspection_hz=len(times)/seconds,
                outcomes=dict(Counter(r['part']+'/'+r['verdict']+'/'+r['fail'] for r in times)),
                process_cpu_percent=round((process_time()-before_cpu)/(monotonic()-origin)*100,2),
                **{k:distribution([r[k] for r in times]) for k in
                   ('geometry_ms','model_ms','frame_to_result_ms','request_ms')}, records=times)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--models',type=Path,default=Path.home()/'part-a-20261212/models')
    p.add_argument('--fps',type=int,choices=(15,30),default=15)
    p.add_argument('--seconds',type=int,default=30)
    p.add_argument('--interval',type=float,default=1.,help='seconds between requests, zero for continuous requests')
    args=p.parse_args()
    dev_path(args.out)
    if args.seconds < 1 or args.interval < 0 or args.out.exists():
        p.error('Specify a new result path and valid duration/interval')
    paths=sorted(args.folder.glob('*.png'))
    frames=[cv2.cvtColor(cv2.imread(str(path)),cv2.COLOR_BGR2RGB) for path in paths]
    if not frames or len({x.shape for x in frames})!=1:
        raise ValueError('Expected matching full resolution source images')
    h,w=frames[0].shape[:2]
    f=w/(2*tan(BENCH['camera_hfov_rad']/2))
    info=SimpleNamespace(width=w,height=h,k=[f,0,(w+1)/2,0,f,(h+1)/2,0,0,1])
    weight=args.models/'sim-mark-v1.pt'
    checksum=sha256(weight.read_bytes()).hexdigest()
    if not any(line.split()==[checksum,weight.name] for line in (args.models/'SHA256SUMS').read_text().splitlines()):
        raise ValueError('Invalid model checksum')
    model=SimulationModel(weight)
    # Warm up on a valid image. Cold start is outside this test.
    _,roi=estimate(cv2.cvtColor(frames[0],cv2.COLOR_RGB2BGR),info)
    if roi is None:
        raise ValueError('No calibrated bearing found in first frame')
    model.classify(roi)
    result=run(frames,info,model,args.fps,args.seconds,args.interval)
    result.update(width=w,height=h,weight_sha256=checksum,
                  source_sha256={x.name:sha256(x.read_bytes()).hexdigest() for x in paths})
    dump(args.out, result, exclusive=True)
    print(json.dumps({k:v for k,v in result.items() if k not in ('records','source_sha256')}),flush=True)


if __name__=='__main__':
    main()
