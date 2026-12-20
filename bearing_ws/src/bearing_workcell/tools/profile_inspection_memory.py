"""Offline 720p memory attribution. Start a new Python process per stage.

Use four native Gazebo PNGs and a new logs/dev/<run>/<stage>.json path.
Each stage decodes the same in-memory RGB8 sequence. Geometry adds estimate(),
inspect uses the actual GPU worker, and save adds synchronous rotating PNG writes.
No ROS context, DDS participant, device driver or motion endpoint is started.
"""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import ctypes
import gc
from hashlib import sha256
import json
import os
from pathlib import Path
from time import monotonic, sleep

import cv2
import numpy as np

from bearing_workcell.camera import Camera
from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.inspection import estimate
from bearing_workcell.jetson import InspectionWorker
from bearing_workcell.settings import CFG, resolution, timeout
from jetson_ros_load import intrinsic
from ros_stream_bench import message, percentiles
from soak_camera import heap_stats

STAGES = ('decode', 'geometry', 'inspect', 'save')
BLOCK = 60


class Replay(Camera):
    """Use production Camera.decode without creating a subscription."""
    def __init__(self, folder):
        self.native_png = False
        self.belt = False  # This replay is restricted to the original 720p stream.
        self.timeout = timeout('camera_frame')
        self.size = resolution(False)
        files = sorted(folder.glob('*.png'))
        if len(files) != 4 or self.size != (1280, 720):
            raise ValueError('Expected exactly four 1280x720 PNGs')
        self.frames, self.source, self.index = [], [], 0
        for path in files:
            data = path.read_bytes()
            bgr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
            if (not data.startswith(b'\x89PNG\r\n\x1a\n') or bgr is None
                    or bgr.shape != (720, 1280, 3) or bgr.dtype != np.uint8):
                raise ValueError(f'Expected RGB8 720p capture: {path.name}')
            image = message(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), 'rgb8')
            info = intrinsic(*self.size)
            info.header.frame_id = image.header.frame_id
            self.frames.append((image, info))
            self.source.append(sha256(data).hexdigest())
        if len({sha256(image.data).digest() for image, _ in self.frames}) != 4:
            raise ValueError('Expected four distinct pixel arrays')

    def pair(self, fresh=False, *, deadline=None):
        pair = self.frames[self.index % len(self.frames)]
        self.index += 1
        return pair


def large_mappings(lines):
    """Stream smaps to avoid allocating a full copy or publishing addresses."""
    count = size = rss = dirty = 0
    anonymous = selected = False
    for line in lines:
        if line[0] in '0123456789abcdef':
            fields = line.split()
            anonymous = len(fields) == 5 and fields[1] == 'rw-p'
            selected = False
        elif anonymous and line.startswith('Size:'):
            kib = int(line.split()[1])
            selected = kib >= 32*1024
            if selected:
                count += 1
                size += kib
        elif selected and line.startswith('Rss:'):
            rss += int(line.split()[1])
        elif selected and line.startswith('Private_Dirty:'):
            dirty += int(line.split()[1])
    return dict(large_anon_maps=count, large_anon_kib=size, large_anon_rss_kib=rss,
                large_anon_dirty_kib=dirty)


def memory(cuda):
    if cuda is not None:
        cuda.synchronize()
    status = dict(line.split(':', 1) for line in Path('/proc/self/status').read_text().splitlines())
    with Path('/proc/self/smaps').open() as stream:
        mappings = large_mappings(stream)
    return dict(rss_kib=int(status['VmRSS'].split()[0]), anon_kib=int(status['RssAnon'].split()[0]),
                fd=len(os.listdir('/proc/self/fd')), threads=int(status['Threads']),
                cuda_allocated=cuda.memory_allocated() if cuda is not None else None,
                cuda_reserved=cuda.memory_reserved() if cuda is not None else None,
                **heap_stats(), **mappings)


def cpu_step(stage, replay, save_dir):
    bgr, info = replay.read(fresh=True)
    if stage == 'geometry':
        result, roi = estimate(bgr, info, {})
        return f'{result.part_type}/{result.fail_code}', int(roi is not None)
    if stage == 'save':
        path = dev_path(save_dir/f'frame-{(replay.index-1) % 4}.png')
        if not cv2.imwrite(str(path), bgr):
            raise OSError('Failed to save PNG')
    return stage, 0


def gpu_worker(pool, model):
    # Use local files only, with no online model download or dependency installation.
    os.environ.update(YOLO_OFFLINE='true', YOLO_AUTOINSTALL='false')
    import torch
    if not torch.cuda.is_available():
        raise RuntimeError('GPU inspection requires CUDA')
    return InspectionWorker(pool, model), torch.cuda


def step(stage, replay, save_dir, pool, worker):
    if stage != 'inspect':
        return pool.submit(cpu_step, stage, replay, save_dir).result()
    result, _, trace = worker.run(replay, monotonic())
    if 'error' in trace or result.fail_code == 'COM_TIMEOUT':
        raise RuntimeError('Inspection worker failed: '+trace.get('error', result.fail_code))
    method = trace.get('proposed_method') or trace.get('surface_method', '')
    used_model = method.startswith('sim_yolo')
    return f'{result.part_type}/{result.verdict}/{result.fail_code}', int(used_model)


def measure(stage, count, rate, run_step, cuda, output, report, reclaim):
    # A complete traversal warms the exact four inputs. No per-request objects
    # other than the current block's timing values survive into the next block.
    warm = sum(run_step()[1] for _ in range(4))
    if stage in ('geometry', 'inspect') and not warm:
        raise ValueError('No usable ROI or model invocation during warmup')
    report.update(warmup_frames=4, warmup_active=warm, initial=memory(cuda),
                  opencv_threads=cv2.getNumThreads(), completed=0, complete=False, samples=[])
    dump(output, report, exclusive=True)
    origin = monotonic()
    for offset in range(0, count, BLOCK):
        outcomes, times = Counter(), []
        active = 0
        for index in range(offset, offset+BLOCK):
            if rate:
                sleep(max(0., origin+index-monotonic()))
            start = monotonic()
            label, used = run_step()
            times.append((monotonic()-start)*1000)
            outcomes[label] += 1
            active += used
        completed = offset+BLOCK
        if rate:
            sleep(max(0., origin+completed-monotonic()))
        sample = dict(completed=completed, elapsed_s=monotonic()-origin, outcomes=outcomes,
                      step_ms=percentiles(times), active=active, **memory(cuda))
        report['samples'].append(sample)
        report['completed'] = completed
        dump(output, report)
        print(completed, stage, sample['rss_kib'], 'KiB', flush=True)
    if reclaim:
        # Diagnostic only, after the last measured block, model and frames still live.
        before = memory(cuda)
        unreachable = gc.collect()
        after_gc = memory(cuda)
        trimmed = ctypes.CDLL(None).malloc_trim(0)
        report['reclaim'] = dict(before=before, unreachable=unreachable, after_gc=after_gc,
                                 trimmed=trimmed, after_trim=memory(cuda))


def run(folder, output, *, stage, count, rate, model, reclaim=False):
    if (stage not in STAGES or type(count) is not int or count <= 0 or count % BLOCK
            or rate not in (0, 1) or CFG['system']['mode'] != 'sim'):
        raise ValueError('Use sim, one stage, positive multiples of 60 and rate 0 or 1')
    output = dev_path(output)
    if output.suffix != '.json' or output.exists():
        raise ValueError('Choose a new dev_test JSON output')
    digest = sha256(model.read_bytes()).hexdigest()
    if [digest, model.name] not in [r.split() for r in (model.parent/'SHA256SUMS').read_text().splitlines()]:
        raise ValueError('Model checksum mismatch')
    replay = Replay(folder)
    output.parent.mkdir(parents=True, exist_ok=True)
    save_dir = None
    if stage == 'save':
        save_dir = dev_path(output.with_suffix('.frames'))
        save_dir.mkdir(mode=0o700)
    report = dict(stage=stage, exp_tag='dev_test', count=count, rate_hz=rate, source=replay.source,
                  model=digest, pid=os.getpid(), tool_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                  input='offline RGB8', image_px=replay.size, block_size=BLOCK,
                  active_definition='ROI found for geometry, model used for inspect, otherwise zero')
    with ThreadPoolExecutor(max_workers=1) as pool:
        worker, cuda = gpu_worker(pool, model) if stage == 'inspect' else (None, None)
        measure(stage, count, rate, lambda: step(stage, replay, save_dir, pool, worker),
                cuda, output, report, reclaim)
    report['complete'] = True
    dump(output, report)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--stage', required=True, choices=STAGES)
    parser.add_argument('--count', type=int, default=1800)
    parser.add_argument('--rate', type=int, choices=(0, 1), default=0)
    parser.add_argument('--model', type=Path, default=Path('models/sim-mark-v1.pt'))
    parser.add_argument('--reclaim', action='store_true')
    args = parser.parse_args()
    result = run(args.folder, args.output, stage=args.stage, count=args.count,
                 rate=args.rate, model=args.model, reclaim=args.reclaim)
    print(json.dumps(dict(stage=args.stage, completed=result['completed'], output=str(args.output))))
