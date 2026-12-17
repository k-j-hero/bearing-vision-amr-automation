"""Run or audit two matched local Jetson RGB8 soak tests. No global setting changes."""
import argparse
import ctypes
from hashlib import sha256
import json
from math import isfinite
import os
from pathlib import Path
import signal
import subprocess
import sys
from time import monotonic

from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.settings import BENCH, CFG, VISION, local_only
from soak_report import summarize


TOOLS = Path(__file__).resolve().parent
BUFFER = 8*1024**2
LIMIT = Path('/proc/sys/net/core/rmem_max')
CONDITIONS = {'normal': 1, 'process_only': 0}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def condition(folder, tag):
    """Only final drained counts are losses. Missing samples are not zeroes."""
    log = (folder/(tag+'.log')).read_bytes()
    done = json.loads((folder/(tag+'-done.json')).read_text())
    require(done['exit_code'] == 0 and done['stdout_sha'] == sha256(log).hexdigest(),
            'Incomplete run or changed log')
    memory = (folder/(tag+'.json')).read_bytes()
    stderr = (folder/(tag+'.stderr')).read_bytes()
    # Earlier captures only recorded the stdout digest.
    if 'memory_sha' in done or 'stderr_sha' in done:
        require(done.get('memory_sha') == sha256(memory).hexdigest()
                and done.get('stderr_sha') == sha256(stderr).hexdigest(), 'Changed diagnostic data')
    rows = [json.loads(s) for s in log.splitlines()]
    start, *minutes = rows
    report = summarize(rows)
    duration = 60*len(minutes)
    require(start.get('stage') == 'inspect' and duration >= 1800
            and report['planned'] == duration*BENCH['camera_rate_hz']
            and all(abs(row['elapsed_s']-60*i) < 1 for i, row in enumerate(minutes, 1)),
            'Expected a full, paced inspection workload')
    for row in minutes:
        peak = row['inspection_ms']['max']
        require(isfinite(peak) and peak > 0
                and 0 <= row['over_500_ms'] <= row['at_least_500_ms'] <= 60
                and (peak >= 500) == bool(row['at_least_500_ms'])
                and (peak > 500) == bool(row['over_500_ms']), 'Inconsistent latency counters')
    profile = start['profile']
    xml = (TOOLS.parent/'config/camera_buffer.xml').read_text().strip()
    require(profile['rmem_max'] >= BUFFER and profile['rmw'] == 'rmw_cyclonedds_cpp'
            and profile['dds_sha256'] == sha256(xml.encode()).hexdigest(),
            'Expected the local buffered camera profile')
    require(len(start['source']) == len(set(start['source'])) == 4, 'Expected four different frames')
    require(all(isinstance(value, str) and len(value) == 64
                and all(ch in '0123456789abcdef' for ch in value)
                for value in [start['model'], *start['source']]), 'Invalid SHA-256')
    trace = json.loads(memory)
    require(trace and 0 <= trace[0]['seconds'] < 15 and duration-25 <= trace[-1]['seconds'] <= duration+5
            and all(0 < b['seconds']-a['seconds'] <= 25 for a, b in zip(trace, trace[1:])),
            'Incomplete memory samples')
    require(all(t['THP_enabled'] == CONDITIONS[tag] and t['rmem_max'] == profile['rmem_max']
                and t['global_thp'] == trace[0]['global_thp'] and
                (CONDITIONS[tag] or t['AnonHugePages'] == 0) for t in trace),
            'THP or receive limit changed')
    require(CONDITIONS[tag] == 0 or any(t['AnonHugePages'] for t in trace),
            'No huge pages observed in the control')
    reclaim = [json.loads(line) for line in stderr.decode().splitlines()
               if line.startswith('{"initial":')]
    require(len(reclaim) == 1, 'Missing or repeated post-run measurement')
    before, gc, trim = (reclaim[0][k]['rss_kib'] for k in ('before', 'after_gc', 'after_trim'))
    last = minutes[-1]
    report.update(
        log_sha256=done['stdout_sha'], memory_sha256=sha256(memory).hexdigest(),
        stderr_sha256=sha256(stderr).hexdigest(),
        final_pending=last['pending'], receive_percent=100*last['pairs']/last['sent'],
        planned_percent=100*last['pairs']/report['planned'],
        last_six_minutes_kib=last['rss_kib']-minutes[-7]['rss_kib'],
        gc_return_kib=before-gc, trim_return_kib=gc-trim, after_trim_kib=trim,
        thp_range_kib=[f(t['AnonHugePages'] for t in trace) for f in (min, max)],
        max_swap_kib=max(t['Swap'] for t in trace),
        lossless_delivery=(last['pairs'] == last['sent'] == report['planned']
                           and last['pending'] == 0
                           and all(r['socket_drops'] == start['socket_drops'] for r in minutes)),
        inspections_ok=(report['outcomes'] == {'608ZZ/OK/NONE': duration}
                        and report['at_least_500_ms'] == 0 and report['max_inspection_ms'] < 500))
    identity = {k: start[k] for k in ('model', 'source', 'profile', 'minutes')}
    if start.get('warmup_sha256') is not None:
        digest = start['warmup_sha256']
        require(isinstance(digest, str) and len(digest) == 64
                and all(ch in '0123456789abcdef' for ch in digest), 'Invalid warmup digest')
        identity['warmup_sha256'] = digest
    identity['global_thp'] = trace[0]['global_thp']
    return identity, report


def compare(folder):
    identity, normal = condition(folder, 'normal')
    other, disabled = condition(folder, 'process_only')
    require(identity == other, 'Unmatched model, warmup, source, duration, DDS or system THP policy')
    require(normal['log_sha256'] != disabled['log_sha256'], 'Duplicate workload log')
    return dict(identity=identity, normal=normal, process_only=disabled,
                delivery_and_inspection_passed=all(r['lossless_delivery'] and r['inspections_ok']
                                                   for r in (normal, disabled)))


def disable_thp():
    """PR_SET_THP_DISABLE in the second test launcher only, inherited across exec."""
    libc = ctypes.CDLL(None, use_errno=True)
    libc.prctl.argtypes = [ctypes.c_int]+[ctypes.c_ulong]*4
    if libc.prctl(41, 1, 0, 0, 0) or libc.prctl(42, 0, 0, 0, 0) != 1:
        raise OSError(ctypes.get_errno(), 'Failed to disable process THP')


def snapshot(pid, elapsed):
    root = Path('/proc')/str(pid)
    sample = dict(seconds=round(elapsed, 3), rmem_max=int(LIMIT.read_text()),
                  global_thp=Path('/sys/kernel/mm/transparent_hugepage/enabled').read_text().strip())
    for file in ('status', 'smaps_rollup'):
        for line in (root/file).read_text().splitlines():
            key, _, rest = line.partition(':')
            if key in ('THP_enabled', 'Rss', 'Anonymous', 'AnonHugePages', 'Swap', 'Pss', 'Private_Dirty'):
                sample[key] = int(rest.split()[0])
    return sample


def measure(folder, tag, frames, minutes, *, warmup_roi=None, warmup_sha256=None):
    cmd = ['bash', str(TOOLS/'camera_local.bash'), '--buffer', sys.executable, '-u',
           str(TOOLS/'soak_camera.py'), str(frames), '--stage', 'inspect',
           '--minutes', str(minutes), '--reclaim']
    if warmup_roi is not None:
        cmd.extend(['--warmup-roi', str(warmup_roi), '--warmup-sha256', warmup_sha256])
    log = folder/(tag+'.log')
    with log.open('xb') as stdout, (folder/(tag+'.stderr')).open('xb') as stderr:
        started = monotonic()
        with subprocess.Popen(cmd, stdout=stdout, stderr=stderr, start_new_session=True) as proc:
            try:
                origin = None
                samples = []
                while proc.poll() is None:
                    now = monotonic()
                    if now-started > minutes*60+120:
                        raise TimeoutError('Camera workload stalled')
                    if origin is None and log.read_bytes().endswith(b'\n'):
                        require(json.loads(log.read_text().splitlines()[0]).get('phase') == 'start',
                                'Workload did not report readiness')
                        origin = now
                    if origin is not None and now-origin < minutes*60-1:
                        sample = snapshot(proc.pid, now-origin)
                        require(sample['THP_enabled'] == CONDITIONS[tag], 'Wrong process THP setting')
                        samples.append(sample)
                        dump(folder/(tag+'.json'), samples)
                    try:
                        proc.wait(timeout=1 if origin is None else 10)
                    except subprocess.TimeoutExpired:
                        pass
                require(proc.returncode == 0, 'Camera workload failed, see '+tag+'.stderr')
            finally:
                if proc.poll() is None:
                    # The replay publisher is a child of the camera observer.
                    # Limit cleanup to this isolated test's process group.
                    try:
                        os.killpg(proc.pid, signal.SIGTERM)
                        proc.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
    dump(folder/(tag+'-done.json'), dict(exit_code=proc.returncode,
         stdout_sha=sha256(log.read_bytes()).hexdigest(),
         stderr_sha=sha256((folder/(tag+'.stderr')).read_bytes()).hexdigest(),
         memory_sha=sha256((folder/(tag+'.json')).read_bytes()).hexdigest()), exclusive=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='Data directory in logs/dev')
    parser.add_argument('output', type=Path, help='New JSON report in logs/dev')
    parser.add_argument('--frames', type=Path, help='Run new tests with four 608ZZ PNGs. Omit to audit.')
    parser.add_argument('--minutes', type=int, default=30, help='Duration per condition')
    parser.add_argument('--warmup-roi', type=Path)
    parser.add_argument('--warmup-sha256')
    args = parser.parse_args()
    if args.warmup_roi is not None or args.warmup_sha256 is not None:
        if (args.frames is None or args.warmup_roi is None or not args.warmup_sha256
                or sha256(args.warmup_roi.read_bytes()).hexdigest() != args.warmup_sha256):
            parser.error('New runs require a matched warmup ROI and SHA-256')
    folder = dev_path(args.folder)
    output = dev_path(args.output)
    require(not output.exists() and output.suffix == '.json' and output.parent.is_dir(),
            'Use a new JSON file in an existing directory')
    if args.frames is not None:
        local_only()
        require(args.minutes >= 30 and CFG['system']['mode'] == 'sim' and
                (VISION['image_width'], VISION['image_height'], VISION['image_encoding']) ==
                (1280, 720, 'rgb8') and BENCH['camera_rate_hz'] == 15, 'Check simulation camera profile')
        require(int(LIMIT.read_text()) >= BUFFER, '8 MiB receive limit required before both runs')
        require(len(list(dev_path(args.frames).glob('*.png'))) == 4, 'Expected four simulated images')
        folder.mkdir()
        for tag in CONDITIONS:
            if not CONDITIONS[tag]:
                disable_thp()
            print('Starting', tag, flush=True)
            measure(folder, tag, args.frames, args.minutes, warmup_roi=args.warmup_roi,
                    warmup_sha256=args.warmup_sha256)
    result = compare(folder)
    if args.frames is not None:
        require(result['identity'].get('warmup_sha256') == args.warmup_sha256,
                'The requested warmup was not used')
    dump(output, result, exclusive=True)
    print('Report', output, flush=True)
    if not result['delivery_and_inspection_passed']:
        raise SystemExit('Check missed frames, socket drops and inspection results')


if __name__ == '__main__':
    main()
