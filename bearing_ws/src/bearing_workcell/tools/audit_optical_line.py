"""Match every raw Gazebo exposure to its scheduled effect and inspection evidence."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import cv2
import numpy as np

from audit_mixed_hil import read_capture
from audit_trial import check
from optical_line_camera import perturb


SCHEDULE = {'transient': {1: 'blur', 3: 'blur', 5: 'reflection', 10: 'blur'},
            'persistent': {1: 'blur'}}
REASONS = {'blur': 'focus_uncertain', 'reflection': 'reflection_uncertain'}


def withheld(frame, kind):
    result = frame['result']
    reason = frame['hold_reason']
    check(result['verdict'] == 'NONE' and result['fail_code'] == 'VIS_GLARE_FAIL'
          and all(result[f'pick_{axis}_m'] == 0 for axis in 'xyz')
          and reason in ('focus_uncertain', 'reflection_uncertain', 'surface_uncertain')
          and reason == REASONS.get(kind, reason), 'Wrong hold reason or unsafe pick coordinates')


def exposures(data, scenario, request):
    """Return chronological (frame, filename, effect) tuples. Source is the returned exposure."""
    kind = SCHEDULE[scenario].get(request, 'native')
    result = data['result']
    source = (data, 'source.png')
    if scenario == 'persistent' and request:
        check(data.get('recapture') == 'unconfirmed' and data.get('recapture_block') == 'second_uncertain'
              and result['part_type'] == data['alternate']['result']['part_type'] == '608ZZ',
              'Expected two unresolved inspections of the stopped 608ZZ')
        withheld(data, kind)
        withheld(data['alternate'], kind)
        return [(*source, kind), (data['alternate'], 'alternate.png', kind)]
    check(result['fail_code'] == 'NONE' and 'recapture_block' not in data, 'Unexpected blocked request')
    if request == 0:
        check(result['part_type'] == 'UNKNOWN' and result['verdict'] == 'NONE'
              and 'recapture' not in data, 'Missing empty control')
    else:
        check(result['verdict'] in ('OK', 'NG'), 'Expected completed inspection')
    if kind == 'native' and 'recapture' not in data:
        check('alternate' not in data, 'Unreported second exposure')
        return [(*source, kind)]
    check(data.get('recapture') == 'confirmed' and 'alternate' in data
          and data['alternate']['result']['part_type'] == result['part_type'],
          f'Missing confirmed recapture for request {request}')
    withheld(data['alternate'], kind)
    return [(data['alternate'], 'alternate.png', kind), (*source, 'native')]


def verify_image(path, frame, filename, kind, meta, raw, low):
    applied, camera = read_capture(path, frame, low, float('inf'), filename)
    check(meta['camera'] == frame['camera'] and type(camera.stamp_ns) is int
          and meta['applied_sha256'] == frame['sha256'] and sha256(raw).hexdigest() == meta['raw_sha256']
          and raw.startswith(b'\x89PNG\r\n\x1a\n') and applied.dtype == np.uint8,
          'Camera or optical checksum mismatch')
    if kind == 'native':
        check(meta['raw_sha256'] == meta['applied_sha256'], 'Native frame was modified')
        return 0
    image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_UNCHANGED)
    check(image is not None and image.shape == applied.shape and image.dtype == np.uint8,
          'Invalid raw optical PNG')
    expected = perturb(image, camera, kind)
    # ARM and x86 SIMD code paths may round an 8-bit value differently.
    maximum = cv2.norm(expected, applied, cv2.NORM_INF)
    check(maximum <= 1 and cv2.norm(image, applied, cv2.NORM_INF) > 1,
          'Missing or incorrect optical effect')
    return int(maximum)


def audit(scenario, board, optical):
    paths = sorted(board.glob('*/inspection.json'), key=lambda p: int(p.parent.name))
    check(len(paths) == (19 if scenario == 'transient' else 2), 'Incomplete or extra requests')
    files, retries = set(), []
    previous = worst = 0
    reference = None
    for request, path in enumerate(paths):
        data = json.loads(path.read_text())
        check(data['mode'] == 'sim' and data['trigger'] is True and 'error' not in data
              and str(data['received_ns']) == path.parent.name, 'Wrong inspection record')
        frames = exposures(data, scenario, request)
        check(path.with_name('alternate.png').exists() == (len(frames) == 2), 'Unexpected retry image')
        if len(frames) == 2:
            retries.append(request)
        for index, (frame, filename, kind) in enumerate(frames):
            key = f'{request:03d}-{index}'
            files.update((key+'.json', key+'.png'))
            meta = json.loads((optical/(key+'.json')).read_text())
            check(meta['profile'] == scenario and type(meta['request']) is int and meta['request'] == request
                  and meta['retry'] is bool(index) and meta['effect'] == kind,
                  'Incorrect optical schedule at '+key)
            raw = (optical/(key+'.png')).read_bytes()
            worst = max(worst, verify_image(path, frame, filename, kind, meta, raw, previous))
            previous = frame['camera']['stamp_ns']
            intrinsics = {k: v for k, v in frame['camera'].items() if k != 'stamp_ns'}
            if reference is None:
                reference = intrinsics
            check(intrinsics == reference, 'Camera changed during trial')
    check(files == {p.name for p in optical.iterdir() if p.suffix in ('.png', '.json')},
          'Unexpected optical evidence')
    return dict(scenario=scenario, requests=len(paths), exposures=len(files)//2,
                scheduled=list(SCHEDULE[scenario]), retries=retries, max_channel_error=worst, passed=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', required=True, choices=tuple(SCHEDULE))
    parser.add_argument('board', type=Path)
    parser.add_argument('optical', type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.scenario, args.board, args.optical), allow_nan=False))
