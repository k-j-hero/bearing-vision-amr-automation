"""Read-only correlation of master events with Part A's bounded development evidence."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from hashlib import sha256
import json
from pathlib import Path
from shutil import disk_usage
from threading import BoundedSemaphore, Lock
from time import time_ns

import cv2

from .evidence import dev_path, dump, metadata, new_run

HINTS = {
    'JIG_GRASP_FAIL': '접근·파지·해제·퇴피 위치와 포켓 전후 영상을 비교하세요.',
    'VIS_GLARE_FAIL': '반사율, 외경 경계, 초점, 검출 상자와 오류 사유를 확인하세요.',
    'CAL_MARKER_MISS': '마커 네 모서리, 카메라 고정 상태, 일련번호와 내부 보정값을 확인하세요.',
    'COM_TIMEOUT': '가장 먼저 끊긴 단계의 응답 시간, USB 연결과 정지 시각을 확인하세요.',
    'DOCK_TOL_EXCEED': '파트 B의 도킹 위치·각도와 재시도 기록을 대조하세요.',
}
SECONDARY = {'GLOBAL_ESTOP', 'BATCH_ABORT'}


class FieldLog:
    """No compression or file I/O on the service thread."""
    def __init__(self, run_id, error):
        self.run_id, self.error = run_id, error
        self.root = new_run(Path.cwd(), 'field')
        self.slots = BoundedSemaphore(4)
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.loss_lock = Lock()
        self.lost = 0

    def _loss(self, message):
        with self.loss_lock:
            self.lost += 1
        self.error(message)

    def __call__(self, phase, response, trace):
        if not self.slots.acquire(False):
            self._loss('Diagnostic queue full')
            return
        try:
            row = dict(run_id=trace.get('_run_id') or self.run_id(), phase=phase, received_ns=time_ns(),
                       result={k: getattr(response, k) for k in response.get_fields_and_field_types()},
                       trace=trace.copy())
            self.worker.submit(self._write, row)
        except Exception as exc:
            self.slots.release()
            self._loss('Diagnostic submission failed: '+str(exc))

    def _write(self, row):
        try:
            if disk_usage(self.root).free < 256*1024**2:
                raise OSError('Low disk space for diagnostics')
            directory = self.root/str(row['received_ns'])
            directory.mkdir()
            frame = row['trace'].pop('_frame', None)
            if frame is not None:
                bgr, info = frame.bgr_info()
                ok, data = cv2.imencode('.png', bgr)
                if not ok:
                    raise ValueError('PNG encoding failed')
                (directory/'source.png').write_bytes(data.tobytes())
                row.update(camera=metadata(info), sha256=sha256(data).hexdigest())
            dump(directory/'field.json', row, exclusive=True)
        except Exception as exc:
            self._loss(str(exc))
        finally:
            self.slots.release()

    def close(self):
        self.worker.shutdown(wait=True)
        dump(self.root/'summary.json', dict(lost=self.lost), exclusive=True)


def summarize(events, evidence=()):
    """Preserve source order. A late shutdown is a separate observation, not a cause."""
    runs = {}
    for index, event in enumerate(events, 1):
        key = event['run_id']
        if not key or event['fail_code'] not in {'NONE', *HINTS}:
            raise ValueError('Missing run ID or invalid code')
        group = runs.setdefault(key, dict(events=0, first=None, later=[], shutdown=[], evidence=[],
                                          counts=Counter(), time_reversed=False))
        timestamp = datetime.fromisoformat(event['timestamp'])
        if timestamp.tzinfo is None:
            raise ValueError('Timezone missing')
        if group['events'] and timestamp < group['last']:
            group['time_reversed'] = True
        group.update(last=timestamp, events=group['events']+1)
        code = event['fail_code']
        group['counts'][code] += 1
        if code != 'NONE':
            row = dict(line=index, code=code, event=event['event'], time=event['timestamp'],
                       state=event['state'], hint=HINTS[code], stop_or_abort=event['event'] in SECONDARY)
            if (event['event'] == 'BATCH_ABORT' and event['state'] == 'WAIT_TRAY'
                    and event.get('meta', {}).get('reason') == 'NODE_SHUTDOWN'
                    and event.get('meta', {}).get('slot') is None):
                group['shutdown'].append(row)
            elif group['first'] is None:
                group['first'] = row
            else:
                group['later'].append(row)
    if not runs:
        raise ValueError('No master events')
    for group in runs.values():
        del group['last']
    unmatched = []
    for record in evidence:
        info = dict(phase=record['phase'], received_ns=record['received_ns'],
                    code=record['result']['fail_code'], step_ms=record['result']['step_ms'],
                    reason=record['trace'].get('hold_reason', record['trace'].get('reason')),
                    image=record.get('image'))
        if record['run_id'] not in runs:
            unmatched.append(dict(run_id=record['run_id'], **info))
        else:
            runs[record['run_id']]['evidence'].append(info)
    return dict(runs=runs, unmatched=unmatched)


def review(path, folder=None):
    data = dev_path(path).read_bytes()
    captures = []
    if folder is not None:
        for item in sorted(dev_path(folder).glob('*/field.json')):
            record = json.loads(dev_path(item).read_text())
            if 'sha256' in record:
                image = dev_path(item.with_name('source.png'))
                if sha256(image.read_bytes()).hexdigest() != record['sha256']:
                    raise ValueError('Evidence checksum mismatch')
                record['image'] = str(image)
            captures.append(record)
    report = summarize((json.loads(s) for s in data.splitlines()), captures)
    report['events_sha256'] = sha256(data).hexdigest()
    if folder is not None:
        report['recording'] = json.loads(dev_path(folder/'summary.json').read_text())
        report['incomplete'] = sum(p.is_dir() for p in folder.iterdir())-len(captures)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('events', type=Path)
    parser.add_argument('--field', type=Path)
    args = parser.parse_args()
    report = review(args.events, args.field)
    output = new_run(Path.cwd(), 'failure_review')/'review.json'
    dump(output, report, exclusive=True)
    print(output)
    for key, group in report['runs'].items():
        print(key, group['first'], len(group['later']), 'later')


if __name__ == '__main__':
    main()
