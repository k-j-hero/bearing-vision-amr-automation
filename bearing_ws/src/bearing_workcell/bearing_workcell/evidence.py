"""Bounded, opt-in diagnostic sidecar. No changes to the MES or frozen messages."""
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from hashlib import sha256
import json
from pathlib import Path
import shutil
from threading import BoundedSemaphore

import cv2

from .settings import INTERFACES, SHARE, CFG


def new_run(root, kind):
    if CFG['system']['log_dir'] != 'logs/dev' or CFG['system']['exp_tag'] != 'dev_test':
        raise ValueError('Recording is only available in dev_test under logs/dev')
    folder = Path(root)/CFG['system']['log_dir']/(kind+'-'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    folder.mkdir(parents=True, mode=0o700, exist_ok=False)
    for src in (INTERFACES/'config/config.yaml', SHARE/'config/bench.yaml'):
        shutil.copyfile(src, folder/src.name)
    if (SHARE/'config/hardware.yaml').is_file():
        shutil.copyfile(SHARE/'config/hardware.yaml', folder/'hardware.yaml')
    return folder


def source_filename(details):
    name = details.get('source_file', 'source.jpg')
    if name not in ('source.jpg', 'source.png'):
        raise ValueError('Unsupported captured image filename')
    return name


def metadata(info):
    stamp = info.header.stamp
    return dict(stamp_ns=stamp.sec*10**9+stamp.nanosec, frame_id=info.header.frame_id,
                width=info.width, height=info.height, k=list(info.k), d=list(info.d),
                distortion_model=info.distortion_model)


def dump(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n')


class Evidence:
    """At most four captures waiting for disk. Dropped evidence never delays control."""
    def __init__(self, root, error):
        if CFG['system']['log_dir'] != 'logs/dev':
            raise ValueError('Development evidence only')
        self.root = new_run(root, 'inspect')
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.slots = BoundedSemaphore(4)
        self.error = error

    def submit(self, details, pair, roi):
        if not self.slots.acquire(blocking=False):
            self.error('Evidence queue full, skipped sample')
            return
        def write():
            try:
                if shutil.disk_usage(self.root).free < 256*1024**2:
                    raise OSError('Low disk space')
                directory = self.root/str(details['received_ns'])
                directory.mkdir()
                alternate = details.pop('_alternate_pair', None)
                if alternate is not None:
                    frame, info = alternate
                    payload = bytes(frame.data)
                    (directory/'alternate.png').write_bytes(payload)
                    other = details['alternate']
                    other.update(camera=metadata(info), sha256=sha256(payload).hexdigest(),
                                 source_file='alternate.png')
                    crop = other.pop('roi', None)
                    if crop is not None and not cv2.imwrite(str(directory/'alternate-roi.png'), crop):
                        raise OSError('Could not write alternate ROI')
                if pair is not None:
                    frame, info = pair
                    payload = bytes(frame.data)
                    name = 'source.png' if payload.startswith(b'\x89PNG\r\n\x1a\n') else 'source.jpg'
                    details['source_file'] = name
                    (directory/name).write_bytes(payload)
                    details.update(camera=metadata(info), sha256=sha256(payload).hexdigest())
                if roi is not None and not cv2.imwrite(str(directory/'roi.png'), roi):
                    raise OSError('Could not write ROI')
                dump(directory/'inspection.json', details)
            except Exception as exc:
                self.error(f'Evidence lost: {exc}')
            finally:
                self.slots.release()
        self.pool.submit(write)

    def close(self):
        self.pool.shutdown()
