"""Bounded, opt-in diagnostic sidecar. No changes to the MES or frozen messages."""
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
from tempfile import NamedTemporaryFile
from threading import BoundedSemaphore, Event, Lock


def dev_path(path, *, root=None, system=None):
    """Validate the original path, including logs/dev itself. Keep relative names on the wire."""
    if system is None:
        from .settings import CFG
        system = CFG['system']
    if system.get('log_dir') != 'logs/dev' or system.get('exp_tag') != 'dev_test':
        raise ValueError('Recording is only available in dev_test under logs/dev')
    path = Path(path)
    dev = Path(root or Path.cwd()).absolute()/'logs/dev'
    absolute = path.absolute()
    if ('..' in path.parts or dev not in absolute.parents or absolute.is_symlink()
            or absolute.resolve() != absolute):
        raise ValueError('Use a dedicated path under logs/dev without symbolic links')
    return path


def new_run(root, kind):
    from .settings import INTERFACES, SHARE, CFG
    if not kind.isidentifier():
        raise ValueError('Invalid diagnostic run name')
    name = kind+'-'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    folder = dev_path(Path(root)/CFG['system']['log_dir']/name, root=root)
    folder.mkdir(parents=True, mode=0o700, exist_ok=False)
    for src in (INTERFACES/'config/config.yaml', SHARE/'config/bench.yaml'):
        shutil.copyfile(src, folder/src.name)
    if kind == 'field':
        # field_host activates the reviewed, measured copy in process memory only.
        import yaml
        (folder/'config.yaml').write_text(yaml.safe_dump(CFG, sort_keys=False))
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


def dump(path, value, *, root=None, system=None, exclusive=False):
    """Publish a complete JSON snapshot atomically. An interrupted write leaves no partial record."""
    path = dev_path(path, root=root, system=system)
    if path.suffix != '.json':
        raise ValueError('Expected a JSON diagnostic')
    payload = json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2)+'\n'
    stream = NamedTemporaryFile(dir=path.parent, delete=False)
    partial = Path(stream.name)
    try:
        with stream:
            stream.write(payload.encode('utf-8'))
        if exclusive:
            os.link(partial, path)
        else:
            partial.replace(path)
    finally:
        partial.unlink(missing_ok=True)


class DiagnosticSeries:
    """One immutable JSON object per step. Never rewrite the history on the motion path."""
    def __init__(self, folder, kind):
        if kind not in ('telemetry', 'observations'):
            raise ValueError('Unknown development record kind')
        self.folder = dev_path(folder/kind)
        if (folder/(kind+'.jsonl')).exists():
            raise FileExistsError('Cannot append to an archived run')
        self.folder.mkdir(mode=0o700)
        self.index = 0
        self.lock = Lock()

    def append(self, record):
        with self.lock:
            dump(self.folder/f'{self.index:08d}.json', record, exclusive=True)
            self.index += 1


def has_records(folder, kind):
    return (folder/kind).is_dir() or (folder/(kind+'.jsonl')).is_file()


def read_records(folder, kind, *, digest=None):
    """Read a complete prefix after interruption, or an archived JSONL run in read-only mode."""
    archived = folder/(kind+'.jsonl')
    series = folder/kind
    if not series.exists():
        raw = archived.read_bytes()
        if digest is not None:
            digest.update(raw)
        return [json.loads(line) for line in raw.splitlines()]
    if archived.exists() or series.is_symlink() or not series.is_dir():
        raise ValueError('Ambiguous or invalid diagnostic series')
    rows = []
    for index, path in enumerate(sorted(series.glob('*.json'))):
        if path.name != f'{index:08d}.json' or path.is_symlink():
            raise ValueError(f'Missing or invalid diagnostic at index {index}')
        raw = path.read_bytes()
        if digest is not None:
            digest.update(raw)
        rows.append(json.loads(raw))
    return rows


class InspectionTrace(dict):
    """A pending response shared only with the bounded diagnostic workers."""
    def __init__(self, **fields):
        super().__init__(fields)
        self.ready = Event()

    def snapshot(self):
        # Wait on the consumer thread only. Never block the service on disk or JPEG.
        from .settings import timeout
        if not self.ready.wait(timeout('inspect_service')) or 'result' not in self:
            raise TimeoutError('Missing final inspection response')
        return self.copy()


class Evidence:
    """At most four captures waiting for disk. Dropped evidence never delays control."""
    def __init__(self, root, error):
        self.project = Path(root)
        self.root = new_run(root, 'inspect')
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.slots = BoundedSemaphore(4)
        self.error = error

    def submit(self, details, pair, roi):
        if not self.slots.acquire(blocking=False):
            self.error('Evidence queue full, skipped sample')
            return
        def write(record):
            try:
                import cv2
                details = record.snapshot() if isinstance(record, InspectionTrace) else record.copy()
                if shutil.disk_usage(self.root).free < 256*1024**2:
                    raise OSError('Low disk space')
                if type(details['received_ns']) is not int or details['received_ns'] < 0:
                    raise ValueError('Invalid diagnostic capture timestamp')
                directory = dev_path(self.root/str(details['received_ns']), root=self.project)
                directory.mkdir()
                alternate = details.pop('_alternate_pair', None)
                if alternate is not None:
                    frame, info = alternate
                    payload = bytes(frame.data)
                    (directory/'alternate.png').write_bytes(payload)
                    other = details['alternate'] = details['alternate'].copy()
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
                dump(directory/'inspection.json', details, root=self.project)
            except Exception as exc:
                self.error(f'Evidence lost: {exc}')
            finally:
                self.slots.release()
        try:
            self.pool.submit(write, details)
        except RuntimeError as exc:
            self.slots.release()
            self.error(f'Evidence lost: {exc}')

    def close(self):
        self.pool.shutdown()
