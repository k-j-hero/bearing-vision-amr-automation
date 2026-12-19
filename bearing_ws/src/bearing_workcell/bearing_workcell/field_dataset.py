"""Capture, audit and stage manual YOLO annotations. No downloads or auto-labels."""
import argparse
import json
import math
import os
import shutil
from collections import Counter
from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace
from unicodedata import normalize

import cv2
import numpy as np
import yaml

from .evidence import dev_path, dump, metadata, new_run
from .field_camera import D435i
from .field_vision import (LABELS, P, REHEARSAL_LABELS, Detector, checked_pose, crop,
                           digest, evaluation_failures, inspect_field, survey_digest)
from .inspection import measure_ring
from .settings import BENCH, CFG, OFFSETS

SPLITS = ('train', 'val', 'test')


def _check_config(survey):
    if (CFG['system']['mode'] != 'real' or CFG['system']['exp_tag'] != 'dev_test'
            or survey.get('rehearsal') or not survey.get('workspace_offsets_m')
            or any(CFG['vision'].get(k) != v for k, v in survey.get('vision', {}).items())
            or any(OFFSETS.get(k) != v for k, v in survey['workspace_offsets_m'].items())):
        raise ValueError('Use --config with the real/dev_test copy matching the reviewed survey')


class _RehearsalDetector(Detector):
    """Only offline evaluation may load the deliberately incompatible test labels."""
    labels = REHEARSAL_LABELS


def _save(out, bgr, roi, info, serial, piece, session, survey, source):
    for key, image in [('source', bgr), ('roi', roi)]:
        if not cv2.imwrite(str(out/(key+'.png')), image):
            raise OSError('Failed to save '+key)
    dump(out/'frame.json', dict(camera=metadata(info), serial=serial, piece=piece,
                                session=session, source=source, source_sha256=digest(out/'source.png'),
                                roi_sha256=digest(out/'roi.png'), survey=survey), exclusive=True)


def capture(serial, piece, session, survey):
    if not serial.strip() or not piece.strip() or not session.strip():
        raise ValueError('Supply the camera serial, physical specimen ID and capture session')
    with D435i.from_team_config(serial=serial) as camera:
        frame = camera.capture()
        bgr, info = frame.bgr_info()
        pose = checked_pose(bgr, info, frame.serial, survey)
        roi = crop(bgr, pose, survey['workspace_offsets_m']['conveyor_pick_zone'])
        camera.check(frame)
    out = new_run(Path.cwd(), 'specimen')
    _save(out, bgr, roi, info, frame.serial, piece, session, survey, 'd435i')
    return out


def label_line(name, box):
    if name == 'EMPTY' and box == []:
        return ''
    if (name not in LABELS or not isinstance(box, list) or len(box) != 4
            or not all(type(x) in (int, float) and math.isfinite(x) for x in box)):
        raise ValueError('Expected one labelled bearing or an explicit EMPTY')
    for c, width in zip(box[:2], box[2:]):
        if width <= 0 or not width/2 <= c <= 1-width/2:
            raise ValueError('Bounding box outside the fixed ROI')
    return ' '.join(map(str, [LABELS.index(name), *box]))+'\n'


def _load(source):
    frame = json.loads(dev_path(source/'frame.json').read_text())
    data = frame['camera']
    if type(data['stamp_ns']) is not int or data['stamp_ns'] <= 0:
        raise ValueError('Invalid RGB exposure time')
    sec, ns = divmod(data['stamp_ns'], 10**9)
    stamp = SimpleNamespace(sec=sec, nanosec=ns)
    header = SimpleNamespace(frame_id=data['frame_id'], stamp=stamp)
    info = SimpleNamespace(header=header, **data)
    images = []
    for kind in ('source', 'roi'):
        raw = dev_path(source/(kind+'.png')).read_bytes()
        if sha256(raw).hexdigest() != frame[kind+'_sha256']:
            raise ValueError('Modified image')
        image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_UNCHANGED)
        if image is None:
            raise ValueError('Unreadable field image')
        images.append(image)
    original, roi = images
    survey = frame['survey']
    pose = checked_pose(original, info, frame['serial'], survey)
    pick = survey['workspace_offsets_m']['conveyor_pick_zone']
    if not np.array_equal(crop(original, pose, pick), roi):
        raise ValueError('ROI and source differ')
    return frame, original, roi, pose


def draft(train, val, test):
    """Prepare an editable list with approximate boxes. Humans supply every class."""
    rows = []
    for split, samples in zip(SPLITS, (train, val, test), strict=True):
        for sample in samples:
            folder = dev_path(sample).absolute()
            checksum = digest(dev_path(folder/'frame.json'))
            frame, image, roi, pose = _load(folder)
            pick = frame['survey']['workspace_offsets_m']['conveyor_pick_zone']
            trace = {}
            ring, pixels = measure_ring(image, pose, trace, field_pick=pick)
            box = []
            if pixels is not None:
                xyz = [ring.pick_x_m, ring.pick_y_m, (pick[2]+ring.pick_z_m)/2]
                axis = [*pick[:2], pick[2]+BENCH['bearings']['608ZZ'][2]/2]
                xy = .5+(pose.project(xyz)-np.rint(pose.project(axis)))/len(roi)
                width = trace['measured_od_mm']*pose.scale_at(xyz)/1000/len(roi)
                box = [*xy.tolist(), width, width]
            rows.append(dict(sample=str(folder.relative_to(Path.cwd())), split=split,
                             piece=frame['piece'], session=frame['session'], frame_sha256=checksum,
                             label=None, box=box))
    out = new_run(Path.cwd(), 'annotations')/'manifest.json'
    dump(out, rows, exclusive=True)
    return out


def _group(value):
    return normalize('NFKC', value).casefold().strip() if isinstance(value, str) else ''


def prepare(manifest):
    raw = dev_path(manifest).read_bytes()
    rows = json.loads(raw)
    if not isinstance(rows, list):
        raise ValueError('Expected a list of annotated samples')
    seen, splits, audited = set(), {}, []
    samples = []
    exposures = set()
    part_by_piece = {}
    per_split = {k: Counter() for k in SPLITS}
    setup = None
    for row in rows:
        if not isinstance(row, dict) or not {'sample', 'split', 'label', 'box'} <= row.keys():
            raise ValueError('Expected sample, split, label and box for every annotation')
        source, split = dev_path(row['sample']), row['split']
        frame_hash = digest(dev_path(source/'frame.json'))
        frame, original, roi, _ = _load(source)
        if (frame_hash != digest(dev_path(source/'frame.json'))
                or row.get('frame_sha256', frame_hash) != frame_hash
                or any(row.get(key, frame[key]) != frame[key] for key in ('piece', 'session'))):
            raise ValueError('Capture changed during preparation')
        origin = frame.get('source', 'unverified')
        if origin not in ('d435i', 'synthetic', 'unverified'):
            raise ValueError('Unknown capture source')
        if origin == 'd435i':
            _check_config(frame['survey'])
        if bool(frame['survey'].get('rehearsal')) != (origin == 'synthetic'):
            raise ValueError('Rehearsal and physical source mismatch')
        identity = origin, survey_digest(frame['survey'])
        if setup is not None and identity != setup:
            raise ValueError('Mixed capture sources or camera surveys')
        setup = identity
        exposure = (frame['serial'], frame['camera']['stamp_ns'])
        if exposure in exposures:
            raise ValueError('Duplicate exposure')
        exposures.add(exposure)
        if split not in per_split:
            raise ValueError('Unknown split')
        for key in ('piece', 'session'):
            group = _group(frame[key])
            if not group or splits.setdefault((key, group), split) != split:
                raise ValueError('Leaking or absent group: '+key)
        for pixels in (original, roi):
            checksum = sha256(pixels).hexdigest()
            if checksum in seen:
                raise ValueError('Duplicate pixels across captures')
            seen.add(checksum)
        label = label_line(row['label'], row['box'])
        item = row.get('part_type', row['label'])
        if ((row['label'] == 'NG' and item not in LABELS[:-1])
                or (row['label'] != 'NG' and item != row['label'])):
            raise ValueError('Specify the physical size separately for NG. Check type and label')
        identity = item, row['label']
        if part_by_piece.setdefault(_group(frame['piece']), identity) != identity:
            raise ValueError('Physical specimen assigned inconsistent sizes or labels')
        per_split[split][row['label']] += 1
        samples.append(dict(row, frame_sha256=frame_hash))
        audited.append((source, split, label, frame['roi_sha256']))
    if any(set(s) != set(LABELS) | {'EMPTY'} for s in per_split.values()):
        raise ValueError('Every split needs all five classes and empty-belt negatives')
    origin, survey_hash = setup
    rehearsal = origin == 'synthetic'
    out = new_run(Path.cwd(), 'rehearsal_dataset' if rehearsal else 'field_dataset')
    for source, split, label, checksum in audited:
        for kind in ('images', 'labels'):
            (out/kind/split).mkdir(parents=True, exist_ok=True)
        payload = dev_path(source/'roi.png').read_bytes()
        if sha256(payload).hexdigest() != checksum:
            raise ValueError('ROI changed during staging')
        (out/'images'/split/(checksum+'.png')).write_bytes(payload)
        (out/'labels'/split/(checksum+'.txt')).write_text(label)
    dataset = dict(path=str(out), names=list(REHEARSAL_LABELS if rehearsal else LABELS),
                   **{k: 'images/'+k for k in per_split})
    (out/'data.yaml').write_text(yaml.safe_dump(dataset))
    dump(out/'samples.json', samples, exclusive=True)
    dump(out/'dataset.json', dict(source=origin, survey_sha256=survey_hash, counts=per_split,
                                  manifest_sha256=sha256(raw).hexdigest(),
                                  samples_sha256=digest(out/'samples.json')), exclusive=True)
    return out


def _offline(folder):
    # Even in offline mode Ultralytics 8.3 checks a remote font if no Arial
    # is found during dataset validation. Provide Matplotlib's bundled fallback.
    runtime = folder/'runtime'
    runtime.mkdir()
    os.environ.update(YOLO_AUTOINSTALL='false', YOLO_OFFLINE='true',
                      YOLO_CONFIG_DIR=str(runtime))
    import matplotlib
    import ultralytics
    from ultralytics.utils import ONLINE, USER_CONFIG_DIR
    if ONLINE:
        raise RuntimeError('Run the training or score command in a fresh offline process')
    font = USER_CONFIG_DIR/'Arial.ttf'
    if not font.is_file():
        if USER_CONFIG_DIR != runtime:
            raise RuntimeError('Restart with an isolated Ultralytics directory')
        shutil.copyfile(Path(matplotlib.get_data_path())/'fonts/ttf/DejaVuSans.ttf', dev_path(font))
    return ultralytics.__version__


def train(manifest, epochs, seed, device=0):
    if type(epochs) is not int or type(seed) is not int or epochs <= 0 or not 0 <= seed < 2**32-1:
        raise ValueError('Check epochs and seed')
    folder = prepare(manifest)
    dataset = json.loads((folder/'dataset.json').read_text())
    version = _offline(folder)
    from ultralytics import YOLO
    model = YOLO('yolo11n.yaml')
    model.train(data=str(folder/'data.yaml'), epochs=epochs, seed=seed, pretrained=False,
                imgsz=P['model_pixels'], device=device, project=str(folder), name='fit', amp=False,
                workers=0, plots=False, deterministic=True, verbose=False)
    best = Path(model.trainer.best)
    dump(folder/'training.json', dict(sha256=digest(best), epochs=epochs, seed=seed,
                                      weights=str(best), ultralytics=version, device=device,
                                      imgsz=P['model_pixels'], **dataset), exclusive=True)
    return folder


def _ap50(detector, folder, split, device):
    metrics = detector.model.val(data=str(folder/'data.yaml'), split=split, imgsz=P['model_pixels'],
                                 device=device, project=str(folder), name=split,
                                 workers=0, plots=False, verbose=False)
    ids = [int(i) for i in metrics.box.ap_class_index]
    if sorted(ids) != list(range(len(LABELS))):
        raise ValueError('Incomplete per-class '+split+' metrics')
    ap = {LABELS[i]: float(v) for i, v in zip(ids, metrics.box.ap50, strict=True)}
    if not all(0 <= v <= 1 for v in ap.values()):
        raise ValueError('Invalid per-class '+split+' metrics')
    return ap


def score(manifest, weights, checksum, od_uncertainty_mm=None, device=0):
    """Evaluate one reviewed checkpoint against exactly the split staged for training."""
    if (type(od_uncertainty_mm) not in (int, float)
            or not math.isfinite(od_uncertainty_mm) or od_uncertainty_mm <= 0):
        raise ValueError('Supply a positive finite independent OD error in mm')
    weights = dev_path(weights)
    training = json.loads(dev_path(weights.parents[2]/'training.json').read_text())
    if (training['sha256'] != checksum or digest(weights) != checksum
            or training['manifest_sha256'] != digest(dev_path(manifest))):
        raise ValueError('Training run does not match checkpoint or split')
    folder = prepare(manifest)
    dataset = json.loads((folder/'dataset.json').read_text())
    if any(training.get(key) != value for key, value in dataset.items()):
        raise ValueError('Training samples or metadata changed')
    version = _offline(folder)
    model_type = _RehearsalDetector if dataset['source'] == 'synthetic' else Detector
    detector = model_type(weights, checksum, device)
    val_ap, test_ap = (_ap50(detector, folder, split, device) for split in ('val', 'test'))
    matrix = {}
    observations = []
    wrong_size = size_count = ng_size_error = 0
    similar_count = similar_confusion = 0
    for row in json.loads((folder/'samples.json').read_text()):
        if row['split'] != 'test':
            continue
        source = dev_path(row['sample'])
        if digest(dev_path(source/'frame.json')) != row['frame_sha256']:
            raise ValueError('Capture changed during evaluation')
        frame, image, _, pose = _load(source)
        survey = frame['survey']
        trace = dict(pick_top_z_m=survey['pick_top_z_m'])
        answer = inspect_field(image, pose, survey['workspace_offsets_m']['conveyor_pick_zone'],
                               detector, od_uncertainty_mm, trace)
        expected = row['label']
        prediction = ('HOLD' if answer.fail_code != 'NONE' else
                      'EMPTY' if answer.part_type == 'UNKNOWN' and answer.verdict == 'NONE' else
                      'NG' if answer.verdict == 'NG' else
                      answer.part_type if answer.verdict == 'OK' else 'HOLD')
        physical = row.get('part_type', expected)
        observations.append(dict(sample=row['sample'], expected=expected, physical=physical,
                                 prediction=prediction, part_type=answer.part_type,
                                 fail_code=answer.fail_code, hold_reason=trace.get('hold_reason'),
                                 od_uncertainty_mm=od_uncertainty_mm, od_mm=trace.get('measured_od_mm')))
        if expected != 'EMPTY':
            size_count += 1
            incorrect = (prediction not in ('EMPTY', 'HOLD') and answer.part_type in LABELS[:-1]
                         and answer.part_type != physical)
            wrong_size += int(incorrect)
            if physical in LABELS[:3]:
                similar_count += 1
                similar_confusion += int(incorrect and answer.part_type in LABELS[:3])
            if prediction == expected == 'NG' and incorrect:
                ng_size_error += 1
        counts = matrix.setdefault(expected, {})
        counts[prediction] = counts.get(prediction, 0)+1
    n = sum(sum(c.values()) for c in matrix.values())
    correct = sum(c.get(k, 0) for k, c in matrix.items())-ng_size_error
    report = dict(sha256=checksum, val_ap50=val_ap, ap50=test_ap, confusion=matrix, images=n, correct=correct,
                  accuracy=correct/n, ng_wrong_size=ng_size_error,
                  bearing_accuracy=(correct-matrix['EMPTY'].get('EMPTY', 0))/size_count,
                  ng_missed_as_ok=sum(matrix['NG'].get(k, 0) for k in LABELS[:-1]),
                  similar_confusion=similar_confusion, similar_count=similar_count,
                  similar_confusion_rate=similar_confusion/similar_count,
                  hold=sum(c.get('HOLD', 0) for c in matrix.values()),
                  wrong_size=wrong_size, size_count=size_count, wrong_size_rate=wrong_size/size_count,
                  empty_false_detections=sum(v for k, v in matrix['EMPTY'].items() if k not in ('EMPTY', 'HOLD')),
                  od_uncertainty_mm=od_uncertainty_mm, ultralytics=version, device=device, **dataset)
    dump(folder/'observations.json', observations, exclusive=True)
    report['observations_sha256'] = digest(folder/'observations.json')
    report['failed_checks'] = evaluation_failures(report, checksum, survey)
    dump(folder/'test.json', report, exclusive=True)
    return folder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, help='Calibrated real/dev_test copy of the team configuration')
    commands = parser.add_subparsers(required=True)
    grab = commands.add_parser('capture')
    for key in ('serial', 'piece', 'session', 'survey'):
        grab.add_argument('--'+key, required=True)
    grab.set_defaults(func=capture)
    labels = commands.add_parser('draft', help='Draft bounding boxes for review. Supply labels manually.')
    for split in SPLITS:
        labels.add_argument('--'+split, type=Path, nargs='+', required=True)
    labels.set_defaults(func=draft)
    for function in (prepare, train, score):
        cli = commands.add_parser(function.__name__)
        cli.set_defaults(func=function)
        cli.add_argument('manifest', type=Path)
        if function in (train, score):
            cli.add_argument('--device', choices=['0', 'cpu'], default='0')
        if function is train:
            cli.add_argument('--epochs', type=int, required=True)
            cli.add_argument('--seed', type=int, required=True)
        if function is score:
            cli.add_argument('--weights', type=Path, required=True)
            cli.add_argument('--checksum', required=True)
            cli.add_argument('--od-uncertainty-mm', type=float, required=True)
            cli.add_argument('--require-pass', action='store_true',
                             help='Exit with code 2 if evaluation fails any field check')
    args = vars(parser.parse_args())
    require_pass = args.pop('require_pass', False)
    try:
        config = args.pop('config')
        if config:
            from .field_host import activate
            activate(yaml.safe_load(config.read_text()))
        if 'survey' in args:
            args['survey'] = json.loads(dev_path(args['survey']).read_text())
            _check_config(args['survey'])
        output = args.pop('func')(**args)
        print(output)
        if require_pass:
            failed = json.loads((output/'test.json').read_text())['failed_checks']
            if failed:
                parser.exit(2, 'Field evaluation not accepted: '+', '.join(failed)+'\n')
    except (ValueError, TypeError, KeyError, OSError, cv2.error, yaml.YAMLError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
