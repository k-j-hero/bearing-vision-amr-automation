"""Replay false accepts and their clear controls from a complete simulated vision matrix."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import cv2
import numpy as np

from bearing_workcell import inspection
from bearing_workcell.settings import BENCH
from bearing_workcell.vision_matrix import inputs, intrinsics, variant
from bearing_workcell.vision_score import score


def replay_input(row, source, camera, part, sample):
    capture = cv2.imread(str(source))
    if capture is None or capture.shape != (camera.height, camera.width, 3):
        raise ValueError(f'Unexpected source dimensions: {source}')
    frame = variant(capture, camera, part, sample, row['condition'])
    ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
    if not ok or sha256(encoded.tobytes()).hexdigest() != row['sha256']:
        raise ValueError(f'Reconstructed JPEG SHA-256 differs from archive: {row["input"]}')
    return frame, cv2.imdecode(encoded, cv2.IMREAD_COLOR)


def mark_signal(clear, marked, mask):
    before = cv2.cvtColor(clear, cv2.COLOR_BGR2GRAY).astype(np.int16)
    after = cv2.cvtColor(marked, cv2.COLOR_BGR2GRAY).astype(np.int16)
    delta = np.abs(after[mask] - before[mask])
    return dict(changed_pixels=int(np.count_nonzero(delta)), mean_abs_gray_delta=float(delta.mean()))


def diagnose(matrix, source, part, weights, manifest, output):
    dev = Path('logs/dev').resolve()
    destination = output.resolve()
    if (not destination.is_relative_to(dev) or destination.is_relative_to(matrix.resolve())
            or destination.is_relative_to(source.resolve())):
        raise ValueError('Choose a new output directory under logs/dev, outside the inputs')
    if output.exists() or output.is_symlink():
        raise FileExistsError(output)
    fingerprint = sha256(weights.read_bytes()).hexdigest()
    if not any(line.split() == [fingerprint, weights.name] for line in manifest.read_text().splitlines()):
        raise ValueError(f'Weight SHA-256 mismatch for {weights.name}')

    # score validates the complete matrix, its ground truth and every archived JPEG.
    rows = score(matrix, part)
    misses = [row for row in rows if row['expected_route'] == 'DEFECT' and row['predicted_route'] == 'ACCEPT']
    controls = {row['source']: row for row in rows if row['condition'] == 'clear'}
    cases = {(path.name, kind): (path, sample) for _, sample, kind, path in inputs(source)}
    camera = intrinsics()
    pairs = []
    for row in misses:
        key = (row['source'], row['condition'])
        if key not in cases:
            raise ValueError(f'Missing camera capture for {row["input"]}')
        path, sample = cases[key]
        control = controls[row['source']]
        clear = replay_input(control, path, camera, part, sample)
        marked = replay_input(row, path, camera, part, sample)
        mask = variant(np.zeros_like(clear[0]), camera, part, sample, row['condition'])[:, :, 0] != 0
        pairs.append((row, control, path, sample, clear, marked, mask))

    report = dict(part=part, matrix_rows=len(rows), camera_size_wh=[camera.width, camera.height],
                  model_sha256=fingerprint, threshold=inspection.P['min_confidence'],
                  inspection_sha256=sha256(Path(inspection.__file__).read_bytes()).hexdigest(),
                  observations_sha256=sha256((matrix/'observations.jsonl').read_bytes()).hexdigest(),
                  opencv_version=cv2.__version__, cases=[])
    artifacts = {}
    if pairs:
        model = inspection.SimulationModel(weights)
        import torch
        report['device'] = torch.cuda.get_device_name(0)
        report['torch_version'] = torch.__version__
    for row, control, path, sample, clear, marked, mask in pairs:
        y, x = np.nonzero(mask)
        case = dict(input=row['input'], control_input=control['input'], condition=row['condition'],
                    source=path.name, source_sha256=sha256(path.read_bytes()).hexdigest(),
                    sample=sample, mark_pixels=int(mask.sum()),
                    mark_bbox_xyxy=[int(x.min()), int(y.min()), int(x.max()), int(y.max())],
                    versions={}, signal={})
        for index, encoding in enumerate(('before_jpeg', 'jpeg_q95')):
            case['signal'][encoding] = mark_signal(clear[index], marked[index], mask)
            for label, original, frame in [('clear', control, clear[index]), ('marked', row, marked[index])]:
                trace = {}
                observed = inspection.inspect(frame, camera, model, trace)
                key = f'{label}_{encoding}'
                record = dict(result=[observed.part_type, observed.verdict, observed.fail_code],
                              candidates=trace.get('candidates', []))
                if encoding == 'jpeg_q95':
                    record.update(input_sha256=original['sha256'], archived_result=original['observed'])
                roi = trace.get('roi')
                if roi is not None:
                    filename = f'{Path(row["input"]).stem}-{key}-roi.png'
                    artifacts[filename] = roi
                    record.update(roi_file=filename, roi_shape_hw=list(roi.shape[:2]))
                case['versions'][key] = record
        report['cases'].append(case)

    # Publish only after every input passes validation. An existing run is immutable.
    output.mkdir(parents=True, exist_ok=False)
    for filename, image in artifacts.items():
        if not cv2.imwrite(str(output/filename), image):
            raise OSError(f'Cannot write ROI {filename}')
    (output/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('matrix', type=Path, help='directory containing observations.jsonl and archived JPEGs')
    parser.add_argument('--source', type=Path, required=True, help='original Gazebo captures used by vision_matrix')
    parser.add_argument('--part', choices=sorted(BENCH['bearings']), default='608ZZ')
    parser.add_argument('--weights', type=Path, required=True)
    parser.add_argument('--sha256sums', type=Path, help='default: SHA256SUMS next to --weights')
    parser.add_argument('--output', type=Path, required=True, help='new directory below logs/dev')
    args = parser.parse_args()
    try:
        result = diagnose(args.matrix, args.source, args.part, args.weights,
                          args.sha256sums or args.weights.with_name('SHA256SUMS'), args.output)
    except (KeyError, OSError, ValueError) as error:
        parser.error(str(error))
    print(f'{len(result["cases"])} false accepts out of {result["matrix_rows"]} archived inputs. {args.output}')
