"""Jetson-only inference on an anonymous set of native frames. No label or order file."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.inspection import inspect, SimulationModel
from bearing_workcell.settings import CFG, resolution


def predict(source, model):
    if CFG['system']['mode'] != 'sim':
        raise RuntimeError('Only simulated scenes are allowed')
    checksum = sha256(model.read_bytes()).hexdigest()
    if [checksum, model.name] not in [x.split() for x in (model.parent/'SHA256SUMS').read_text().splitlines()]:
        raise ValueError('Model checksum mismatch')
    paths = sorted(source.glob('*/*.png'))
    if len(paths) != 60:
        raise ValueError('Expected three batches of 20 frames')
    classifier = SimulationModel(model)
    outputs = {}
    for path in paths:
        meta = SimpleNamespace(**json.loads(path.with_suffix('.json').read_text()))
        key = sha256(path.read_bytes()).hexdigest()
        if key != meta.sha256 or key in outputs:
            raise ValueError('Bad source hash or repeated input')
        img = cv2.imread(str(path))
        if img is None or (meta.width,meta.height) != resolution(False) or img.shape != (meta.height,meta.width,3):
            raise ValueError('Wrong image shape')
        trace = {}
        result = inspect(img, meta, classifier, trace)
        outputs[key] = dict(**asdict(result), method=trace.get('surface_method'),
                            candidates=trace.get('candidates', []), hold=trace.get('hold_reason'),
                            model_sha256=checksum)
    return outputs


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--model', type=Path, default=Path('models/sim-mark-v1.pt'))
    args = parser.parse_args()
    dump(dev_path(args.output), predict(dev_path(args.folder), args.model), exclusive=True)
