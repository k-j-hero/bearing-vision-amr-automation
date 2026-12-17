"""Train a bench-only detection probe. Never validate real quality with these labels."""
from pathlib import Path
import argparse
import os
import sys

import cv2
import numpy as np
import yaml

if __name__ == '__main__':
    # The isolated training interpreter has no ROS package index.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bearing_workcell.evidence import dev_path


def sample(rng, mark, pixels, diameters_m, roi_m):
    """Make a bench-sized ROI with a synthetic ring and optional high-contrast mark."""
    n = 192
    center = tuple(map(int, rng.integers(82, 111, 2)))
    r = round(rng.choice(diameters_m)*n/(2*roi_m) * rng.uniform(.97, 1.03))
    bg = rng.uniform(6, 30)
    a = np.full((n, n), bg, np.float32)
    outer = rng.uniform(80, 170)
    if mark != -1:
        for radius, color in [(r, outer), (r*.84, outer*.58), (r*.52, outer*.94), (r*.36, bg)]:
            cv2.circle(a, center, round(radius), color, -1)
        if mark:
            # A conspicuous simulated score traversing a shield. This is not a real scratch.
            angle = rng.uniform(0, 2*np.pi)
            tangent = np.array([np.cos(angle), np.sin(angle)])
            mid = center + .66*r*np.array([-tangent[1], tangent[0]])
            p, q = (tuple(np.rint(mid+s*tangent*r).astype(int)) for s in (-.52, .52))
            cv2.line(a, p, q, rng.uniform(195, 255), int(rng.integers(7, 13)))
    a += rng.normal(0, 3, a.shape)
    img = np.clip(a[:, :, None]*[1.06, 1.0, .94], 0, 255).astype(np.uint8)
    img = cv2.resize(img, (pixels, pixels), interpolation=cv2.INTER_AREA)
    img = cv2.resize(img, (128, 128), interpolation=cv2.INTER_LINEAR)
    label = '' if mark == -1 else f'{mark} {center[0]/n} {center[1]/n} {2*r/n} {2*r/n}\n'
    return img, label


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--device', default='cpu')
    parser.add_argument('base', type=Path)
    args = parser.parse_args()
    config_path = Path(__file__).resolve().parents[2]/'bearing_interfaces/config/config.yaml'
    system = yaml.safe_load(config_path.read_text())['system']
    bench = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/bench.yaml').read_text())
    diameters = [dims[1] for dims in bench['bearings'].values()]
    dest = dev_path(args.output, system=system).resolve()
    dest.mkdir(parents=True, exist_ok=False)
    os.environ.update(YOLO_OFFLINE='true', YOLO_AUTOINSTALL='false', YOLO_CONFIG_DIR=str(dest/'config'))
    from ultralytics import YOLO
    for split, count, seed in [('train', 240, 210), ('val', 60, 367)]:
        rng = np.random.default_rng(seed)
        for folder in ['images', 'labels']:
            (dest/folder/split).mkdir(parents=True)
        for i in range(count):
            img, label = sample(rng, -1 if i%10 == 9 else (i%10)//5, rng.choice([42,43,44,85,86,87]),
                                diameters, bench['inspection']['roi_m'])
            cv2.imwrite(str(dest/'images'/split/f'{i}.png'), img)
            (dest/'labels'/split/f'{i}.txt').write_text(label)
    config = dict(path=str(dest), train='images/train', val='images/val',
                  names=['sim_ring', 'sim_visible_mark'])
    (dest/'data.yaml').write_text(yaml.safe_dump(config))
    model = YOLO(str(args.base.resolve()), task='detect')
    model.train(data=str(dest/'data.yaml'), imgsz=128, batch=24, epochs=18, workers=0, seed=42,
                device=args.device, project=str(dest), name='trial', pretrained=True, freeze=10,
                optimizer='AdamW', lr0=0.002, mosaic=0.0, close_mosaic=0, scale=0.12,
                hsv_s=0.15, hsv_v=0.18, plots=False, verbose=False, amp=False)


if __name__ == '__main__':
    main()
