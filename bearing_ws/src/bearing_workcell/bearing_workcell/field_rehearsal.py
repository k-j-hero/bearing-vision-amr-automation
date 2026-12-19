"""Offline F-C08 pipeline check. No device or deployable checkpoint is used."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

from .evidence import dump, metadata, new_run
from .field_calibration import field_pose
from .field_camera import FRAME_ID
from .field_dataset import _save, score, train
from .field_vision import LABELS, crop
from .overhead import marker_dictionary
from .settings import BENCH, OFFSETS


def _fixture():
    # Synthetic pinhole optics. The measured field survey is deliberately absent.
    stamp = SimpleNamespace(sec=1, nanosec=0)
    info = SimpleNamespace(width=1280, height=720, distortion_model='plumb_bob',
                           k=[972., 0., 639.5, 0., 972., 359.5, 0., 0., 1.], d=[0.]*5,
                           header=SimpleNamespace(stamp=stamp, frame_id=FRAME_ID))
    image = np.full((info.height, info.width, 3), 185, np.uint8)
    symbol = cv2.aruco.generateImageMarker(marker_dictionary(), BENCH['marker_id'], 90)
    image[153:243, 352:442] = symbol[:, :, None]
    marker = dict(marker_side_m=.05, marker_surface_z_m=.0004)
    pose = field_pose(image, info, **marker)
    pick = OFFSETS['conveyor_pick_zone']
    tops = {name: pick[2]+dims[2] for name, dims in BENCH['bearings'].items()}
    tops['DUMMY_608'] = tops['608ZZ']
    survey = dict(serial='synthetic-rehearsal', rehearsal=True, camera=metadata(info),
                  marker=marker, marker_pixels=pose.marker_pixels.tolist(),
                  measurement_uncertainty_m=.0001, pick_top_z_m=tops,
                  workspace_offsets_m=dict(conveyor_pick_zone=pick))
    return image, info, pose, survey


def generate(seed):
    """Make independent, uniquely stamped images with known geometry and labels."""
    rng = np.random.default_rng(seed)
    background, info, pose, survey = _fixture()
    pick = survey['workspace_offsets_m']['conveyor_pick_zone']
    mid = np.asarray(pick)+[0, 0, BENCH['bearings']['608ZZ'][2]/2]
    centre = np.rint(pose.project(mid)).astype(int)
    size = len(crop(background, pose, pick))
    low = centre-size//2
    out = new_run(Path.cwd(), 'vision_rehearsal')
    rows = []
    for split in ('train', 'val', 'test'):
        for label in (*LABELS, 'EMPTY'):
            index = len(rows)
            sample = out/f'capture-{index:02}'
            sample.mkdir()
            info.header.stamp.nanosec = index+1
            image = background.copy()
            # A distinct flat belt tone in every exposure also covers the empty controls.
            belt = (9+index,)*3
            image[low[1]:low[1]+size, low[0]:low[0]+size] = belt
            row = dict(sample=str(sample.relative_to(Path.cwd())), label=label, split=split, box=[])
            if label != 'EMPTY':
                kind = '608ZZ' if label in ('DUMMY_608', 'NG') else label
                bore, od, *_ = BENCH['bearings'][kind]
                scale = pose.scale_at(mid)
                radius = round(od*scale/2)
                offset = rng.integers(-2, 3, size=2)
                pos = tuple(centre+offset)
                shade = (80, 165, 201) if label == 'DUMMY_608' else (164, 166, 167)
                cv2.circle(image, pos, radius, shade, -1)
                cv2.circle(image, pos, round(bore*scale/2), belt, -1)
                if label == 'NG':
                    row['part_type'] = kind
                    cv2.line(image, (pos[0]-5, pos[1]-14), (pos[0]+5, pos[1]-14), (225,)*3, 2)
                row['box'] = [*(.5+offset/size).tolist(), 2*radius/size, 2*radius/size]
            _save(sample, image, crop(image, pose, pick), info, survey['serial'],
                  f'synthetic-{index}', split, survey, 'synthetic')
            rows.append(row)
    dump(out/'manifest.json', rows, exclusive=True)
    return out/'manifest.json'


def rehearse(seed, device):
    manifest = generate(seed)
    training = train(manifest, 1, seed, device)
    checkpoint = json.loads((training/'training.json').read_text())
    evaluation = score(manifest, checkpoint['weights'], checkpoint['sha256'], .1, device)
    result = json.loads((evaluation/'test.json').read_text())
    if (result['images'] != 6 or result['source'] != 'synthetic'
            or 'source' not in result['failed_checks']):
        raise RuntimeError('Rehearsal did not complete in an isolated test profile')
    summary = dict(source='synthetic', seed=seed, device=device, epochs=1,
                   manifest=str(manifest), training=str(training/'training.json'),
                   evaluation=str(evaluation/'test.json'), counts=result['counts'],
                   failed_checks=result['failed_checks'], field_eligible=False)
    dump(manifest.parent/'summary.json', summary, exclusive=True)
    return manifest.parent/'summary.json'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=1219)
    parser.add_argument('--device', choices=['0', 'cpu'], default='cpu')
    args = parser.parse_args()
    print(rehearse(args.seed, args.device))


if __name__ == '__main__':
    main()
