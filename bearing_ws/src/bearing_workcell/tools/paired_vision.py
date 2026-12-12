"""Same scene, three encodings. Generate in ROS Python and score in isolated GPU Python."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from math import tan
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np


def prepare(folder, source):
    from bearing_workcell.inspection import estimate
    from bearing_workcell.settings import BENCH
    paths = [Path(line) for line in source.read_text().splitlines() if line.startswith('logs/dev/bench-608ZZ-')]
    if len(paths)!=4 or len(set(paths))!=4:
        raise ValueError('Four 608ZZ raw captures required')
    folder.mkdir(exist_ok=False)
    samples=[]
    def meta(w):
        f = w/(2*tan(BENCH['camera_hfov_rad']/2))
        h = w*9//16
        return SimpleNamespace(width=w,height=h,k=[f,0,(w+1)/2,0,f,(h+1)/2,0,0,1])
    for i, path in enumerate(paths):
        original=cv2.imread(str(path))
        if original.shape != (720,1280,3):
            raise ValueError(path)
        for angle in range(-45,360,45):
            high=original.copy()
            if angle>=0:
                a=np.deg2rad(angle)
                axis=np.array([np.cos(a),np.sin(a)])
                # Constant synthetic mark in the sensor plane. No geometry from the prediction.
                centre=np.array([356,566])+14*np.array([axis[1],-axis[0]])
                p,q=(tuple(np.rint(centre+k*axis).astype(int)) for k in (-10,10))
                cv2.line(high,p,q,(150,)*3,2)
            small=cv2.resize(high,(640,360),interpolation=cv2.INTER_AREA)
            jpeg=cv2.imdecode(cv2.imencode('.jpg',small,[cv2.IMWRITE_JPEG_QUALITY,95])[1],1)
            for label,frame in [('raw720',high),('area360',small),('jpeg360',jpeg)]:
                observation,roi=estimate(frame,meta(frame.shape[1]))
                name=f'{i}-{angle}-{label}.png'
                if roi is not None:
                    if not cv2.imwrite(str(folder/name),roi):
                        raise OSError('ROI save failed')
                samples.append(dict(file=name, source=path.name, angle=angle, channel=label,
                                    expected='OK' if angle<0 else 'NG', size=observation.part_type,
                                    fail_code=observation.fail_code, measured=roi is not None))
    (folder/'inputs.json').write_text(json.dumps(samples,indent=2))
    (folder/'threshold').write_text(str(BENCH['inspection']['min_confidence']))


def score(folder):
    from ultralytics import YOLO
    weights=Path('logs/dev/models/sim-mark-v1.pt')
    actual=hashlib.sha256(weights.read_bytes()).hexdigest()
    if not any(line.split()==[actual,weights.name] for line in weights.with_name('SHA256SUMS').read_text().splitlines()):
        raise ValueError('Model mismatch')
    model=YOLO(str(weights),task='detect')
    if model.names != {0:'sim_ring', 1:'sim_visible_mark'}:
        raise ValueError('Label mismatch')
    data=json.loads((folder/'inputs.json').read_text())
    limit=float((folder/'threshold').read_text())
    for r in data:
        r.update(verdict='NONE',scores='')
        if r['measured']:
            crop=cv2.imread(str(folder/r['file']))
            pred=model.predict(cv2.resize(crop,(128,128)),imgsz=128,device=0,conf=.05,verbose=False)[0]
            candidates=[(int(b.cls.item()),float(b.conf.item())) for b in pred.boxes]
            r['scores']=json.dumps(candidates)
            keep=[cls for cls,c in candidates if c>=limit]
            if len(keep)==1:
                r['verdict']='NG' if keep[0] else 'OK'
    with (folder/'paired.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]))
        w.writeheader()
        w.writerows(data)
    print(Counter((r['channel'],r['expected'],r['verdict']) for r in data))
    print('Detected sizes',Counter(r['size'] for r in data))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('--prepare',type=Path)
    opt=parser.parse_args()
    if not opt.folder.resolve().is_relative_to(Path('logs/dev').resolve()):
        parser.error('Use logs/dev only')
    if opt.prepare:
        prepare(opt.folder,opt.prepare)
    else:
        score(opt.folder)
