"""Opt-in fault fixture for the simulated native USB inspection service only.

The relay supplies fresh Gazebo PNGs. Perturb the first exposure by request
number, without access to the work order, image predictions or ground truth.
Keep the original PNG for audit. The default Jetson entry point is unchanged.
"""
import argparse
from functools import partial
from hashlib import sha256
from pathlib import Path

import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage

from bearing_workcell.camera import Camera, hil_encoding
from bearing_workcell.evidence import dump, metadata, new_run
from bearing_workcell.jetson import main
from bearing_workcell.overhead import project
from bearing_workcell.settings import BENCH, CFG, OFFSETS


def effect(profile, request, retry):
    # Request 0 is an empty-belt control. Never move or synthesize a part.
    if profile == 'persistent':
        return 'blur' if request == 1 else 'native'
    if profile != 'transient':
        raise ValueError('Unknown optical trial')
    if not retry and request in (1, 3, 10):
        return 'blur'
    if not retry and request == 5:
        return 'reflection'
    return 'native'


def perturb(image, info, kind):
    if kind == 'blur':
        return cv2.GaussianBlur(image, (0, 0), 1.8)
    if kind != 'reflection':
        raise ValueError('Unknown optical effect')
    # The lamp footprint stays at the nominal stop regardless of the object.
    x, y, z = OFFSETS['conveyor_pick_zone']
    _, diameter, height, _ = BENCH['bearings']['608ZZ']
    centre = project((x, y, z+height), info)
    radius = info.k[0]*diameter/(2*(OFFSETS['camera_d435i'][2]-z-height))
    spot = tuple(np.rint(centre + [0, -.65*radius]).astype(int))
    lit = image.copy()
    cv2.ellipse(lit, spot, (round(.5*radius), 2), 0, 0, 360, (255,)*3, -1)
    return cv2.addWeighted(lit, .55, image, .45, 0)


class OpticalCamera(Camera):
    def __init__(self, node, *, profile, compressed, native_png):
        if (not compressed or not native_png or CFG['system']['mode'] != 'sim'
                or CFG['system']['exp_tag'] != 'dev_test'):
            raise ValueError('Only native Gazebo dev_test input is allowed')
        self.request = -1
        self.profile = profile
        self.folder = new_run(Path.cwd(), 'optical')
        print('Optical inputs:', self.folder, flush=True)
        super().__init__(node, compressed=True, native_png=True)

    def pair(self, fresh=False, *, deadline=None, since=None):
        if not fresh:
            raise RuntimeError('A new exposure is required')
        retry = deadline is not None
        if not retry:
            self.request += 1
        msg, info = super().pair(fresh=True, deadline=deadline, since=since)
        if hil_encoding(msg, info) != 'png':
            raise ValueError('Missing native PNG')
        raw = bytes(msg.data)
        kind = effect(self.profile, self.request, retry)
        key = f'{self.request:03d}-{int(retry)}'
        if kind != 'native':
            image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
            if image is None or image.shape != (info.height, info.width, 3):
                raise ValueError('Invalid simulated input')
            ok, encoded = cv2.imencode('.png', perturb(image, info, kind))
            if not ok:
                raise ValueError('Unable to encode simulated effect')
            msg = CompressedImage(header=msg.header, format='png', data=encoded.tobytes())
        with (self.folder/(key+'.png')).open('xb') as stream:
            stream.write(raw)
        dump(self.folder/(key+'.json'), dict(request=self.request, retry=retry, effect=kind,
             profile=self.profile, camera=metadata(info), raw_sha256=sha256(raw).hexdigest(),
             applied_sha256=sha256(bytes(msg.data)).hexdigest()), exclusive=True)
        return msg, info


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', required=True, choices=('transient', 'persistent'))
    parser.add_argument('--warmup-roi', type=Path)
    parser.add_argument('--warmup-sha256')
    args = parser.parse_args()
    options = ['--serve-sim', '--native', '--record', '--debug-image']
    if args.warmup_roi or args.warmup_sha256:
        if not args.warmup_roi or not args.warmup_sha256:
            parser.error('Provide both warmup parameters')
        options.extend(['--warmup-roi', str(args.warmup_roi), '--warmup-sha256', args.warmup_sha256])
    main(options, camera_factory=partial(OpticalCamera, profile=args.scenario))
