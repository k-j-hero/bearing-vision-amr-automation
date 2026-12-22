"""One-class check of the bearing shield: learn normal photos, flag what looks different.

Reworked from the oneclass_cpu exercise (small CPU autoencoder, normal residual, heat map).
Added for the belt: the bearing is found and turned into a flat circle, only the shield counts,
and each photo gets a score with OK or NG. Not connected to /cell/inspect.

DATA/train        normal bearings to learn from
DATA/limit        other normal bearings. They set the pass limit
DATA/test_ok, DATA/test_ng    bearings used in neither. They give the result
One subfolder per bearing, named by its number.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from .ik_cell import Camera, CellError, find_ring

SIZE = 160
RIM = 70                                # px radius of the outer edge after flattening
SHIELD = (.61, .72)                     # flat part of the shield, as a share of that radius
LEVEL = 170                             # common shield brightness
PARTS = ('train', 'limit', 'test_ok', 'test_ng')
PICK_U = (930, 1030)                    # near the pick stop. Mid-belt the shield is overexposed


def flatten(img):
    """Bearing top face as a circle of fixed size, image up kept up. None for an empty belt.

    Photos larger than 1280x720 keep their detail: only the search uses the small copy.
    """
    small = img if img.shape[:2] == (720, 1280) else cv2.resize(img, (1280, 720), interpolation=cv2.INTER_AREA)
    ring = find_ring(small)
    if ring is None:
        return None
    if not PICK_U[0] <= ring[0] <= PICK_U[1]:
        raise CellError('JIG_GRASP_FAIL', f'Bearing at u={ring[0]:.0f}, inspect only at the pick stop')
    k = img.shape[1]/1280
    x0, y0 = int(ring[0])-70, int(ring[1])-70
    gray = cv2.GaussianBlur(cv2.cvtColor(small[y0:y0+140, x0:x0+140], cv2.COLOR_BGR2GRAY), (5, 5), 0)
    outline = max(cv2.findContours(cv2.threshold(gray, 75, 255, cv2.THRESH_BINARY)[1], cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
    (x, y), axes, angle = cv2.fitEllipse(cv2.convexHull(outline))
    if not .65 < min(axes)/max(axes) or not 70 < max(axes) < 115:
        raise CellError('VIS_GLARE_FAIL', 'Bearing outline is not a clean ellipse')
    c, s = np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))
    turn = np.array([[c, -s], [s, c]])
    back = turn @ np.diag(np.array(axes)/2/RIM) @ turn.T*k      # flat -> photo, without rotation
    centre = (np.array([x+x0, y+y0])+.5)*k-.5
    m = np.column_stack([back, centre-back @ np.full(2, SIZE/2-.5)])
    flat = cv2.warpAffine(img, m, (SIZE, SIZE), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
    shield = flat[shield_mask()]
    if np.mean(shield.max(1) >= 250) > .02:
        raise CellError('VIS_GLARE_FAIL', 'Shield is overexposed, marks would be hidden')
    # Same shield brightness in every photo, so a shadow over the whole part is not a mark.
    return np.clip(flat*(LEVEL/max(1., np.median(shield))), 0, 255).astype(np.uint8)


def shield_mask():
    y, x = np.mgrid[:SIZE, :SIZE]-(SIZE/2-.5)
    r = np.hypot(x, y)/RIM
    return (r > SHIELD[0]) & (r < SHIELD[1])


class Autoencoder(nn.Module):
    """Squeezes a normal bearing into few numbers and draws it again."""
    def __init__(self):
        super().__init__()
        layers = []
        for a, b in ((3, 12), (12, 24), (24, 32), (32, 12)):
            layers += [nn.Conv2d(a, b, 3, stride=2, padding=1), nn.ReLU()]
        for a, b in ((12, 32), (32, 24), (24, 12), (12, 8)):
            layers += [nn.Upsample(scale_factor=2, mode='bilinear', align_corners=False),
                       nn.Conv2d(a, b, 3, padding=1), nn.ReLU()]
        self.net = nn.Sequential(*layers, nn.Conv2d(8, 3, 1), nn.Sigmoid())

    def forward(self, x):
        return self.net(x)


def tensor(flat):
    return torch.from_numpy(flat.astype(np.float32)/255).permute(2, 0, 1)


class Checker:
    def __init__(self, path):
        d = torch.load(path, map_location='cpu', weights_only=True)
        self.model = Autoencoder().eval()
        self.model.load_state_dict(d['weights'])
        self.usual, self.limit, self.mask = d['usual'], d['limit'], torch.from_numpy(shield_mask())

    @torch.inference_mode()
    def difference(self, flat):
        x = tensor(flat)[None]
        d = (x-self.model(x)-self.usual).abs().mean(1, keepdim=True)
        return F.avg_pool2d(d, 3, 1, 1, count_include_pad=False)[0, 0]

    def score(self, flat):
        """Mean of the worst 1 % of the shield, so one local mark is enough."""
        d = self.difference(flat)[self.mask]
        return float(d.topk(max(1, len(d)//100)).values.mean())

    def check(self, img):
        """('OK' | 'NG' | 'EMPTY', score) for one belt photo."""
        flat = flatten(img)
        if flat is None:
            return 'EMPTY', 0.
        value = self.score(flat)
        return ('NG' if value > self.limit else 'OK'), value


def photos(data):
    """{part: [(bearing, path)]}. A bearing may be in one part only."""
    found, owner = {}, {}
    for part in PARTS:
        found[part] = []
        for f in sorted((Path(data)/part).glob('*/*')):
            if f.suffix.lower() in ('.png', '.jpg', '.jpeg', '.bmp'):
                piece = f.parent.name
                if owner.setdefault(piece, part) != part:
                    raise SystemExit(f'Bearing {piece} is in both {owner[piece]} and {part}')
                found[part].append((piece, f))
    return found


def load(items):
    out = []
    for piece, f in items:
        img = cv2.imread(str(f))
        if img is None:
            raise SystemExit(f'Cannot read {f}')
        try:
            flat = flatten(img)
        except CellError as exc:
            raise SystemExit(f'{f}: {exc}') from exc
        if flat is None:
            raise SystemExit(f'No bearing in {f}')
        out.append(flat)
    return out


def train(data, model_path, epochs, seed=42):
    found = photos(data)
    counts = {p: len({b for b, _ in found[p]}) for p in PARTS}
    if counts['train'] < 3 or counts['limit'] < 2:
        raise SystemExit(f'Need 3 bearings in train and 2 in limit, got {counts}')
    torch.manual_seed(seed)
    x = torch.stack([tensor(f) for f in load(found['train'])])
    held = load(found['limit'])
    model, mask = Autoencoder(), torch.from_numpy(shield_mask())
    weight = .1+.9*mask.float()                 # the shield matters most
    adam = torch.optim.Adam(model.parameters(), lr=.002)
    for epoch in range(epochs):
        model.train()
        total = 0.
        for pick in torch.randperm(len(x)).split(8):
            batch = x[pick]
            shift = tuple(torch.randint(-1, 2, (2,)).tolist())      # centring error of a pixel
            batch = torch.roll(batch, shift, (2, 3))*(1+.06*(torch.rand(len(batch), 1, 1, 1)-.5))
            batch = batch.clamp(0, 1)
            loss = ((model(batch+.025*torch.randn_like(batch))-batch).abs()*weight).mean()
            adam.zero_grad()
            loss.backward()
            adam.step()
            total += loss.item()*len(pick)
        if epoch % 10 == 9 or epoch == epochs-1:
            print(f'epoch {epoch+1}/{epochs} loss {total/len(x):.4f}', flush=True)
    model.eval()
    with torch.inference_mode():
        usual = sum((b-model(b)).sum(0) for b in x.split(8))/len(x)
    Path(model_path).parent.mkdir(parents=True, exist_ok=True)
    save = dict(weights=model.state_dict(), usual=usual, limit=0.)
    torch.save(save, model_path)
    checker = Checker(model_path)
    scores = [checker.score(f) for f in held]
    # Some room above the worst unseen normal photo. Never tuned on the test bearings.
    save['limit'] = 1.15*max(scores)
    torch.save(save, model_path)
    print(f"normal scores on other bearings {min(scores):.4f} to {max(scores):.4f}, limit {save['limit']:.4f}")


def test(data, model_path, out):
    checker, found, rows = Checker(model_path), photos(data), []
    Path(out).mkdir(parents=True, exist_ok=True)
    for part in ('test_ok', 'test_ng'):
        for (piece, f), flat in zip(found[part], load(found[part])):
            value = checker.score(flat)
            answer = 'NG' if value > checker.limit else 'OK'
            rows.append(dict(photo=str(f.relative_to(data)), bearing=piece, truth=part[-2:].upper(), answer=answer,
                             score=round(value, 4)))
            heat = checker.difference(flat).masked_fill(~checker.mask, 0)/(2*checker.limit)
            heat = cv2.applyColorMap((heat.clamp(0, 1).numpy()*255).astype(np.uint8), cv2.COLORMAP_JET)
            view = cv2.resize(np.hstack([flat, cv2.addWeighted(flat, .5, heat, .5, 0)]), None, fx=3, fy=3)
            cv2.putText(view, f'{part[-2:].upper()} -> {answer} {value:.3f}', (8, 24), 0, .7, (0, 255, 255), 2)
            cv2.imwrite(str(Path(out)/f'{part}_{piece}_{f.stem}.png'), view)
    ng, ok = ([r for r in rows if r['truth'] == t] for t in ('NG', 'OK'))
    missed, false = [r for r in ng if r['answer'] == 'OK'], [r for r in ok if r['answer'] == 'NG']
    result = dict(limit=checker.limit, ng_photos=len(ng), missed_ng=len(missed), ok_photos=len(ok),
                  false_ng=len(false), ng_bearings=len({r['bearing'] for r in ng}),
                  ok_bearings=len({r['bearing'] for r in ok}), photos=rows)
    (Path(out)/'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
    print(f"NG missed {len(missed)}/{len(ng)} | normal rejected {len(false)}/{len(ok)} | {out}")
    return result


def capture(camera, folder):
    """One photo per Enter. The camera must be free: stop the preview program first."""
    cam = Camera(camera)
    folder.mkdir(parents=True, exist_ok=True)
    n = len(list(folder.glob('*.png')))
    while input(f'{folder.name}: {n} photos. Turn the bearing, Enter = photo, q = end > ').strip() != 'q':
        img = cam.read()
        try:
            flat = flatten(img)
        except CellError as exc:
            print('Not saved.', exc)
            continue
        if flat is None:
            print('Not saved. No bearing found')
            continue
        cv2.imwrite(str(folder/f'{n:03d}.png'), img)
        n += 1
        print('Saved')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('capture')
    c.add_argument('camera', help='Team camera settings JSON')
    c.add_argument('folder', type=Path, help='DATA/train/BEARING and so on')
    t = sub.add_parser('train')
    t.add_argument('data', type=Path)
    t.add_argument('model', type=Path)
    t.add_argument('--epochs', type=int, default=60)
    e = sub.add_parser('test')
    e.add_argument('data', type=Path)
    e.add_argument('model', type=Path)
    e.add_argument('out', type=Path)
    a = ap.parse_args(argv)
    if a.cmd == 'capture':
        return capture(a.camera, a.folder)
    if a.cmd == 'train':
        return train(a.data, a.model, a.epochs)
    test(a.data, a.model, a.out)


if __name__ == '__main__':
    main()
