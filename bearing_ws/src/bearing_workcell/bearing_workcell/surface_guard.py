"""Second opinion on centred simulated rings. Never grants a new approval."""
import cv2
import numpy as np

from .settings import BENCH, CFG


# Simulated native captures only. One third and one half of the nominal
# marker score (0.663) provide separate trigger and recovery thresholds.
FOCUS_HOLD = .22
FOCUS_RECOVERY = .33
# Native simulated rim. Separate thresholds for the initial and recovery frames.
RIM_HOLD = .30
RIM_RECOVERY = .34
SURFACE_RMS_LIMIT = 6.5


def optical_profile(native):
    profile = CFG['system']
    return native and profile['mode'] == 'sim' and profile['exp_tag'] == 'dev_test'


def marker_focus(image, box):
    """Contrast-normalised step size on the current marker, using original pixels."""
    x, y, width, height = box
    if min(x, y) < 0 or min(width, height) < 2 or (
            x + width > image.shape[1] or y + height > image.shape[0]):
        return 0.
    patch = cv2.cvtColor(image[y:y+height, x:x+width], cv2.COLOR_BGR2GRAY).astype(np.float32)
    low, high = np.percentile(patch, (10, 90))
    if high - low < 1:
        return 0.
    steps = np.concatenate([np.abs(np.diff(patch, axis=k)).ravel() for k in (0, 1)])
    steps /= high - low
    edges = steps[steps > .05]
    return float(np.sum(edges*edges) / np.sum(edges)) if edges.size else 0.


def rim_focus(gray, centre, radius):
    """Measure the sharpest step relative to total contrast across the outer rim.

    Sample the original greyscale patch before subpixel centring. The median
    tolerates local marks. Require at least half the rays to see an edge.
    """
    a, b = centre
    if not np.isfinite([a, b, radius]).all() or radius <= 5:
        return 0.
    angles = np.arange(64, dtype=np.float32)[:, None] * (2*np.pi/64)
    radii = radius + np.arange(-5, 6, dtype=np.float32)
    x = a + radii*np.cos(angles)
    y = b + radii*np.sin(angles)
    if x.min() < 0 or y.min() < 0 or x.max() > gray.shape[1]-1 or y.max() > gray.shape[0]-1:
        return 0.
    rays = cv2.remap(gray.astype(np.float32), x, y, cv2.INTER_LINEAR)
    valid = np.ptp(rays, axis=1) > 10
    if valid.sum() < len(angles)//2:
        return 0.
    deltas = np.abs(np.diff(rays[valid], axis=1))
    return float(np.median(deltas.max(axis=1) / deltas.sum(axis=1)))


def focus_pair_error(first, second, centre, radius):
    """Compare simulated surfaces in sensor pixels without aligning away movement.

    Fit a blur strength on the outer edge, then score a separate surface band.
    A low residual cannot prove two visually identical parts are the same item.
    """
    if (first.shape != second.shape or not np.isfinite([*centre, radius]).all()
            or radius <= 5 or radius > min(first.shape[:2])/2):
        return None
    u, v = np.rint(centre).astype(int)
    h = int(np.ceil(radius)) + 9
    if min(u, v, first.shape[1]-u-1, first.shape[0]-v-1) < h:
        return None
    y, x = np.ogrid[-h:h+1, -h:h+1]
    radial = np.hypot(x+u-centre[0], y+v-centre[1])/radius
    rim = (radial > .78) & (radial < 1.22)
    surface = (radial > .47) & (radial < .89)
    box = np.s_[v-h:v+h+1, u-h:u+h+1]
    original = first[box]
    def score(blurred):
        error = cv2.absdiff(original, blurred).max(axis=2)
        rms = np.sqrt(np.mean(np.square(error[surface], dtype=np.float64)))
        return float(error[rim].mean()), float(rms)

    scores = [score(second[box])]
    for sigma in (.6, .9, 1.2, 1.5, 1.8, 2.1, 2.4, 2.7):
        scores.append(score(cv2.GaussianBlur(second[box], (0, 0), sigma)))
    for kernel in ((7, 1), (1, 7)):
        scores.append(score(cv2.blur(second[box], kernel)))
    return min(scores)[1]


def reflection(roi, gray, radius, band, trace):
    """Find a uniform, coloured highlight with no separate bright mark."""
    high = np.percentile(gray[band], 80)
    bright = band & (gray > 1.05*high) & (gray < BENCH['inspection']['saturated_value'])
    pixels = np.count_nonzero(band)
    if np.count_nonzero(bright) < .04*pixels:
        return False
    # A broad reflection forms a plateau even after subpixel centring.
    hist = np.bincount(gray[bright], minlength=256)
    level = np.argmax(np.convolve(hist, np.ones(5), mode='same'))
    flat = bright & (np.abs(gray.astype(np.int16) - int(level)) <= 2)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(flat.astype(np.uint8))
    if count <= 1:
        return False
    index = 1 + stats[1:, cv2.CC_STAT_AREA].argmax()
    area = stats[index, cv2.CC_STAT_AREA]
    if area < .04*pixels:
        return False
    patch = labels == index
    points = cv2.findNonZero(patch.astype(np.uint8))
    _, sides, _ = cv2.minAreaRect(points)
    short, long = sorted(side + 1 for side in sides)
    chroma = np.median(np.ptp(roi[patch], axis=1))
    if long < .5*radius or short < .15*long or area < .55*short*long or chroma < 6:
        return False
    # Exclude the interpolated fringe when looking for a second bright region.
    fringe = cv2.dilate(patch.astype(np.uint8), np.ones((5, 5), np.uint8))
    stronger = np.count_nonzero(band & (gray > level*1.15)) / pixels
    separate = np.count_nonzero(band & (fringe == 0) & (gray > high*1.10)) / pixels
    trace['reflection_evidence'] = dict(area_fraction=float(area/pixels), chroma=float(chroma),
                                        level=int(level), stronger_fraction=stronger,
                                        separate_fraction=separate)
    return stronger <= .01 and separate < .01


def angular_mark(gray, distance, angle, radius, trace):
    """Require both angular contrast and a coherent patch away from bore and rim."""
    band = (distance > .45) & (distance < .88)
    base = (distance > .41) & (distance < .96)
    blur = cv2.GaussianBlur(gray, (3, 3), .85)
    sectors = np.floor((np.pi + angle[band])*18/np.pi).astype(int) % 36
    maxima = np.zeros(36)
    np.maximum.at(maxima, sectors, blur[band])
    # Centre an eleven-sector window around the peak, including across 0 degrees.
    ordered = np.roll(maxima, 5 - maxima.argmax())
    typical = np.percentile(ordered[11:], 90)
    ref = np.percentile(gray[base], 80)
    if min(typical, ref) <= 0 or not band.any():
        return False
    angular = np.mean(np.sort(ordered[:11])[-3:]) / typical
    peak = np.percentile(gray[band], 99) / ref
    trace['surface_evidence'] = dict(angular_ratio=float(angular), peak_ratio=float(peak))
    if angular < 1.07 or peak < 1.10:
        return False
    support = band & (blur > 1.05*typical)
    _, _, stats, _ = cv2.connectedComponentsWithStats(support.astype(np.uint8))
    return any(max(width, height) >= .2*radius and area >= .01*band.sum()
               for width, height, area in stats[1:, 2:5])


def guard_surface(part, roi, verdict, native, trace):
    if not optical_profile(native):
        return verdict
    spec = '608ZZ' if part == 'DUMMY_608' else part
    size = len(roi)
    radius = size * BENCH['bearings'][spec][1] / (2*BENCH['inspection']['roi_m'])
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    y, x = np.indices(gray.shape) - (size-1)/2
    distance = np.hypot(x, y)/radius
    band = (distance >= .4) & (distance <= .93)
    if not band.any():
        return verdict
    trace.update(proposed_verdict=verdict, proposed_method=trace.get('surface_method'))
    if reflection(roi, gray, radius, band, trace):
        trace['hold_reason'] = 'reflection_uncertain'
        return 'NONE'
    if verdict == 'OK' and angular_mark(gray, distance, np.arctan2(y, x), radius, trace):
        trace['surface_method'] = 'sim_angular_mark'
        return 'NG'
    return verdict
