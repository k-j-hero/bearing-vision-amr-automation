"""Second opinion on centred simulated rings. Never grants a new approval."""
import cv2
import numpy as np

from .settings import BENCH, CFG


# Simulated native captures only. One third and one half of the nominal
# marker score (0.663) provide separate trigger and recovery thresholds.
FOCUS_HOLD = .22
FOCUS_RECOVERY = .33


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
