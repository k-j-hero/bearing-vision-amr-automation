"""Independent oblique cylinder projections, including non-catalogue diameters."""
import cv2
import numpy as np
import pytest

from bearing_workcell import inspection
from bearing_workcell.calibration import Calibration
from bearing_workcell.settings import OFFSETS, resolution


def render(od_mm, height_mm, camera_xy, intensity=104, native=True):
    """Rasterize the two circular ends independently of the outline fitting model."""
    width, height = resolution(not native)
    x, y, z = OFFSETS['conveyor_pick_zone']
    origin = np.array([*camera_xy, .54])
    rotation = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
    k = np.array([[.73*width, 0., width/2], [0., .72*width, height/2], [0., 0., 1.]])
    pose = Calibration(k, np.array([-.08, .02, .001, -.001, .0]),
                       cv2.Rodrigues(rotation)[0], -rotation @ origin[:, None], rotation, origin, 0.)
    t = np.arange(256)*np.pi/128
    centre = np.array([x+.0002, y-.0004, z])
    rim = np.column_stack((np.cos(t), np.sin(t), np.zeros_like(t)))*od_mm/2000
    lower, upper = pose.project(centre+rim), pose.project(centre+rim+[0., 0., height_mm/1000])
    middle = pose.project(centre+[0., 0., height_mm/2000])
    corner = np.rint(middle).astype(int)-48
    samples = 16
    patch = np.full((96*samples, 96*samples), 14, np.uint8)
    hull = cv2.convexHull(np.rint((np.vstack((lower, upper))-corner+.5)*samples).astype(np.int32))
    cv2.fillConvexPoly(patch, hull, intensity)
    cv2.circle(patch, tuple(np.rint((middle-corner+.5)*samples).astype(int)), 4*samples, 14, -1)
    image = np.full((height, width, 3), 14, np.uint8)
    u, v = corner
    image[v:v+96, u:u+96] = cv2.resize(patch, (96, 96), interpolation=cv2.INTER_AREA)[..., None]
    return image, pose


@pytest.mark.parametrize('od_mm,height_mm,spec', [
    (16.7, 5.9, '606ZZ'), (17.5, 5.9, '606ZZ'), (18.4, 5.9, '607ZZ'),
    (20.0, 5.9, '607ZZ'), (20.8, 6.9, '608ZZ'), (22.2, 6.9, '608ZZ'),
])
@pytest.mark.parametrize('camera_xy', [(.09, .135), (.235, .095)])
def test_projection_recovers_non_catalogue_diameter(od_mm, height_mm, spec, camera_xy):
    image, pose = render(od_mm, height_mm, camera_xy)
    trace = {}
    result, _ = inspection.measure_ring(image, pose, trace)
    assert result.part_type == spec
    assert trace['diameter_method'] == 'cylinder'
    assert trace['measured_od_mm'] == pytest.approx(od_mm, abs=.12)


@pytest.mark.parametrize('intensity', [55, 110, 190])
def test_refinement_preserves_pick_position_and_classifier_crop(monkeypatch, intensity):
    image, pose = render(21.9, 6.9, (.09, .135), intensity)
    current, fallback = {}, {}
    result, crop = inspection.measure_ring(image, pose, current)
    monkeypatch.setattr(inspection, '_silhouette_diameter', lambda *args: None)
    old, old_crop = inspection.measure_ring(image, pose, fallback)
    assert fallback['diameter_method'] == 'ellipse'
    assert current['ellipse_od_mm'] == fallback['measured_od_mm']
    assert current['measured_od_mm'] == pytest.approx(21.9, abs=.12)
    assert result == old and result.part_type == '608ZZ'
    np.testing.assert_array_equal(crop, old_crop)


def test_reduced_resolution_retains_legacy_measurement():
    image, pose = render(21.9, 6.9, (.09, .135), native=False)
    trace = {}
    result, _ = inspection.measure_ring(image, pose, trace)
    assert result.part_type == '608ZZ'
    assert trace['diameter_method'] == 'ellipse'
    assert trace['measured_od_mm'] == trace['ellipse_od_mm']


@pytest.mark.parametrize('cutoff', [17.9, 20.4])
@pytest.mark.parametrize('method,width', [('cylinder', .10), ('ellipse', .40)])
@pytest.mark.parametrize('side', [-1, 1])
def test_guard_is_inclusive_without_changing_catalogue(cutoff, method, width, side):
    trace = dict(diameter_method=method, measured_od_mm=cutoff+width*side)
    assert inspection.near_diameter_cutoff(trace)
    assert trace['diameter_guard_mm'] == pytest.approx(width)
    trace['measured_od_mm'] += .001*side
    assert not inspection.near_diameter_cutoff(trace)
    assert inspection.classify_outer_diameter(cutoff/1000) == '607ZZ'


def test_fit_declines_flat_border_and_unrepresentative_shape():
    image, pose = render(21.9, 6.9, (.09, .135))
    contour = np.int32([[5, 5], [50, 5], [50, 35], [5, 35]]).reshape(-1, 1, 2)
    gray = np.zeros_like(image[:60, :60, 0])
    for intensity in (0, 120):
        cv2.fillPoly(gray, [contour], intensity)
        assert inspection._silhouette_diameter(gray, contour, pose, (320, 520), .06345, 1950) is None
