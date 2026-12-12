"""Stop-zone glare measurements on synthetic, native-resolution images."""
from types import SimpleNamespace

import numpy as np
import pytest

from bearing_workcell.inspection import measure_ring
from bearing_workcell.settings import BENCH, OFFSETS, VISION, resolution


def scene(part, offset_px=(0, 0)):
    width, height = resolution(False)
    origin = np.array([width // 2, height // 2])
    scale = 2000.
    x, y, _ = OFFSETS['conveyor_pick_zone']
    camera = SimpleNamespace(
        scale_at=lambda xyz: scale,
        project=lambda xyz: origin,
        intersect=lambda px, plane: np.array([x, y, plane]) + np.r_[(px-origin)/scale, 0.],
    )
    cx, cy = origin + offset_px
    rows, cols = np.ogrid[:height, :width]
    radius = np.hypot(rows-cy, cols-cx) / scale
    inner, outer = BENCH['bearings'][part][:2]
    disk = radius <= outer/2
    material = disk & (radius >= inner/2)
    image = np.full((height, width, 3), 14, np.uint8)
    image[material] = 65
    quadrant = material & (rows >= cy) & (cols >= cx)
    return image, camera, disk, quadrant


@pytest.mark.parametrize('part', ['606ZZ', '607ZZ', '608ZZ'])
@pytest.mark.parametrize('offset_px', [(0, 0), (4, 3)])
def test_saturated_quadrant_uses_fitted_disk_and_blocks_inference(part, offset_px):
    image, camera, disk, quadrant = scene(part, offset_px)
    original, crop = measure_ring(image, camera)
    assert original.part_type == part and crop is not None
    image[quadrant] = 255
    trace = {}
    result, crop = measure_ring(image, camera, trace)
    assert result.glare_pixel_ratio == pytest.approx(quadrant.sum()/disk.sum())
    assert result.glare_pixel_ratio > VISION['glare_threshold']
    assert (result.part_type, result.verdict, result.fail_code) == ('UNKNOWN', 'NONE', 'VIS_GLARE_FAIL')
    assert trace['hold_reason'] == 'glare' and crop is None
    assert (result.pick_x_m, result.pick_y_m, result.pick_z_m) == (0., 0., 0.)


def test_glare_threshold_is_strict_and_uses_unrounded_ratio(monkeypatch):
    image, camera, disk, quadrant = scene('606ZZ')
    image[quadrant] = 255
    ratio = quadrant.sum()/disk.sum()
    monkeypatch.setitem(VISION, 'glare_threshold', ratio)
    result, crop = measure_ring(image, camera)
    assert result.fail_code == 'NONE' and crop is not None
    monkeypatch.setitem(VISION, 'glare_threshold', np.nextafter(ratio, 0.))
    result, crop = measure_ring(image, camera)
    assert result.fail_code == 'VIS_GLARE_FAIL' and crop is None


@pytest.mark.parametrize('condition', ['occluded', 'washed_out', 'hidden_bore', 'full_glare'])
def test_incomplete_geometry_is_not_an_empty_belt(condition):
    image, camera, disk, quadrant = scene('606ZZ')
    if condition == 'occluded':
        image[quadrant] = 14
    elif condition == 'washed_out':
        image[disk] = 14
        image[quadrant] = 255
    elif condition == 'hidden_bore':
        image[disk & (image[..., 0] == 14)] = 255
    else:
        image[:] = 255
    trace = {}
    result, crop = measure_ring(image, camera, trace)
    assert (result.part_type, result.verdict, result.fail_code) == ('UNKNOWN', 'NONE', 'VIS_GLARE_FAIL')
    assert crop is None
    assert trace['hold_reason'] == ('glare' if condition == 'full_glare' else 'geometry_uncertain')


def test_isolated_hot_pixel_on_empty_belt_is_not_a_ring():
    image, camera, disk, _ = scene('607ZZ')
    image[disk] = 14
    height, width = image.shape[:2]
    image[height//2, width//2] = 255
    result, crop = measure_ring(image, camera)
    assert (result.part_type, result.verdict, result.fail_code) == ('UNKNOWN', 'NONE', 'NONE')
    assert crop is None
