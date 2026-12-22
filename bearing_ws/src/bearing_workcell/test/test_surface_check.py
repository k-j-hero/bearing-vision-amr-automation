"""Pipeline checks on varied copies of one bench photo. They say nothing about real scratches."""
from pathlib import Path

import cv2
import numpy as np
import pytest

pytest.importorskip('torch')            # not part of the ROS-only test environment
from bearing_workcell import surface_check as S  # noqa: E402
from bearing_workcell.ik_cell import CellError  # noqa: E402

PHOTO = cv2.imread(str(Path(__file__).parent/'data/belt_d435i.jpg'))


def varied(rng, mark=None):
    img = PHOTO.copy()
    if mark:                            # dark line across the near side of the shield, in photo pixels
        cv2.line(img, (978, 356), (988, 361), (60, 60, 60), mark, cv2.LINE_AA)
    img = np.roll(img, rng.integers(-6, 7, 2), (0, 1)).astype(float)
    return np.clip(img*rng.uniform(.96, 1.04)+rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8)


@pytest.fixture(scope='module')
def trained(tmp_path_factory):
    data, rng = tmp_path_factory.mktemp('data'), np.random.default_rng(1)
    for part, pieces, n, mark in (('train', 3, 8, None), ('limit', 2, 4, None),
                                  ('test_ok', 2, 4, None), ('test_ng', 2, 4, 4)):
        for piece in range(pieces):
            folder = data/part/f'{part}{piece}'
            folder.mkdir(parents=True)
            for i in range(n):
                cv2.imwrite(str(folder/f'{i}.png'), varied(rng, mark))
    S.train(data, data/'model.pt', 40)
    return data


def test_flat_bearing_is_a_centred_circle():
    flat = S.flatten(PHOTO)
    gray = cv2.cvtColor(flat, cv2.COLOR_BGR2GRAY)
    y, x = np.mgrid[:160, :160]-79.5
    r = np.hypot(x, y)/S.RIM
    assert gray[S.shield_mask()].std() < 12 and gray[r < .3].mean() < 60
    assert S.flatten(np.zeros_like(PHOTO)) is None
    with pytest.raises(CellError):
        S.flatten(np.roll(PHOTO, -250, axis=1))         # mid-belt light differs
    with pytest.raises(CellError, match='overexposed'):
        S.flatten(np.clip(PHOTO*1.6, 0, 255).astype(np.uint8))
    assert np.abs(S.flatten((PHOTO*.75).astype(np.uint8)).astype(int)-flat)[S.shield_mask()].mean() < 6
    large = cv2.resize(PHOTO, (1920, 1080), interpolation=cv2.INTER_CUBIC)
    assert np.abs(S.flatten(large).astype(int)-flat).mean() < 4


def test_drawn_mark_is_ng_and_normal_is_ok(trained):
    result = S.test(trained, trained/'model.pt', trained/'out')
    assert (result['ng_photos'], result['ok_photos']) == (8, 8)
    assert result['missed_ng'] == 0 and result['false_ng'] == 0
    assert len(list((trained/'out').glob('test_*.png'))) == 16
    assert S.Checker(trained/'model.pt').check(np.zeros_like(PHOTO)) == ('EMPTY', 0.)


def test_same_bearing_in_two_parts_is_refused(tmp_path):
    for part in ('train', 'test_ok'):
        (tmp_path/part/'07').mkdir(parents=True)
        cv2.imwrite(str(tmp_path/part/'07'/'0.png'), PHOTO)
    with pytest.raises(SystemExit, match='07'):
        S.photos(tmp_path)
