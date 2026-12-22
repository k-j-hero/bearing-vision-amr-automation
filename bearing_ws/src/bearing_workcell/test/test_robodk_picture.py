import pytest

from bearing_workcell import robodk_picture as picture


@pytest.mark.parametrize('size', [(2420, 1586), (1370, 1626), (2740, 1672), (900, 600)])
def test_crop_is_wide_and_stays_between_the_bars(size):
    x, y, w, h = picture.crop(*size)
    assert w/h == pytest.approx(16/9, rel=.01)
    assert x >= 0 and x+w <= size[0]
    assert y >= size[1]*picture.TOP-1 and y+h <= size[1]*(1-picture.BOTTOM)+1


def test_arranged_window_loses_almost_no_width():
    assert picture.crop(int(1500*picture.WINDOW), 1500)[2] > .97*int(1500*picture.WINDOW)


def test_save_replaces_the_picture(tmp_path):
    target = tmp_path/'robodk.jpg'
    for data in (b'one', b'two'):
        picture.save(target, data)
    assert target.read_bytes() == b'two' and [p.name for p in tmp_path.iterdir()] == ['robodk.jpg']


@pytest.mark.parametrize('args', [['a.png'], ['/no/such/folder/a.jpg'], ['a.jpg', '--period', '0']])
def test_bad_options_are_refused(args):
    with pytest.raises(SystemExit):
        picture.main(args)
