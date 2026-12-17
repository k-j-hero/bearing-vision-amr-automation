"""A different camera capture must never be used as the original of a false accept."""
from hashlib import sha256
from pathlib import Path
from runpy import run_path

import cv2
import numpy as np
import pytest

from bearing_workcell.vision_matrix import intrinsics, variant


def test_reconstruction_checks_the_recorded_jpeg_before_inference(tmp_path):
    tool = Path(__file__).resolve().parents[1] / 'tools/diagnose_surface_misses.py'
    replay_input = run_path(str(tool))['replay_input']
    info = intrinsics()
    source = np.full((info.height, info.width, 3), 45, dtype=np.uint8)
    image = variant(source.copy(), info, '608ZZ', 0, 'fine_mark')
    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])
    assert ok
    row = dict(input='test.jpg', condition='fine_mark', sha256=sha256(jpeg.tobytes()).hexdigest())
    capture = tmp_path/'capture.png'
    assert cv2.imwrite(str(capture), source)
    original, decoded = replay_input(row, capture, info, '608ZZ', 0)
    np.testing.assert_array_equal(original, image)
    np.testing.assert_array_equal(decoded, cv2.imdecode(jpeg, cv2.IMREAD_COLOR))

    source[0:20, 0:20] = 240
    assert cv2.imwrite(str(capture), source)
    with pytest.raises(ValueError, match='Reconstructed JPEG SHA-256 differs'):
        replay_input(row, capture, info, '608ZZ', 0)
