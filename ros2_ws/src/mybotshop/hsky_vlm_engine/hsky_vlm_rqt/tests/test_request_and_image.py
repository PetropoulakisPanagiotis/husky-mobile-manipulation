import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).parents[1]))

import pytest

from hsky_vlm_rqt.image_format import prepare_image, MAX_IMAGE_BYTES
from hsky_vlm_rqt.validation import RequestValidationError, validate_request


def test_valid_request():
    assert validate_request(' /hsky_vlm_camera/describe_image ', '  What is visible?  ') == (
        '/hsky_vlm_camera/describe_image', 'What is visible?'
    )


@pytest.mark.parametrize('service,prompt', [
    ('relative/name', 'What?'), ('/broken//name', 'What?'),
    ('/hsky_vlm_camera/describe_image', ' '),
    ('/hsky_vlm_camera/describe_image', 'x' * 4097),
])
def test_bad_requests(service, prompt):
    with pytest.raises(RequestValidationError):
        validate_request(service, prompt)


def ros_image(encoding='rgb8', width=2, height=2, step=6, data=b'\xff' * 12):
    return SimpleNamespace(
        encoding=encoding, width=width, height=height, step=step,
        data=data, is_bigendian=0,
    )


def test_rgb_image():
    result = prepare_image(ros_image())
    assert result.qt_format == 'Format_RGB888'
    assert result.raw == b'\xff' * 12
    assert not result.swap_red_blue


def test_bgr_image():
    result = prepare_image(ros_image(encoding='bgr8'))
    assert result.swap_red_blue


def test_padded_rows():
    result = prepare_image(ros_image(step=8, data=b'\x00' * 16))
    assert result.step == 8
    assert len(result.raw) == 16


def test_bad_encoding():
    with pytest.raises(ValueError, match='encoding'):
        prepare_image(ros_image(encoding='16UC1'))


def test_short_buffer():
    with pytest.raises(ValueError, match='shorter'):
        prepare_image(ros_image(data=b'\x00'))


def test_bad_step():
    with pytest.raises(ValueError, match='stride'):
        prepare_image(ros_image(step=2, data=b'\x00' * 12))


def test_too_large():
    with pytest.raises(ValueError, match='too large'):
        prepare_image(ros_image(width=8192, height=8192, step=8192 * 3, data=b''))
