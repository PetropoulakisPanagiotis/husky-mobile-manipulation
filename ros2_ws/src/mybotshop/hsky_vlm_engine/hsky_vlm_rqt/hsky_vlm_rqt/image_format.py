"""Validate ROS Image memory layout before passing pixels to Qt.

Works without ROS/Qt imports so it can be tested independently.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class DisplayImage:
    width: int
    height: int
    step: int
    qt_format: str
    swap_red_blue: bool
    raw: bytes


_ENCODING_MAP = {
    "rgb8": (3, "Format_RGB888", False),
    "bgr8": (3, "Format_RGB888", True),
    "rgba8": (4, "Format_RGBA8888", False),
    "bgra8": (4, "Format_RGBA8888", True),
    "mono8": (1, "Format_Grayscale8", False),
    "8UC1": (1, "Format_Grayscale8", False),
}
MAX_IMAGE_BYTES = 64 * 1024 * 1024


def prepare_image(message) -> DisplayImage:
    """Validate supported encodings, buffer size, and row stride.

    The return value contains a detached bytes copy to be consumed by QImage.
    """
    encoding = str(message.encoding)
    fmt = _ENCODING_MAP.get(encoding)
    if fmt is None:
        raise ValueError(
            "Image preview does not support encoding %r; expected rgb8, bgr8, "
            "rgba8, bgra8 or mono8" % encoding
        )

    channels, qt_format, swap = fmt
    width = int(message.width)
    height = int(message.height)
    step = int(message.step)
    if width < 1 or height < 1 or step < width * channels:
        raise ValueError("Invalid image dimensions or row stride")
    expected_length = height * step
    if expected_length > MAX_IMAGE_BYTES:
        raise ValueError("Image is too large for GUI preview (64 MiB limit)")
    raw = bytes(message.data)
    if len(raw) < expected_length:
        raise ValueError("Image data shorter than height * step")
    if int(message.is_bigendian) not in (0, 1):
        raise ValueError("Invalid ROS image endianness flag")
    # 8-bit formats are endian-independent. Qt gets a deep copy below.
    return DisplayImage(width, height, step, qt_format, swap, raw[:expected_length])
