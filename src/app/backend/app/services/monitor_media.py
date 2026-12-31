import struct
import zlib
from base64 import b64encode
from math import atan2, isfinite


def image_type(data: bytes) -> str | None:
    if data.startswith(b"\xff\xd8\xff"):
        return "image/jpeg"
    if data.startswith(b"\x89PNG\r\n\x1a\n"):
        return "image/png"
    return None


def yaw(orientation) -> float | None:
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    norm = x*x + y*y + z*z + w*w
    if not isfinite(norm) or norm == 0:
        return None
    return atan2(2 * (w*z + x*y), norm - 2 * (y*y + z*z))


def _png_chunk(kind: bytes, contents: bytes) -> bytes:
    return (
        struct.pack(">I", len(contents)) + kind + contents
        + struct.pack(">I", zlib.crc32(kind + contents))
    )


def occupancy_map(message) -> dict | None:
    """ROS 격자의 0번째 행이 아래로 오도록 회색조 PNG를 만든다."""
    info = message.info
    width, height = info.width, info.height
    origin = info.origin.position
    angle = yaw(info.origin.orientation)
    if (
        not width or not height or width * height > 4_000_000
        or len(message.data) != width * height
        or not all(isfinite(value) for value in (origin.x, origin.y, info.resolution))
        or info.resolution <= 0 or angle is None
    ):
        return None

    pixels = bytes(120 if value < 0 else round(242 - min(value, 100) * 2.15) for value in message.data)
    scanlines = b"".join(
        b"\x00" + pixels[row * width:(row + 1) * width]
        for row in range(height - 1, -1, -1)
    )
    png = b"".join((
        b"\x89PNG\r\n\x1a\n",
        _png_chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)),
        _png_chunk(b"IDAT", zlib.compress(scanlines)),
        _png_chunk(b"IEND", b""),
    ))
    return {
        "width": width,
        "height": height,
        "resolution": info.resolution,
        "originX": origin.x,
        "originY": origin.y,
        "originYaw": angle,
        "frame": message.header.frame_id.lstrip("/"),
        "image": "data:image/png;base64," + b64encode(png).decode("ascii"),
    }
