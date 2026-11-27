"""sensor_msgs/Image <-> numpy, without cv_bridge.

cv_bridge's Python half is a C extension compiled against the numpy of the ROS
build. On the DGX image that is Ubuntu's 1.26 and the pinned numpy matches, but
the day it does not, cv_bridge is the import that fails, and the node with it.
Plain numpy over the message buffer has no such coupling, and it is all these
nodes need: they read rgb8/bgr8/yuyv and write rgb8, mono8 and 32FC1.
"""

from __future__ import annotations

import io

import numpy as np

_CHANNELS = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}


def _rows(msg, bytes_per_row: int) -> np.ndarray:
    """The image bytes, row padding (msg.step > width*bpp) removed."""
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    return buf.reshape(msg.height, msg.step)[:, :bytes_per_row]


def _yuyv_to_rgb(yuyv: np.ndarray, uyvy: bool = False) -> np.ndarray:
    """Packed 4:2:2 -> RGB, BT.601 limited range (what UVC cameras send)."""
    h, w2 = yuyv.shape
    w = w2 // 2
    p = yuyv.reshape(h, w // 2, 4).astype(np.float32)
    if uyvy:
        u, y0, v, y1 = p[..., 0], p[..., 1], p[..., 2], p[..., 3]
    else:
        y0, u, y1, v = p[..., 0], p[..., 1], p[..., 2], p[..., 3]
    y = np.stack([y0, y1], axis=-1).reshape(h, w) - 16.0
    u = np.repeat(u, 2, axis=1) - 128.0
    v = np.repeat(v, 2, axis=1) - 128.0
    r = 1.164 * y + 1.596 * v
    g = 1.164 * y - 0.392 * u - 0.813 * v
    b = 1.164 * y + 2.017 * u
    return np.clip(np.stack([r, g, b], axis=-1), 0, 255).astype(np.uint8)


def image_msg_to_rgb(msg) -> np.ndarray:
    """Any of the encodings our cameras produce -> HxWx3 uint8 RGB (a copy)."""
    enc = msg.encoding.lower()
    if enc in ("yuyv", "yuv422_yuy2", "yuy2"):
        return _yuyv_to_rgb(_rows(msg, msg.width * 2))
    if enc in ("uyvy", "yuv422"):  # ROS's "yuv422" is UYVY
        return _yuyv_to_rgb(_rows(msg, msg.width * 2), uyvy=True)
    if enc not in _CHANNELS:
        raise ValueError(f"unsupported image encoding {msg.encoding!r}")
    ch = _CHANNELS[enc]
    a = _rows(msg, msg.width * ch).reshape(msg.height, msg.width, ch)
    if enc == "mono8":
        return np.repeat(a, 3, axis=2)
    if enc.startswith("bgr"):
        return np.ascontiguousarray(a[..., 2::-1])
    return np.ascontiguousarray(a[..., :3])


def compressed_msg_to_rgb(msg, max_width: int = 0) -> np.ndarray:
    """sensor_msgs/CompressedImage -> HxWx3 uint8 RGB.

    With max_width, a JPEG is decoded straight to a smaller size by libjpeg's
    DCT scaling (1/2, 1/4, 1/8) — a 2064x1552 frame wanted at 640 px decodes at
    1032x776 for about a quarter of the work — and then resized the rest of the
    way. A full-size decode followed by a resize does all the work for nothing.
    """
    from PIL import Image
    img = Image.open(io.BytesIO(bytes(msg.data)))
    if max_width and img.width > max_width:
        img.draft("RGB", (max_width, max(1, img.height * max_width // img.width)))
    rgb = np.asarray(img.convert("RGB"))
    return resize_rgb(rgb, max_width) if max_width else rgb


def resize_rgb(rgb: np.ndarray, width: int) -> np.ndarray:
    """Keep aspect; no-op when already that wide or narrower."""
    h, w = rgb.shape[:2]
    if w <= width:
        return rgb
    from PIL import Image
    height = max(1, round(h * width / w))
    return np.asarray(Image.fromarray(rgb).resize((width, height), Image.BILINEAR))


def _fill(msg, header, arr: np.ndarray, encoding: str, bytes_per_px: int) -> None:
    msg.header = header
    msg.height, msg.width = arr.shape[:2]
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = msg.width * bytes_per_px
    msg.data = np.ascontiguousarray(arr).tobytes()


def rgb_to_image_msg(rgb: np.ndarray, header):
    from sensor_msgs.msg import Image
    m = Image()
    _fill(m, header, rgb.astype(np.uint8), "rgb8", 3)
    return m


def rgb_to_jpeg_msg(rgb: np.ndarray, header, quality: int = 60):
    """sensor_msgs/CompressedImage, JPEG. Quality 60: the overlay's flat tints
    compress well, and this crosses a satellite link to the tablet."""
    import io
    from PIL import Image as PILImage
    from sensor_msgs.msg import CompressedImage
    buf = io.BytesIO()
    PILImage.fromarray(rgb.astype(np.uint8)).save(buf, format="JPEG", quality=quality)
    m = CompressedImage()
    m.header = header
    m.format = "jpeg"
    m.data = buf.getvalue()
    return m


def mono_to_image_msg(mono: np.ndarray, header):
    from sensor_msgs.msg import Image
    m = Image()
    _fill(m, header, mono.astype(np.uint8), "mono8", 1)
    return m


def float_to_image_msg(arr: np.ndarray, header):
    from sensor_msgs.msg import Image
    m = Image()
    _fill(m, header, arr.astype(np.float32), "32FC1", 4)
    return m


def float_image_from_msg(msg) -> np.ndarray:
    if msg.encoding != "32FC1":
        raise ValueError(f"expected 32FC1, got {msg.encoding}")
    buf = np.frombuffer(msg.data, dtype=np.float32 if not msg.is_bigendian else ">f4")
    return buf.reshape(msg.height, msg.step // 4)[:, :msg.width].astype(np.float32)
