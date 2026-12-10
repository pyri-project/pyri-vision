"""Image data for the vision dialogs: com.robotraconteur.image.CompressedImage values and data URLs"""

import base64

import numpy as np

COMPRESSED_IMAGE = "com.robotraconteur.image.CompressedImage"
# com.robotraconteur.image.ImageEncoding.compressed: the data is a PNG or JPEG file
ENCODING_COMPRESSED = 0x6000

_MIME = {"png": "image/png", "jpeg": "image/jpeg"}


def image_format(data) -> str:
    """ "png", "jpeg" or "" for the bytes of an image file"""
    b = np.asarray(data, dtype=np.uint8)[:8].tobytes()
    if b.startswith(b"\x89PNG\r\n\x1a\n"):
        return "png"
    if b.startswith(b"\xff\xd8\xff"):
        return "jpeg"
    return ""


def bytes_data_url(data, fmt: str = "") -> str:
    """A data: URL of the bytes of a PNG or JPEG file. Raises ValueError if they are neither"""
    fmt = fmt or image_format(data)
    if fmt not in _MIME:
        raise ValueError("The image is not a PNG or JPEG image")
    return f"data:{_MIME[fmt]};base64," + base64.b64encode(np.asarray(data, dtype=np.uint8).tobytes()).decode("ascii")


def compressed_image_data_url(img) -> str:
    """A data: URL of a CompressedImage"""
    return bytes_data_url(img.data)


def data_url_bytes(url: str) -> np.ndarray:
    """The bytes of a base64 data: URL, as a uint8 array (what CompressedImage.data takes)"""
    head, sep, b64 = str(url).partition(",")
    if not sep or not head.endswith(";base64"):
        raise ValueError("Not a base64 data URL")
    return np.frombuffer(base64.b64decode(b64), dtype=np.uint8)


def new_compressed_image(node, client, data, width: int, height: int, old=None):
    """A CompressedImage of data (PNG or JPEG bytes). old: an image to keep the other fields of, such as its
    data_header"""
    if old is not None:
        img = old
        info = old.image_info
        if info is None:
            info = node.NewStructure("com.robotraconteur.image.ImageInfo", client)
            img.image_info = info
    else:
        img = node.NewStructure(COMPRESSED_IMAGE, client)
        info = node.NewStructure("com.robotraconteur.image.ImageInfo", client)
        img.image_info = info
    info.width = int(width)
    info.height = int(height)
    info.step = 0
    info.encoding = ENCODING_COMPRESSED
    img.data = np.asarray(data, dtype=np.uint8)
    return img
