"""Image data for the vision dialogs: com.robotraconteur.image.CompressedImage values and data URLs"""

import base64

import numpy as np

COMPRESSED_IMAGE = "com.robotraconteur.image.CompressedImage"
# com.robotraconteur.image.ImageEncoding.compressed: the data is a PNG or JPEG file
ENCODING_COMPRESSED = 0x6000

_MIME = {"png": "image/png", "jpeg": "image/jpeg"}


def as_bytes(data) -> bytes:
    """bytes of bytes or a uint8 array (such as CompressedImage.data)"""
    if isinstance(data, (bytes, bytearray, memoryview)):
        return bytes(data)
    return np.asarray(data, dtype=np.uint8).tobytes()


def image_format(data) -> str:
    """ "png", "jpeg" or "" for the bytes of an image file"""
    b = as_bytes(data[:8])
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
    return f"data:{_MIME[fmt]};base64," + base64.b64encode(as_bytes(data)).decode("ascii")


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
    img.data = np.frombuffer(as_bytes(data), dtype=np.uint8)
    return img


def image_size(data):
    """(width, height) of PNG or JPEG bytes, from the file's header. Raises ValueError if neither"""
    b = as_bytes(data)
    fmt = image_format(b)
    if fmt == "png":
        if len(b) < 24 or b[12:16] != b"IHDR":
            raise ValueError("The PNG image has no header")
        return int.from_bytes(b[16:20], "big"), int.from_bytes(b[20:24], "big")
    if fmt == "jpeg":
        i = 2
        while i + 9 < len(b):
            if b[i] != 0xFF:
                i += 1
                continue
            marker = b[i + 1]
            if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7 or marker == 0xFF:
                i += 1 if marker == 0xFF else 2
                continue
            length = int.from_bytes(b[i + 2 : i + 4], "big")
            # The start of frame markers (not DHT C4, JPG C8 or DAC CC) give the size
            if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
                return int.from_bytes(b[i + 7 : i + 9], "big"), int.from_bytes(b[i + 5 : i + 7], "big")
            i += 2 + length
        raise ValueError("The JPEG image has no size")
    raise ValueError("The image is not a PNG or JPEG image")


def solid_png(width: int, height: int, color="#ffffff") -> bytes:
    """A PNG image of one color ("#rrggbb"), made without a canvas (VS Code's runtime has none)"""
    import struct
    import zlib

    c = str(color).lstrip("#")
    rgb = bytes(int(c[i : i + 2], 16) for i in (0, 2, 4)) if len(c) == 6 else b"\xff\xff\xff"
    raw = (b"\x00" + rgb * int(width)) * int(height)

    def chunk(kind, body):
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", int(width), int(height), 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")
