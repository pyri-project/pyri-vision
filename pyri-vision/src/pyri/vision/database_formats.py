"""Image variables in database trees (pyri.plugins.database_value_format): the image as a PNG or JPEG file that git
hosts can show, and its image_info as a second file.

- A com.robotraconteur.image.CompressedImage holding a PNG or JPEG file: "main" is that file, unchanged (.png or
  .jpg), and "image_info" is its image_info as Robot Raconteur JSON (<name>.image_info.json).
- A com.robotraconteur.image.Image with a mono8, mono16, bgr888 or bgra8888 encoding: "main" is a lossless PNG of the
  pixels, and "image_info" as above.

Other images (another encoding, padded rows) are left to the next format (Robot Raconteur JSON). The exporter reads
every value back and compares it, so nothing is lost.
"""

from typing import List

import cv2
import numpy as np
from pyri.plugins.database_value_format import (
    DatabaseValueFormatError,
    DatabaseValueFormatInfo,
    DatabaseValuePart,
    PyriDatabaseValueFormatPluginFactory,
)

from .variable_formats import COMPRESSED_IMAGE, IMAGE, sniff_format

IMAGE_INFO = "com.robotraconteur.image.ImageInfo"
FORMAT = "image"
PRIORITY = 30

# Image encodings stored as PNG: (channels, numpy dtype)
_PNG_ENCODINGS = {"mono8": (1, np.uint8), "mono16": (1, np.uint16), "bgr888": (3, np.uint8), "bgra8888": (4, np.uint8)}

FORMATS = [DatabaseValueFormatInfo(FORMAT, "Image file (PNG or JPEG) and image_info", [".png", ".jpg"], binary=True)]


def _b64_threshold(ctx):
    try:
        return int(ctx.options.get("b64_threshold", 128))
    except (TypeError, ValueError):
        return 128


def _info_part(ctx, info) -> DatabaseValuePart:
    import robotraconteur_json as rj

    text = rj.dumps(
        info, IMAGE_INFO, node=ctx.node, reg=ctx.registry, b64_array_length_threshold=_b64_threshold(ctx), indent=0
    )
    return DatabaseValuePart(text.encode("utf-8"), ".json")


def _read_info(ctx, data):
    import robotraconteur_json as rj

    try:
        return rj.loads(bytes(data).decode("utf-8"), IMAGE_INFO, node=ctx.node, reg=ctx.registry)
    except Exception as e:
        raise DatabaseValueFormatError(f"image_info: {e}") from None


def _encoding_names(ctx):
    consts = ctx.node.GetConstants("com.robotraconteur.image")["ImageEncoding"]
    return {int(v): k for k, v in consts.items()}


def export_value(ctx, datatype, value):
    if value is None or value.image_info is None:
        return None
    if datatype == COMPRESSED_IMAGE:
        data = np.asarray(value.data, dtype=np.uint8)
        kind = sniff_format(data)
        if not kind:
            return None
        return {
            "main": DatabaseValuePart(data.tobytes(), ".png" if kind == "png" else ".jpg", binary=True),
            "image_info": _info_part(ctx, value.image_info),
        }
    if datatype == IMAGE:
        info = value.image_info
        enc = _encoding_names(ctx).get(int(info.encoding))
        if enc not in _PNG_ENCODINGS:
            return None
        channels, dtype = _PNG_ENCODINGS[enc]
        width, height = int(info.width), int(info.height)
        itemsize = np.dtype(dtype).itemsize
        data = np.asarray(value.data, dtype=np.uint8)
        if int(info.step) != width * channels * itemsize or data.size != height * width * channels * itemsize:
            return None  # padded rows, or a size that doesn't match
        arr = data.view(np.dtype(dtype).newbyteorder("<")).astype(dtype).reshape((height, width, channels))
        if channels == 1:
            arr = arr[:, :, 0]
        ok, png = cv2.imencode(".png", arr)
        if not ok:
            raise DatabaseValueFormatError("the image can't be encoded as PNG")
        return {"main": DatabaseValuePart(png.tobytes(), ".png", binary=True), "image_info": _info_part(ctx, info)}
    return None


def import_value(ctx, parts, datatype):
    if "image_info" not in parts:
        raise DatabaseValueFormatError("the image_info file is missing")
    info = _read_info(ctx, parts["image_info"])
    data = np.frombuffer(bytes(parts["main"]), dtype=np.uint8)
    if datatype == COMPRESSED_IMAGE:
        value = ctx.node.NewStructure(COMPRESSED_IMAGE)
        value.image_info = info
        value.data = data.copy()
        return value
    if datatype == IMAGE:
        enc = _encoding_names(ctx).get(int(info.encoding))
        if enc not in _PNG_ENCODINGS:
            raise DatabaseValueFormatError(f"the encoding {enc} isn't stored as PNG")
        channels, dtype = _PNG_ENCODINGS[enc]
        arr = cv2.imdecode(data, cv2.IMREAD_UNCHANGED)
        if arr is None:
            raise DatabaseValueFormatError("the PNG file can't be decoded")
        if arr.dtype != dtype or (arr.ndim == 2) != (channels == 1) or (arr.ndim == 3 and arr.shape[2] != channels):
            raise DatabaseValueFormatError(f"the PNG file doesn't hold a {enc} image")
        value = ctx.node.NewStructure(IMAGE)
        value.image_info = info
        value.data = np.frombuffer(
            np.ascontiguousarray(arr).astype(np.dtype(dtype).newbyteorder("<")).tobytes(), np.uint8
        ).copy()
        return value
    raise DatabaseValueFormatError(f"{datatype} isn't an image type")


class VisionDatabaseValueFormats(PyriDatabaseValueFormatPluginFactory):
    def get_plugin_name(self) -> str:
        return "pyri-vision"

    def get_formats(self) -> List[DatabaseValueFormatInfo]:
        return list(FORMATS)

    def select_format(self, datatype, tags):
        return (FORMAT, PRIORITY) if datatype in (COMPRESSED_IMAGE, IMAGE) else None

    def export_value(self, format, ctx, datatype, tags, value):
        return export_value(ctx, datatype, value)

    def import_value(self, format, ctx, parts, datatype):
        return import_value(ctx, parts, datatype)


def get_database_value_format_factory():
    return VisionDatabaseValueFormats()
