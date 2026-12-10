"""PNG and JPEG files for image variables (pyri.plugins.variable_format).

Exports com.robotraconteur.image.CompressedImage and com.robotraconteur.image.Image variables as image files, and
imports image files as either type (CompressedImage by default). A CompressedImage that already holds the file's format
is written out unchanged; anything else is decoded and encoded again with OpenCV."""

from typing import List

import cv2
import numpy as np
from pyri.plugins.variable_format import (
    ImportedVariable,
    PyriVariableFormatPluginFactory,
    VariableFormatError,
    VariableFormatInfo,
)

COMPRESSED_IMAGE = "com.robotraconteur.image.CompressedImage"
IMAGE = "com.robotraconteur.image.Image"
IMAGE_TYPES = [COMPRESSED_IMAGE, IMAGE]

FORMATS = [
    VariableFormatInfo("png", "PNG image", [".png"], "image/png", binary=True),
    VariableFormatInfo("jpeg", "JPEG image", [".jpg", ".jpeg"], "image/jpeg", binary=True),
]


def sniff_format(data) -> str:
    """ "png", "jpeg" or "" for the bytes of an image file"""
    if isinstance(data, (bytes, bytearray)):
        b = bytes(data[:8])
    else:
        b = np.asarray(data, dtype=np.uint8)[:8].tobytes()
    if b.startswith(b"\x89PNG\r\n\x1a\n"):
        return "png"
    if b.startswith(b"\xff\xd8\xff"):
        return "jpeg"
    return ""


def _image_util(ctx):
    from RobotRaconteurCompanion.Util.ImageUtil import ImageUtil

    return ImageUtil(node=ctx.node)


def _to_array(ctx, datatype, value):
    """The image as an OpenCV array (BGR, BGRA or gray)"""
    if value is None:
        raise VariableFormatError("the variable has no image")
    if datatype == COMPRESSED_IMAGE:
        arr = cv2.imdecode(np.asarray(value.data, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
        if arr is None:
            raise VariableFormatError("the image data can't be decoded")
        return arr
    try:
        return _image_util(ctx).image_to_array(value)
    except AssertionError:
        raise VariableFormatError("the image's encoding isn't supported")


def _encode(format, arr, quality) -> bytes:
    if arr.dtype == np.float32:
        raise VariableFormatError("float images can't be saved as PNG or JPEG")
    if format == "jpeg":
        if arr.dtype != np.uint8:
            arr = (arr >> 8).astype(np.uint8) if arr.dtype == np.uint16 else arr.astype(np.uint8)
        if arr.ndim == 3 and arr.shape[2] == 4:
            arr = cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
        ok, enc = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    else:
        if arr.dtype == np.uint32:
            arr = (arr >> 16).astype(np.uint16)
        ok, enc = cv2.imencode(".png", arr)
    if not ok:
        raise VariableFormatError(f"the image can't be encoded as {format.upper()}")
    return enc.tobytes()


def can_export(format, datatype):
    return datatype in IMAGE_TYPES


def export_variables(format, ctx, items):
    item = items[0]
    if not can_export(format, item.datatype):
        raise VariableFormatError(f"{item.datatype} can't be saved as {format.upper()}")
    value = item.value
    if item.datatype == COMPRESSED_IMAGE and value is not None and sniff_format(value.data) == format:
        return np.asarray(value.data, dtype=np.uint8).tobytes()
    try:
        quality = int(ctx.options.get("quality", 95))
    except (TypeError, ValueError):
        raise VariableFormatError("quality must be a number from 0 to 100")
    if not 0 <= quality <= 100:
        raise VariableFormatError("quality must be a number from 0 to 100")
    return _encode(format, _to_array(ctx, item.datatype, value), quality)


def import_variables(format, ctx, data, filename, datatype, name):
    datatype = datatype or COMPRESSED_IMAGE
    if datatype not in IMAGE_TYPES:
        raise VariableFormatError(f"an image file can't be read as {datatype}")
    buf = np.frombuffer(bytes(data), dtype=np.uint8)
    found = sniff_format(buf)
    arr = cv2.imdecode(buf, cv2.IMREAD_UNCHANGED) if found else None
    if arr is None:
        raise VariableFormatError(f"the file isn't a {format.upper()} image")
    warnings = ()
    if found != format:
        warnings = (f"the file is a {found.upper()} image",)
    util = _image_util(ctx)
    consts = ctx.node.GetConstants("com.robotraconteur.image")["ImageEncoding"]
    if datatype == COMPRESSED_IMAGE:
        value = ctx.node.NewStructure(COMPRESSED_IMAGE)
        info = ctx.node.NewStructure("com.robotraconteur.image.ImageInfo")
        info.width = arr.shape[1]
        info.height = arr.shape[0]
        info.step = 0
        info.encoding = consts["compressed"]
        value.image_info = info
        value.data = buf.copy()
    else:
        if arr.ndim == 2:
            encoding = {np.dtype(np.uint8): "mono8", np.dtype(np.uint16): "mono16"}.get(arr.dtype)
        elif arr.dtype == np.uint8:
            encoding = {3: "bgr888", 4: "bgra8888"}.get(arr.shape[2])
        else:
            encoding = None
        if encoding is None:
            # 16-bit color: the Image encodings only have 8-bit color
            arr = cv2.convertScaleAbs(arr, alpha=1 / 256.0) if arr.dtype == np.uint16 else arr.astype(np.uint8)
            encoding = "mono8" if arr.ndim == 2 else {3: "bgr888", 4: "bgra8888"}.get(arr.shape[2])
            if encoding is None:
                raise VariableFormatError("the image's channels aren't supported")
            warnings += ("the image was converted to 8 bits per channel",)
        value = util.array_to_image(np.ascontiguousarray(arr), encoding)
    return [ImportedVariable(name or None, datatype, value, tags=("kind:image",), warnings=warnings)]


class VisionVariableFormats(PyriVariableFormatPluginFactory):
    def get_plugin_name(self) -> str:
        return "pyri-vision"

    def get_formats(self) -> List[VariableFormatInfo]:
        return list(FORMATS)

    def can_export(self, format, datatype, tags):
        return can_export(format, datatype)

    def get_import_datatypes(self, format):
        return list(IMAGE_TYPES)

    def export_variables(self, format, ctx, items):
        return export_variables(format, ctx, items)

    def import_variables(self, format, ctx, data, filename, datatype, name):
        return import_variables(format, ctx, data, filename, datatype, name)


def get_variable_format_factory():
    return VisionVariableFormats()
