"""The PNG and JPEG variable formats (pyri.vision.variable_formats)"""

import importlib.metadata

import cv2
import numpy as np
import pytest
import RobotRaconteur as RR
import RobotRaconteurCompanion as RRC
from pyri.plugins.variable_format import ExportVariable, VariableFormatContext, VariableFormatError
from RobotRaconteurCompanion.Util.ImageUtil import ImageUtil

from pyri.vision import variable_formats
from pyri.vision.variable_formats import COMPRESSED_IMAGE, IMAGE, get_variable_format_factory

# A node of its own: other tests register the standard types on the default node
RRN = RR.RobotRaconteurNode()
RRN.Init()
RRC.RegisterStdRobDefServiceTypes(RRN)


@pytest.fixture
def ctx():
    return VariableFormatContext(node=RRN)


@pytest.fixture
def plugin():
    return get_variable_format_factory()


def _array(h=24, w=32):
    arr = np.zeros((h, w, 3), dtype=np.uint8)
    arr[: h // 2, :, 2] = 255
    arr[h // 2 :, : w // 2, 1] = 200
    return arr


def _compressed(arr, ext):
    img = ImageUtil(node=RRN).array_to_compressed_image_png(arr)
    ok, enc = cv2.imencode(ext, arr)
    assert ok
    img.data = enc
    return img


def _export(plugin, ctx, fmt, datatype, value):
    return plugin.export_variables(fmt, ctx, [ExportVariable("img", datatype, value)])


def test_formats(plugin):
    formats = {f.format: f for f in plugin.get_formats()}
    assert set(formats) == {"png", "jpeg"}
    assert formats["png"].extensions == [".png"] and formats["jpeg"].extensions[0] == ".jpg"
    assert all(f.binary and not f.multiple and not f.needs_datatype for f in formats.values())
    assert plugin.get_import_datatypes("png") == [COMPRESSED_IMAGE, IMAGE]


def test_can_export(plugin):
    for fmt in ("png", "jpeg"):
        assert plugin.can_export(fmt, COMPRESSED_IMAGE, ())
        assert plugin.can_export(fmt, IMAGE, ())
        assert not plugin.can_export(fmt, "double[]", ())
        assert not plugin.can_export(fmt, "com.robotraconteur.geometry.BoundingBox2D", ())


@pytest.mark.parametrize("fmt,ext", [("png", ".png"), ("jpeg", ".jpg")])
def test_same_format_written_unchanged(plugin, ctx, fmt, ext):
    img = _compressed(_array(), ext)
    data = _export(plugin, ctx, fmt, COMPRESSED_IMAGE, img)
    assert data == img.data.tobytes()


def test_jpeg_as_png(plugin, ctx):
    img = _compressed(_array(), ".jpg")
    data = _export(plugin, ctx, "png", COMPRESSED_IMAGE, img)
    assert variable_formats.sniff_format(data) == "png"
    arr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
    assert arr.shape == (24, 32, 3)


def test_raw_image_export(plugin, ctx):
    src = _array()
    img = ImageUtil(node=RRN).array_to_image(src, "bgr888")
    png = _export(plugin, ctx, "png", IMAGE, img)
    assert np.array_equal(cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_UNCHANGED), src)
    jpg = _export(plugin, VariableFormatContext(node=RRN, options={"quality": 50}), "jpeg", IMAGE, img)
    assert variable_formats.sniff_format(jpg) == "jpeg"


def test_bad_quality(plugin):
    img = ImageUtil(node=RRN).array_to_image(_array(), "bgr888")
    with pytest.raises(VariableFormatError):
        _export(plugin, VariableFormatContext(node=RRN, options={"quality": 101}), "jpeg", IMAGE, img)


def test_import_compressed(plugin, ctx):
    ok, enc = cv2.imencode(".png", _array(20, 40))
    data = enc.tobytes()
    (iv,) = plugin.import_variables("png", ctx, data, "photo.png", "", "")
    assert iv.name is None and iv.datatype == COMPRESSED_IMAGE and iv.tags == ("kind:image",)
    assert (iv.value.image_info.width, iv.value.image_info.height) == (40, 20)
    assert iv.value.image_info.encoding == RRN.GetConstants("com.robotraconteur.image")["ImageEncoding"]["compressed"]
    assert iv.value.data.tobytes() == data
    assert not iv.warnings
    # Back out unchanged
    assert _export(plugin, ctx, "png", COMPRESSED_IMAGE, iv.value) == data


def test_import_raw(plugin, ctx):
    src = _array()
    ok, enc = cv2.imencode(".png", src)
    (iv,) = plugin.import_variables("png", ctx, enc.tobytes(), "photo.png", IMAGE, "pic")
    assert iv.name == "pic" and iv.datatype == IMAGE
    assert np.array_equal(ImageUtil(node=RRN).image_to_array(iv.value), src)

    gray = cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
    ok, enc = cv2.imencode(".png", gray)
    (iv,) = plugin.import_variables("png", ctx, enc.tobytes(), "gray.png", IMAGE, "")
    assert np.array_equal(ImageUtil(node=RRN).image_to_array(iv.value), gray)


def test_import_other_format_warns(plugin, ctx):
    ok, enc = cv2.imencode(".jpg", _array())
    (iv,) = plugin.import_variables("png", ctx, enc.tobytes(), "photo.png", "", "")
    assert iv.warnings == ("the file is a JPEG image",)


@pytest.mark.parametrize("data", [b"", b"not an image", b"\x89PNG\r\n\x1a\nbroken"])
def test_import_garbage(plugin, ctx, data):
    with pytest.raises(VariableFormatError):
        plugin.import_variables("png", ctx, data, "x.png", "", "")


def test_import_wrong_datatype(plugin, ctx):
    ok, enc = cv2.imencode(".png", _array())
    with pytest.raises(VariableFormatError):
        plugin.import_variables("png", ctx, enc.tobytes(), "x.png", "double[]", "")


def test_entry_point():
    eps = importlib.metadata.entry_points(group="pyri.plugins.variable_format")
    ep = [e for e in eps if e.name == "pyri-vision-image-formats"]
    if not ep:
        pytest.skip("pyri-vision isn't installed with its entry points")
    assert ep[0].value == "pyri.vision.variable_formats:get_variable_format_factory"
