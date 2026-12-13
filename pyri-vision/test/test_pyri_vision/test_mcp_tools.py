"""The vision MCP subtools, with fake devices"""

import cv2
import numpy as np
import pytest

from pyri.plugins.mcp_tools import McpImage
from pyri.util import mcp_schema
from pyri.vision import mcp_tools


class _Compressed:
    def __init__(self, arr):
        ok, enc = cv2.imencode(".jpg", arr)
        self.data = np.frombuffer(enc.tobytes(), dtype=np.uint8)


class _VarValue:
    def __init__(self, data, datatype):
        self.data = data
        self.datatype = datatype


class _Camera:
    def __init__(self, arr):
        self.arr = arr

    def capture_frame_compressed(self):
        return _Compressed(self.arr)


class _Viewer:
    def __init__(self, ctx, camera):
        self.ctx = ctx
        self.camera = camera

    def save_to_globals(self, name, state):
        self.ctx.saved.append((self.camera, name, state))
        return _Compressed(self.ctx.arr)


class _ViewerService:
    def __init__(self, ctx):
        self.ctx = ctx

    def get_camera_viewer(self, camera):
        return _Viewer(self.ctx, camera)


class _Storage:
    def __init__(self, values):
        self.values = values

    def getf_variable_value(self, device, name):
        return self.values[name]


class _Ctx:
    node = None

    def __init__(self):
        self.arr = np.zeros((1200, 1600, 3), dtype=np.uint8)
        self.arr[:, 800:] = 255
        self.saved = []
        self.storage = _Storage(
            {
                "img": _VarValue(
                    _Compressed(np.full((50, 80, 3), 128, dtype=np.uint8)), "com.robotraconteur.image.CompressedImage"
                ),
                "pose": _VarValue([0.0], "double[]"),
            }
        )

    def device(self, nickname, timeout=5):
        return {"camera": _Camera(self.arr), "vision_camera_viewer": _ViewerService(self)}[nickname]

    def variable_storage(self):
        return self.storage


def _decoded(img):
    assert isinstance(img, McpImage) and img.mime_type == "image/jpeg"
    return cv2.imdecode(np.frombuffer(img.data, dtype=np.uint8), cv2.IMREAD_UNCHANGED)


def test_factory_and_schemas():
    f = mcp_tools.get_mcp_tools_factory()
    assert f.get_tool_prefix() == "vision"
    kinds = {t.name: (t.kind, t.runs_in) for t in f.get_tools()}
    assert kinds == {
        "view_camera": ("read", "client"),
        "view_image": ("read", "client"),
        "capture_image": ("write", "client"),
    }
    for t in f.get_tools():
        mcp_schema.function_schema(t.function, skip_first=True)


def test_view_camera_scales_down():
    ctx = _Ctx()
    r = mcp_tools.view_camera(ctx, max_size=400)
    assert (r["camera"], r["width"], r["height"]) == ("camera", 1600, 1200)
    shown = _decoded(r["image"])
    assert shown.shape[:2] == (300, 400)
    with pytest.raises(ValueError, match="max_size"):
        mcp_tools.view_camera(ctx, max_size=10)


def test_view_image():
    ctx = _Ctx()
    r = mcp_tools.view_image(ctx, "img")
    assert (r["width"], r["height"]) == (80, 50) and _decoded(r["image"]).shape[:2] == (50, 80)
    with pytest.raises(ValueError, match='"pose" holds double\\[\\], not an image'):
        mcp_tools.view_image(ctx, "pose")


def test_capture_image():
    ctx = _Ctx()
    r = mcp_tools.capture_image(ctx, "cap1")
    assert ctx.saved == [("camera", "cap1", True)]
    assert r == {
        "camera": "camera",
        "image_global": "cap1",
        "state_global": "cap1_state",
        "bundle": "cap1",
        "width": 1600,
        "height": 1200,
    }
    r = mcp_tools.capture_image(ctx, "cap2", save_system_state=False, show=True, max_size=160)
    assert "state_global" not in r and _decoded(r["image"]).shape[:2] == (120, 160)
