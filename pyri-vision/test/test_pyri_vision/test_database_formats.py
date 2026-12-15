"""Image variables in database trees (pyri.vision.database_formats), through the variable storage's tree export and
import, which read every value back to check it"""

import json

import cv2
import numpy as np
import pytest
import RobotRaconteur as RR
import RobotRaconteurCompanion as RRC
from RobotRaconteurCompanion.Util.ImageUtil import ImageUtil

pytest.importorskip("pyri.variable_storage.database_tree")

from pyri.plugins import robdef as robdef_plugins  # noqa: E402
from pyri.util.variable_storage import new_variable_definition  # noqa: E402
from pyri.variable_storage.database_formats import BuiltinDatabaseValueFormats  # noqa: E402
from pyri.variable_storage.database_tree.service import DatabaseTreeService  # noqa: E402
from pyri.variable_storage.storage import VariableStorageDB  # noqa: E402

from pyri.vision.database_formats import VisionDatabaseValueFormats  # noqa: E402
from pyri.vision.variable_formats import COMPRESSED_IMAGE, IMAGE  # noqa: E402

FACTORIES = [
    (BuiltinDatabaseValueFormats(), "pyri-variable-storage", "0.5.0"),
    (VisionDatabaseValueFormats(), "pyri-vision", "0.5.0"),
]


def make_db():
    node = RR.RobotRaconteurNode()
    node.Init(1)
    RRC.RegisterStdRobDefServiceTypes(node)
    robdef_plugins.register_all_plugin_robdefs(node)
    db = VariableStorageDB("sqlite:///:memory:", node=node)
    db.RRServiceObjectInit(None, "")
    db._VariableStorageDB__database_tree = DatabaseTreeService(db, factories=FACTORIES)
    return node, db


@pytest.fixture
def env():
    node, db = make_db()
    yield node, db
    db.close()
    node.Shutdown()


def _array(h=24, w=32, channels=3, dtype=np.uint8):
    rng = np.random.default_rng(1)
    hi = 65535 if dtype == np.uint16 else 255
    shape = (h, w) if channels == 1 else (h, w, channels)
    return rng.integers(0, hi, size=shape, dtype=dtype)


def _compressed(node, ext):
    img = ImageUtil(node=node).array_to_compressed_image_png(_array())
    ok, enc = cv2.imencode(ext, _array())
    img.data = enc.reshape(-1)
    img.image_info.data_header = None
    return img


def add(node, db, name, datatype, value):
    db.add_variable3(new_variable_definition(node, None, "images", name, datatype, value, tags=["kind:image"]), False)


def test_images_round_trip(env):
    node, db = env
    util = ImageUtil(node=node)
    add(node, db, "photo", COMPRESSED_IMAGE, _compressed(node, ".jpg"))
    add(node, db, "drawing", COMPRESSED_IMAGE, _compressed(node, ".png"))
    add(node, db, "color", IMAGE, util.array_to_image(_array(), "bgr888"))
    add(node, db, "alpha", IMAGE, util.array_to_image(_array(channels=4), "bgra8888"))
    add(node, db, "depth", IMAGE, util.array_to_image(_array(channels=1, dtype=np.uint16), "mono16"))
    add(node, db, "rgb", IMAGE, util.array_to_image(_array(), "rgb888"))
    tree, warnings = db._database_tree.export_tree({})
    assert warnings == []
    base = "variables/images/"
    assert tree[base + "photo.jpg"][:3] == b"\xff\xd8\xff"
    assert tree[base + "drawing.png"][:4] == b"\x89PNG"
    for name in ("color", "alpha", "depth"):
        assert tree[f"{base}{name}.png"][:4] == b"\x89PNG"
        m = json.loads(tree[f"{base}{name}.meta.json"])
        assert m["payload"] == {
            "plugin": "pyri-vision",
            "format": "image",
            "files": {"main": f"{name}.png", "image_info": f"{name}.image_info.json"},
        }
        info = json.loads(tree[f"{base}{name}.image_info.json"])
        assert info["$type"] == "com.robotraconteur.image.ImageInfo"
    # rgb888 isn't stored as PNG: Robot Raconteur JSON, silently
    assert json.loads(tree[base + "rgb.meta.json"])["payload"]["format"] == "rr-json"
    attrs = tree[".gitattributes"].decode()
    assert "*.png binary" in attrs and "*.jpg binary" in attrs

    node2, db2 = make_db()
    try:
        res = db2._database_tree.import_tree(tree, [], False, False, False, {})
        assert res.ok and res.applied, [(e.path, e.message) for e in res.entries if e.action == "error"]
        for name in ("photo", "drawing", "color", "alpha", "depth", "rgb"):
            a = db.getf_variable_value("images", name).data
            b = db2.getf_variable_value("images", name).data
            assert np.array_equal(np.asarray(a.data), np.asarray(b.data)), name
            assert a.image_info.encoding == b.image_info.encoding and a.image_info.width == b.image_info.width
        # Exported again: the same files
        tree2 = db2._database_tree.export_tree({})[0]
        assert {p: v for p, v in tree2.items() if p.startswith(base)} == {
            p: v for p, v in tree.items() if p.startswith(base)
        }
    finally:
        db2.close()
        node2.Shutdown()


def test_compressed_other_data_falls_back(env):
    node, db = env
    img = _compressed(node, ".png")
    img.data = np.frombuffer(b"not an image", dtype=np.uint8).copy()
    add(node, db, "odd", COMPRESSED_IMAGE, img)
    tree, warnings = db._database_tree.export_tree({})
    assert warnings == []
    assert json.loads(tree["variables/images/odd.meta.json"])["payload"]["format"] == "rr-json"
