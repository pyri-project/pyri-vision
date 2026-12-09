"""The camera viewer keeps the camera's data_header on a saved image, with the camera device as the source when the
camera leaves it empty: the variable storage takes the image's source from it"""

import types

import numpy as np
import RobotRaconteur as RR
import RobotRaconteurCompanion as RRC
from RobotRaconteurCompanion.Util.IdentifierUtil import IdentifierUtil

from pyri.vision.camera_viewer_service.__main__ import CameraViewer_impl

RRN = RR.RobotRaconteurNode.s
RRC.RegisterStdRobDefServiceTypes(RRN)

_CAMERA_UUID = "6f1c2a7e-3b4d-4c5e-8f90-a1b2c3d4e5f6"
_HEADER_UUID = "0a1b2c3d-4e5f-4a6b-8c7d-9e0f1a2b3c4d"


def _camera(name="camera1", uid=_CAMERA_UUID):
    device_info = types.SimpleNamespace(device=IdentifierUtil(RRN).CreateIdentifier(name, uid))
    return types.SimpleNamespace(device_info=device_info)


def _header(name, uid):
    h = RRN.NewStructure("com.robotraconteur.sensordata.SensorDataHeader")
    h.seqno = 9
    si = RRN.NewStructure("com.robotraconteur.sensordata.SensorDataSourceInfo")
    si.source = IdentifierUtil(RRN).CreateIdentifier(name, uid)
    si.source_config_nonce = "n1"
    si.source_params = {}
    si.extended = {}
    h.source_info = si
    return h


def _data_header(camera, header):
    viewer = CameraViewer_impl.__new__(CameraViewer_impl)
    return viewer._data_header(camera, header)


def _source(header):
    s = header.source_info.source
    return s.name, bytes(s.uuid[0]["uuid_bytes"]).hex()


def test_header_with_source_kept():
    h = _data_header(_camera(), _header("sensor", _HEADER_UUID))
    assert _source(h) == ("sensor", _HEADER_UUID.replace("-", "")) and h.seqno == 9


def test_camera_device_as_source():
    # A header whose source is empty: the camera device, keeping the header's other fields
    h = _data_header(_camera(), _header("", None))
    assert _source(h) == ("camera1", _CAMERA_UUID.replace("-", ""))
    assert h.seqno == 9 and h.source_info.source_config_nonce == "n1"
    # No header: a new one, naming the camera device
    h = _data_header(_camera(), None)
    assert _source(h) == ("camera1", _CAMERA_UUID.replace("-", "")) and h.seqno == 0


def test_no_source():
    camera = _camera("", None)
    assert _data_header(camera, None) is None
    broken = types.SimpleNamespace()  # device_info can't be read
    assert _data_header(broken, None) is None
    h = _data_header(camera, _header("", None))
    assert not np.any(h.source_info.source.uuid["uuid_bytes"])


# _capture: the camera's own PNG when its compressed capture is one, else a PNG made from capture_frame

_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


def _image_info(encoding, header):
    info = RRN.NewStructure("com.robotraconteur.image.ImageInfo")
    info.width, info.height, info.step = 2, 2, 6
    info.encoding = encoding
    info.data_header = header
    info.extended = {}
    return info


class _FakeCamera:
    def __init__(self, compressed_data):
        self.device_info = _camera().device_info
        self.compressed_data = compressed_data
        self.calls = []

    def capture_frame_compressed(self):
        self.calls.append("compressed")
        img = RRN.NewStructure("com.robotraconteur.image.CompressedImage")
        img.image_info = _image_info(0x6000, _header("sensor", _HEADER_UUID))  # compressed
        img.data = np.frombuffer(self.compressed_data, dtype=np.uint8)
        return img

    def capture_frame(self):
        self.calls.append("frame")
        img = RRN.NewStructure("com.robotraconteur.image.Image")
        img.image_info = _image_info(0x1002, _header("sensor", _HEADER_UUID))  # bgr888
        img.data = np.arange(12, dtype=np.uint8)
        return img


def _viewer(camera):
    from RobotRaconteurCompanion.Util.ImageUtil import ImageUtil

    viewer = CameraViewer_impl.__new__(CameraViewer_impl)
    viewer._camera_sub = types.SimpleNamespace(GetDefaultClient=lambda: camera)
    viewer._image_util = ImageUtil()
    return viewer


def test_capture_uses_the_cameras_png():
    png = _PNG_SIGNATURE + b"rest of the camera's png"
    camera = _FakeCamera(png)
    img, states = _viewer(camera)._capture(False)
    assert states is None
    assert camera.calls == ["compressed"]
    assert img.data.tobytes() == png  # stored as the camera made it
    assert img.image_info.data_header.seqno == 9 and _source(img.image_info.data_header)[0] == "sensor"


def test_capture_uses_the_cameras_jpeg():
    # The camera drivers send lossless JPEG, which is stored as the camera made it
    jpeg = b"\xff\xd8\xff\xc3 a lossless jpeg"
    camera = _FakeCamera(jpeg)
    img, _ = _viewer(camera)._capture(False)
    assert camera.calls == ["compressed"]
    assert img.data.tobytes() == jpeg


def test_capture_converts_when_compressed_is_unknown():
    camera = _FakeCamera(b"GIF89a not a format the viewers read")
    viewer = _viewer(camera)
    img, _ = viewer._capture(False)
    assert camera.calls == ["compressed", "frame"]
    assert img.data.tobytes().startswith(_PNG_SIGNATURE)
    assert img.image_info.data_header.seqno == 9  # capture_frame's header kept
    # The viewer remembers: the next capture goes straight to capture_frame
    viewer._capture(False)
    assert camera.calls == ["compressed", "frame", "frame"]


def test_capture_without_compressed_capture():
    camera = _FakeCamera(b"")

    def fail():
        raise RR.OperationFailedException("not supported")

    camera.capture_frame_compressed = fail
    img, _ = _viewer(camera)._capture(False)
    assert camera.calls == ["frame"]
    assert img.data.tobytes().startswith(_PNG_SIGNATURE)
