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
