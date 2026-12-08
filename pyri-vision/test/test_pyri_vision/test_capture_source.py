"""The camera viewer's capture source: the camera's data_header.source_info, or the camera device"""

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
    si = RRN.NewStructure("com.robotraconteur.sensordata.SensorDataSourceInfo")
    si.source = IdentifierUtil(RRN).CreateIdentifier(name, uid)
    si.source_config_nonce = "n1"
    si.source_params = {}
    si.extended = {}
    return types.SimpleNamespace(source_info=si)


def _source_info(camera, header):
    viewer = CameraViewer_impl.__new__(CameraViewer_impl)
    return viewer._source_info(camera, header)


def _uuid(ident):
    return bytes(ident.uuid[0]["uuid_bytes"]).hex()


def test_source_from_header():
    si = _source_info(_camera(), _header("sensor", _HEADER_UUID))
    assert si.source.name == "sensor" and _uuid(si.source) == _HEADER_UUID.replace("-", "")


def test_source_from_camera_device():
    # No header, or a header whose source is empty: the camera device, keeping the header's other fields
    si = _source_info(_camera(), None)
    assert si.source.name == "camera1" and _uuid(si.source) == _CAMERA_UUID.replace("-", "")
    si = _source_info(_camera(), _header("", None))
    assert si.source.name == "camera1" and si.source_config_nonce == "n1"


def test_no_source():
    camera = _camera("", None)
    assert _source_info(camera, None) is None
    broken = types.SimpleNamespace()  # device_info can't be read
    assert _source_info(broken, None) is None
    assert not np.any(_source_info(camera, _header("", None)).source.uuid["uuid_bytes"])
