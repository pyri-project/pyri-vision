import sys
import RobotRaconteur as RR

RRN = RR.RobotRaconteurNode.s
import numpy as np
import argparse
import RobotRaconteurCompanion as RRC
from pyri.device_manager_client import DeviceManagerClient
import importlib.resources as resources
from RobotRaconteurCompanion.Util.InfoFileLoader import InfoFileLoader
from RobotRaconteurCompanion.Util.AttributesUtil import AttributesUtil
from RobotRaconteurCompanion.Util.RobotUtil import RobotUtil
from RobotRaconteurCompanion.Util.ImageUtil import ImageUtil

import time
import threading
import traceback

from pyri.util.service_setup import PyriServiceNodeSetup
from pyri.util.variable_storage import new_variable_definition


class CameraViewer_impl:
    def __init__(self, parent, camera_sub):
        self._lock = threading.Lock()
        self._current_img = None
        self._camera_sub = camera_sub
        self._camera_sub.ClientConnected += self._client_connected
        self._parent = parent
        self._image_util = ImageUtil()
        # Whether the camera's capture_frame_compressed gives a PNG or JPEG (None: not known yet). See _capture_compressed
        self._compressed_ok = None

        try:
            c = self._camera_sub.GetDefaultClient()
            c.start_streaming()
        except:
            traceback.print_exc()
            pass

        self._camera_sub_preview_sub = None

    def _client_connected(self, sub, subscription_id, c):
        # Maybe another camera: find out again whether its compressed capture is a PNG
        self._compressed_ok = None
        try:
            c.start_streaming()
        except:
            pass

    def RRServiceObjectInit(self, ctx, service_path):
        self.service_path = service_path
        self._downsampler = RR.BroadcastDownsampler(ctx)
        self._downsampler.AddPipeBroadcaster(self.preview_stream)

        self._camera_sub_preview_sub = self._camera_sub.SubscribePipe("preview_stream")
        self._camera_sub_preview_sub.PipePacketReceived += self._preview_new_packets

    def _preview_new_packets(self, sub):
        img = None
        with self._lock:
            while sub.Available > 0:
                img = sub.ReceivePacket()
            if img is None:
                return

            self._current_img = img
            self.preview_stream.AsyncSendPacket(img, lambda: None)

    def capture_frame_preview(self):
        with self._lock:
            if self._current_img is not None:
                return self._current_img

        for i in range(5):
            time.sleep(0.005)
            with self._lock:
                if self._current_img is not None:
                    return self._current_img
        raise RR.InvalidOperationException("No image available")

    def _capture(self, save_system_state):
        """Capture a frame (PNG, keeping the camera's data_header, which says where it came from), and the system
        state if save_system_state"""
        camera = self._camera_sub.GetDefaultClient()
        img = self._capture_compressed(camera)
        img.image_info.data_header = self._data_header(camera, getattr(img.image_info, "data_header", None))
        dev_states = None
        if save_system_state:
            devices_states_c = self._parent.device_manager.get_device_client("devices_states", 0.1)
            dev_states, _ = devices_states_c.devices_states.PeekInValue()
        return img, dev_states

    def _capture_compressed(self, camera):
        """A CompressedImage of a new frame, with the camera's data_header. The camera's own compressed capture when
        it is a PNG or a JPEG (the camera drivers send lossless JPEG), stored as the camera made it. Otherwise (no
        compressed capture, or a format the viewers can't decode) a PNG made from capture_frame, remembered so that
        such a camera isn't asked twice per capture"""
        if getattr(self, "_compressed_ok", None) is not False:
            try:
                img = camera.capture_frame_compressed()
            except Exception:
                img = None
            if img is not None and bytes(np.asarray(img.data, dtype=np.uint8)[:8]).startswith(_IMAGE_SIGNATURES):
                self._compressed_ok = True
                return img
            self._compressed_ok = False
        img1 = camera.capture_frame()
        img = self._image_util.array_to_compressed_image_png(self._image_util.image_to_array(img1))
        img.image_info.data_header = getattr(img1.image_info, "data_header", None)
        return img

    def _data_header(self, camera, header):
        """The camera's data_header, for the saved image. The variable storage takes the image's source from its
        source_info: if the camera leaves the source empty (or sends no header), it is set to the camera device
        (device_info.device)"""
        si = header.source_info if header is not None else None
        if si is not None and si.source is not None and _identifier_known(si.source):
            return header
        try:
            device = camera.device_info.device
        except Exception:
            traceback.print_exc()
            return header
        if device is None or not _identifier_known(device):
            return header
        # The standard types are registered on every PyRI service node (PyriServiceNodeSetup)
        if header is None:
            header = RRN.NewStructure("com.robotraconteur.sensordata.SensorDataHeader")
            header.ts = np.zeros((1,), dtype=RRN.GetPodDType("com.robotraconteur.datetime.TimeSpec2"))
            header.seqno = 0
        if si is None:
            si = RRN.NewStructure("com.robotraconteur.sensordata.SensorDataSourceInfo")
            si.source_world_pose = np.zeros((1,), dtype=RRN.GetNamedArrayDType("com.robotraconteur.geometry.Pose"))
            si.source_config_nonce = ""
            si.source_params = {}
            si.extended = {}
            header.source_info = si
        si.source = device
        return header

    def _var_storage(self):
        return self._parent.device_manager.get_device_client("variable_storage", 0.1)

    def save_to_globals(self, global_name, save_system_state):
        """Save one image to the global global_name (kind:image). With save_system_state, also the system state to
        {global_name}_state (kind:system_state), and both to the bundle global_name (image_capture:global_name), which
        is how a calibration finds the state of an image"""
        if not global_name:
            raise RR.InvalidArgumentException("The global name is empty")
        var_storage = self._var_storage()
        img, dev_states = self._capture(save_system_state)
        defs = capture_definitions(var_storage, global_name, img, dev_states, None, None)
        var_storage.add_variables(defs, False)
        return img

    def save_sequence_to_globals(self, global_name, save_system_state):
        return SaveSequenceToGlobalsGenerator(self, global_name, save_system_state)


# PNG and JPEG, the formats the WebUI image dialogs and compressed_image_to_array both read
_IMAGE_SIGNATURES = (b"\x89PNG\r\n\x1a\n", b"\xff\xd8\xff")


def _identifier_known(ident):
    """Whether an Identifier names something: a name, or a uuid that is not all zero"""
    if ident.name:
        return True
    return ident.uuid is not None and bool(np.any(ident.uuid["uuid_bytes"]))


def capture_definitions(var_storage, name, img, dev_states, sequence, index):
    """The variable definitions of one capture: the image, and the system state if dev_states is not None.

    One capture (sequence None): the image is `name`, the state `{name}_state`, and with a state both are in the bundle
    `name`. In a sequence: the image is `{name}_image` and the state `{name}_state`. Both are in the sequence bundle
    (bundle:{sequence}={index}, image_sequence:{sequence}) and, with a state, in the pair bundle `name`. They are quiet,
    and the pair bundle too, so that the sequence shows as one row."""
    image_tags = ["kind:image"]
    state_tags = ["kind:system_state"]
    common = []
    if sequence is not None:
        common += [f"bundle:{sequence}={index}", f"image_sequence:{sequence}", "display:quiet"]
        image_name = f"{name}_image"
    else:
        image_name = name
    if dev_states is not None:
        common += [f"bundle:{name}", f"image_capture:{name}"]
        if sequence is not None:
            common.append(f"display:quiet_bundle={name}")
        else:
            state_tags.append("display:quiet")
    defs = [
        new_variable_definition(
            RRN,
            var_storage,
            "globals",
            image_name,
            "com.robotraconteur.image.CompressedImage",
            RR.VarValue(img, "com.robotraconteur.image.CompressedImage"),
            image_tags + common,
            persistence="const",
            doc="Captured image",
        )
    ]
    if dev_states is not None:
        defs.append(
            new_variable_definition(
                RRN,
                var_storage,
                "globals",
                f"{name}_state",
                "tech.pyri.devices_states.PyriDevicesStates",
                RR.VarValue(dev_states, "tech.pyri.devices_states.PyriDevicesStates"),
                state_tags + common,
                persistence="const",
                doc="Captured system state",
            )
        )
    return defs


class SaveSequenceToGlobalsGenerator:
    """Captures an image sequence: each Next() captures one image (and the system state), and Close() saves them
    all with one add_variables call, so a canceled or failed capture leaves nothing behind. The captures are in the
    bundle global_name (image_sequence:global_name), named {global_name}_capture_01_image, ..._state, ..."""

    def __init__(self, camera_viewer, global_name, save_system_state):
        if not global_name:
            raise RR.InvalidArgumentException("The global name is empty")
        self.global_name = global_name
        self.save_system_state = save_system_state
        self.camera_viewer = camera_viewer
        self.var_storage_c = camera_viewer._var_storage()
        if len(self.var_storage_c.getf_bundle_variables("globals", global_name)) > 0:
            raise RR.InvalidOperationException(f"The bundle {global_name} already exists")
        self.captures = []
        self._status_type = RRN.GetStructureType("tech.pyri.vision.viewer.SaveSequenceStatus")

    def Next(self):
        img, dev_states = self.camera_viewer._capture(self.save_system_state)
        self.captures.append((img, dev_states))
        res = self._status_type()
        res.captured_image_count = len(self.captures)
        res.captured_image = img
        return res

    def Abort(self):
        self.captures = []

    def Close(self):
        if len(self.captures) == 0:
            return
        defs = []
        for i, (img, dev_states) in enumerate(self.captures, start=1):
            name = f"{self.global_name}_capture_{i:02d}"
            defs += capture_definitions(self.var_storage_c, name, img, dev_states, self.global_name, i)
        self.captures = []
        self.var_storage_c.add_variables(defs, False)


class CameraViewerService_impl:
    def __init__(self, device_manager, device_info=None, node: RR.RobotRaconteurNode = None):
        if node is None:
            self._node = RR.RobotRaconteurNode.s
        else:
            self._node = node
        self.device_info = device_info

        self._lock = threading.Lock()

        self._viewers = {}

        self.service_path = None
        self.ctx = None

        self.device_manager = device_manager
        self.device_manager.connect_device_type("tech.pyri.variable_storage.VariableStorage")
        self.device_manager.connect_device_type("tech.pyri.devices_states.PyriDevicesStatesService")
        self.device_manager.connect_device_type("com.robotraconteur.imaging.Camera")
        self.device_manager.device_added += self._device_added
        self.device_manager.device_removed += self._device_removed
        self.device_manager.refresh_devices(5)

    def RRServiceObjectInit(self, ctx, service_path):
        self.service_path = service_path
        self.ctx = ctx

    def get_camera_viewer(self, camera_name):
        with self._lock:
            viewer = CameraViewer_impl(self, self.device_manager.get_device_subscription(camera_name))
            self._viewers[camera_name] = viewer
            return viewer, "tech.pyri.vision.viewer.CameraViewer"

    def _device_added(self, nickname):
        pass

    def _device_removed(self, nickname):
        with self._lock:
            if nickname in self._viewers:
                service_path = self._viewers[nickname].service_path
                del self._viewers[nickname]
                try:
                    self.ctx.ReleaseServicePath(service_path)
                except:
                    pass


def main():

    with PyriServiceNodeSetup(
        "tech.pyri.vision.camera_viewer",
        55916,
        extra_service_defs=[(__package__, "tech.pyri.vision.viewer.robdef")],
        default_info=(__package__, "pyri_vision_camera_viewer_service_default_info.yml"),
        display_description="PyRI Camera Viewer Service",
        device_manager_autoconnect=False,
        distribution_name="pyri-vision",
    ) as service_node_setup:
        # create object
        CameraViewerService_inst = CameraViewerService_impl(
            service_node_setup.device_manager, device_info=service_node_setup.device_info_struct, node=RRN
        )
        # register service with service name "robotics_jog", type "tech.pyri.robotics.jog.RoboticsJogService", actual object: RoboticsJogService_inst
        service_node_setup.register_service(
            "camera_viewer", "tech.pyri.vision.viewer.CameraViewerService", CameraViewerService_inst
        )

        service_node_setup.wait_exit()


if __name__ == "__main__":
    main()
