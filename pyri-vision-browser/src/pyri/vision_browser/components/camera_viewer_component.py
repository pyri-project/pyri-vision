from pyri.webui_browser import dialogs
from typing import List, Dict, Callable, Any
import importlib.resources
import js
import traceback
from RobotRaconteur.Client import *
from pyri.webui_browser import util, name_items, name_sources
from pyri.webui_browser.util import to_js2
from ..dialogs.variable_options import image_sequence_options
from pyri.webui_browser.pyri_vue import (
    PyriVue,
    VueComponent,
    vue_register_component,
    vue_data,
    vue_method,
    vue_prop,
    vue_computed,
    vue_watch,
)
import asyncio

import zlib

from pyodide.ffi import to_js

# PixiJS, installed by pyri-webui-install, and the image view drawn with it
_PIXI_URL = "/deps/pixi.js/dist/pixi.min.js"
_IMAGE_VIEW_JS = importlib.resources.files(__package__).joinpath("pyri_image_view.js").read_text(encoding="utf-8")

# How long to wait before asking again when the viewer service has no new frame
_NO_NEW_FRAME_DELAY = 0.01


@VueComponent
class PyriCameraViewerComponent(PyriVue):
    vue_template = (
        importlib.resources.files(__package__).joinpath("camera_viewer_component.html").read_text(encoding="utf-8")
    )

    camera_nickname = vue_prop()

    component_info = vue_prop()

    capturing_sequence = vue_data(False)
    captured_sequence_global_name = vue_data("")
    captured_sequence_count = vue_data(0)
    save_system_state_checked = vue_data(True)

    def __init__(self):
        super().__init__()
        self._camera_nickname = None
        self.viewer_connected = False
        self._destroyed = False
        self._view = None

    def core_ready(self):
        super().core_ready()

        if self.camera_nickname:
            self._camera_nickname = self.camera_nickname
        else:
            self._camera_nickname = self.component_info.camera_nickname

        self.core.create_task(self._run_viewer())

    def before_destroy(self):
        super().before_destroy()
        self._destroyed = True
        if self._view is not None:
            self._view.destroy()
            self._view = None

    async def _create_view(self):
        # A program that shows the WebUI in its own way (with a PyriWebUIBrowser subclass) may provide its own
        # PyriImageView, with the same API (create(container) -> view with showImage(bytes) and destroy()), before the
        # WebUI starts. The PyRI VS Code extension does, as there is no WebGL for PixiJS in its runtime. Otherwise
        # load PixiJS and the image view.
        if getattr(js.window, "PyriImageView", None) is None:
            await self.core.js_loader.load_js_src(_PIXI_URL)
            self.core.js_loader.load_js_text("pyri_image_view.js", _IMAGE_VIEW_JS)
        view = await js.PyriImageView.create(self.refs.camera_viewer_view)
        if self._destroyed:
            view.destroy()
            return None
        self._view = view
        return view

    @staticmethod
    def _frame_key(img):
        """Identifies a frame, to skip frames that are already shown: capture_frame_preview returns the latest frame
        again until the camera sends a new one. The sequence number from the header, or a checksum of the image if the
        camera does not fill in the header."""
        header = getattr(img.image_info, "data_header", None)
        seqno = getattr(header, "seqno", 0) if header is not None else 0
        if seqno:
            return ("seqno", int(seqno))
        return ("crc", len(img.data), zlib.crc32(memoryview(img.data)))

    async def _run_viewer(self):

        viewer_obj = None
        img = None
        last_error = None
        last_frame_key = None
        try:
            view = await self._create_view()
            if view is None:
                return
            while not self._destroyed:
                try:
                    if viewer_obj is None:
                        if not self.viewer_connected:
                            try:
                                self.core.device_manager.connect_device("vision_camera_viewer")
                                self.viewer_connected = True
                            except:
                                pass
                        viewer_service = self.core.device_manager.get_device_subscription(
                            "vision_camera_viewer"
                        ).GetDefaultClient()
                        viewer_obj = await viewer_service.async_get_camera_viewer(self._camera_nickname, None)
                    img = await viewer_obj.async_capture_frame_preview(None)
                except Exception as e:
                    # Report each error once, not on every retry. Expected while the camera viewer service connects
                    # (ConnectionException) or before the camera has a frame (InvalidOperationException).
                    error = f"{type(e).__name__}: {e}"
                    if error != last_error:
                        last_error = error
                        if isinstance(e, (RR.ConnectionException, RR.InvalidOperationException)):
                            print(f"Camera viewer {self._camera_nickname}: waiting: {error}")
                        else:
                            traceback.print_exc()
                    if not isinstance(e, RR.InvalidOperationException):
                        viewer_obj = None
                    await asyncio.sleep(0.5)
                    continue
                else:
                    last_error = None
                    frame_key = self._frame_key(img)
                    if frame_key == last_frame_key:
                        # No new frame yet
                        await asyncio.sleep(_NO_NEW_FRAME_DELAY)
                        continue
                    last_frame_key = frame_key
                    # The next frame is requested once this one is shown, so frames never pile up (the request and
                    # the decoding pace the loop)
                    await view.showImage(to_js(memoryview(img.data)))

                img = None
        except:
            traceback.print_exc()

    async def _new_name(self, title, existing):
        """Ask for the name of a new capture, listing the existing ones: the camera viewer doesn't replace them"""
        names = {i["name"] for i in existing}
        while True:
            name = await dialogs.select_name(
                title, existing, new_name_regex=name_items.NAME_REGEX, new_name_hint=name_items.NAME_HINT
            )
            if name is None or name not in names:
                return name
            await dialogs.alert(f"'{name}' already exists. Enter a new name, or delete it in Globals first.")

    @vue_method
    async def save_to_globals(self, *args):
        try:
            existing = await name_sources.global_items(self.core, tags=["kind:image"])
            global_name = await self._new_name("Image name (the existing images are listed)", existing)
            if global_name is None:
                return
            save_state = self.save_system_state_checked
            viewer_service = self.core.device_manager.get_device_subscription("vision_camera_viewer").GetDefaultClient()
            viewer_obj = await viewer_service.async_get_camera_viewer(self._camera_nickname, None)
            await viewer_obj.async_save_to_globals(global_name, save_state, None)

            dialogs.alert(f'Image "{global_name}" saved')
        except:
            dialogs.alert(f"Save image failed:\n\n{traceback.format_exc()}")
            traceback.print_exc()

    @vue_method
    async def save_sequence_to_globals(self, *args):
        try:
            db = self.core.device_manager.get_device_subscription("variable_storage").GetDefaultClient()
            existing = [{"name": o["value"]} for o in await image_sequence_options(db)]
            global_name = await self._new_name("Image sequence name (the existing sequences are listed)", existing)
            if global_name is None:
                return
            self.capturing_sequence = True
            self.captured_sequence_count = 0
            self.captured_sequence_global_name = global_name

            save_state = self.save_system_state_checked
            viewer_service = self.core.device_manager.get_device_subscription("vision_camera_viewer").GetDefaultClient()
            viewer_obj = await viewer_service.async_get_camera_viewer(self._camera_nickname, None)
            self._sequence_gen = await viewer_obj.async_save_sequence_to_globals(global_name, save_state, None)

        except:
            self._sequence_gen = None
            dialogs.alert(f"Save image sequence failed:\n\n{traceback.format_exc()}")
            traceback.print_exc()

    @vue_method
    async def sequence_capture_next(self, *args):
        self.captured_sequence_count += 1
        try:
            # TODO: AsyncNext should only have one argument
            await self._sequence_gen.AsyncNext(None, None)
        except:
            self._sequence_gen = None
            dialogs.alert(f"Save image sequence failed:\n\n{traceback.format_exc()}")
            traceback.print_exc()

    @vue_method
    async def sequence_capture_done(self, *args):
        self.capturing_sequence = False
        self.captured_sequence_count = 0
        self.captured_sequence_global_name = ""
        try:
            await self._sequence_gen.AsyncClose(None)
            self._sequence_gen = None
        except:
            self._sequence_gen = None
            dialogs.alert(f"Save image sequence failed:\n\n{traceback.format_exc()}")
            traceback.print_exc()

    @vue_method
    async def sequence_capture_cancel(self, *evt):
        self.capturing_sequence = False
        self.captured_sequence_count = 0
        self.captured_sequence_global_name = ""
        try:
            await self._sequence_gen.AsyncAbort(None)
            self._sequence_gen = None
        except:
            self._sequence_gen = None
            dialogs.alert(f"Save image sequence failed:\n\n{traceback.format_exc()}")
            traceback.print_exc()


def register_vue_components():
    vue_register_component("pyri-camera-viewer", PyriCameraViewerComponent)


async def open_camera_viewer_panel(core, camera_nickname, parent_panel_id="root"):

    from pyri.webui_browser.golden_layout import PyriGoldenLayoutPanelConfig

    viewer_panel_config = PyriGoldenLayoutPanelConfig(
        component_type="pyri-camera-viewer",
        panel_id=f"camera_viewer_{camera_nickname}",
        panel_title=camera_nickname,
        closeable=True,
        component_info={"camera_nickname": camera_nickname},
    )

    await core.layout.add_panel(viewer_panel_config, parent_panel_id)
