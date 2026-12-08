from typing import List, Dict, Callable, Any
import importlib.resources
import asyncio
import js
import traceback
from RobotRaconteur.Client import *
from pyri.webui_browser import util
from pyri.webui_browser.util import to_js2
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


@VueComponent
class PyriCameraListComponent(PyriVue):
    vue_template = (
        importlib.resources.files(__package__).joinpath("camera_list_component.html").read_text(encoding="utf-8")
    )

    vue_components = {"BootstrapTable": js.window.BootstrapTable}

    cameras = vue_data(lambda: [])
    cameras_columns = vue_data(
        lambda vue: [
            {"field": "local_device_name", "title": "Camera Device Name"},
            {
                "field": "actions",
                "title": "Actions",
                "searchable": False,
                "formatter": lambda a, b, c, d: (
                    """
                                            <a class="camera_list_open" title="Open Preview" @click="camera_open(c.local_device_name)"><i class="fas fa-2x fa-folder-open"></i></a>&nbsp;
                                            <a class="camera_list_info" title="Camera Info" @click="camera_info(c.local_device_name)"><i class="fas fa-2x fa-info-circle"></i></a>&nbsp;
                                            """
                ),
                # <a class="camera_lest_settings" title="Camera Settings" @click="camera_settings(c.local_device_name)"><i class="fas fa-2x fa-cog"></i></a>
                "events": {
                    "click .camera_list_open": js.Function.new(
                        "vue_this",
                        "return (function (e, value, row, d) { vue_this.camera_open(row.local_device_name); })",
                    )(vue),
                    "click .camera_list_info": js.Function.new(
                        "vue_this",
                        "return (function (e, value, row, d) { vue_this.camera_info(row.local_device_name); })",
                    )(vue),
                },
            },
        ]
    )
    camera_list_options = vue_data(
        lambda: {
            "search": True,
            "showColumns": False,
            "showToggle": True,
            "showSearchClearButton": True,
            "showRefresh": False,
            "cardView": True,
            "toolbar": "#camera_list_toolbar",
        }
    )

    def __init__(self):
        super().__init__()
        self._last_cameras = None
        self._following = False

    def core_ready(self):
        super().core_ready()
        # Keep the table up to date as cameras are added, removed, connected or disconnected
        self._following = True
        self.core.create_task(self._follow_cameras())

    def before_destroy(self):
        super().before_destroy()
        self._following = False

    async def _follow_cameras(self):
        # The core keeps the devices states and the device infos up to date. A camera is listed once its device
        # info has been read.
        while self._following:
            self.refresh_cameras_table(force=False)
            await asyncio.sleep(0.5)

    @vue_method
    async def camera_open(self, local_device_name):
        from .camera_viewer_component import open_camera_viewer_panel

        await open_camera_viewer_panel(self.core, local_device_name)

    @vue_method
    def camera_info(self, local_device_name):
        pass

    @vue_method
    def camera_settings(self, local_device_name):
        pass

    @vue_method
    def refresh_cameras_table(self, *args, force=True):
        try:
            cameras = util.get_devices_with_type(self.core, "com.robotraconteur.imaging.Camera")
            if not force and cameras == self._last_cameras:
                return
            self._last_cameras = cameras

            getattr(self.vue, "$data").cameras = to_js2([{"local_device_name": d} for d in cameras])
        except:
            traceback.print_exc()


def register_vue_components():
    vue_register_component("pyri-camera-list", PyriCameraListComponent)
