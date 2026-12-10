"""The image editor: edit, draw on and create image variables (com.robotraconteur.image.CompressedImage), with TOAST UI
Image Editor (tui-image-editor, declared in pyri-vision's webui_resources.json).

Its menus resize, crop, flip, rotate, draw, add shapes, icons and text, mask and filter the image. The dialog saves the
result as PNG or JPEG: over the variable it opened, or as a new variable."""

import importlib.resources
import traceback

import js
from pyodide.ffi import create_proxy
from pyri.util.variable_storage import new_variable_definition
from pyri.webui_browser import dialogs, name_sources
from pyri.webui_browser.util import to_js2
from RobotRaconteur.Client import *  # noqa: F403

from .dialog_host import append_dialog_element
from .image_util import (
    COMPRESSED_IMAGE,
    bytes_data_url,
    compressed_image_data_url,
    data_url_bytes,
    image_format,
    new_compressed_image,
)

_DEPS = "/deps"
_COLOR_PICKER = f"{_DEPS}/tui-color-picker/dist/tui-color-picker.min"
_IMAGE_EDITOR = f"{_DEPS}/tui-image-editor/dist/tui-image-editor.min"
_ICONS = f"{_DEPS}/tui-image-editor/dist/svg"

_MENU = ["resize", "crop", "flip", "rotate", "draw", "shape", "icon", "text", "mask", "filter"]

_FORMAT_OPTIONS = [{"value": "png", "text": "PNG"}, {"value": "jpeg", "text": "JPEG"}]
_JPEG_QUALITY = 0.95

# The tag categories of a captured image that don't carry over to a new image made from it
_SOURCE_ONLY_TAG_CATEGORIES = ("bundle", "image_capture", "image_sequence", "display")

_NAME_RE = r"^[a-zA-Z](?:\w*[a-zA-Z0-9])?$"


def _icon(name):
    return {"path": f"{_ICONS}/{name}.svg", "name": name}


# A light theme that fits the WebUI (TOAST UI's white theme), with the icons served by the WebUI
_THEME = {
    "common.bi.image": "",
    "common.bisize.width": "0px",
    "common.bisize.height": "0px",
    "common.backgroundImage": "none",
    "common.backgroundColor": "#f8f9fa",
    "common.border": "1px solid #dee2e6",
    "header.backgroundImage": "none",
    "header.backgroundColor": "transparent",
    "header.border": "0px",
    "menu.normalIcon.path": _icon("icon-d")["path"],
    "menu.normalIcon.name": "icon-d",
    "menu.activeIcon.path": _icon("icon-b")["path"],
    "menu.activeIcon.name": "icon-b",
    "menu.disabledIcon.path": _icon("icon-a")["path"],
    "menu.disabledIcon.name": "icon-a",
    "menu.hoverIcon.path": _icon("icon-c")["path"],
    "menu.hoverIcon.name": "icon-c",
    "menu.iconSize.width": "24px",
    "menu.iconSize.height": "24px",
    "submenu.normalIcon.path": _icon("icon-d")["path"],
    "submenu.normalIcon.name": "icon-d",
    "submenu.activeIcon.path": _icon("icon-b")["path"],
    "submenu.activeIcon.name": "icon-b",
    "submenu.iconSize.width": "32px",
    "submenu.iconSize.height": "32px",
    "submenu.backgroundColor": "transparent",
    "submenu.partition.color": "#dee2e6",
    "submenu.normalLabel.color": "#6c757d",
    "submenu.normalLabel.fontWeight": "normal",
    "submenu.activeLabel.color": "#000",
    "submenu.activeLabel.fontWeight": "normal",
    "checkbox.border": "1px solid #ccc",
    "checkbox.backgroundColor": "#fff",
    "range.pointer.color": "#333",
    "range.bar.color": "#ccc",
    "range.subbar.color": "#606060",
    "range.disabledPointer.color": "#d3d3d3",
    "range.disabledBar.color": "rgba(85,85,85,0.06)",
    "range.disabledSubbar.color": "rgba(51,51,51,0.2)",
    "range.value.color": "#000",
    "range.value.fontWeight": "normal",
    "range.value.fontSize": "11px",
    "range.value.border": "0",
    "range.value.backgroundColor": "#f5f5f5",
    "range.title.color": "#000",
    "range.title.fontWeight": "lighter",
    "colorpicker.button.border": "0px",
    "colorpicker.title.color": "#000",
}

# Added to the dialog (not <head>: the VS Code extension copies the page's body, and the stylesheets loaded by URL)
_STYLE = """
.pyri-image-editor .tui-image-editor-header-logo,
.pyri-image-editor .tui-image-editor-header-buttons { display: none !important; }
.pyri-image-editor .tui-image-editor-container { font-family: inherit; }
.pyri-image-editor .tui-image-editor-container .tui-image-editor-help-menu.top { top: 8px; }
"""


async def load_image_editor(core):
    """Load TOAST UI Image Editor once. Its usage statistics (a Google Analytics ping) are turned off"""
    if getattr(js.window, "tui", None) is None:
        js.window.tui = to_js2({})
    js.window.tui.usageStatistics = False
    loader = core.js_loader
    await loader.load_js_src(_COLOR_PICKER + ".css")
    await loader.load_js_src(_IMAGE_EDITOR + ".css")
    await loader.load_js_src(_COLOR_PICKER + ".js")
    await loader.load_js_src(_IMAGE_EDITOR + ".js")


def _db(core):
    return core.device_manager.get_device_subscription("variable_storage").GetDefaultClient()


def _carried_tags(tags):
    return [t for t in tags if t.split(":", 1)[0] not in _SOURCE_ONLY_TAG_CATEGORIES]


class ImageEditorDialog:
    """One editor dialog.

    variable_name: the variable to save over, or None for a new variable. new_name, new_tags, new_doc: the new
    variable that Create (variable_name None) adds. tags, doc: what "Save as New" gives the new variable."""

    def __init__(self, core, image_url, fmt, variable_name=None, value=None, config=None, tags=(), doc="", new=None):
        self.core = core
        self.vue = None
        self.editor = None
        self.image_url = image_url
        self.fmt = fmt if fmt in ("png", "jpeg") else "png"
        self.variable_name = variable_name
        self.value = value
        self.config = config
        self.tags = list(tags)
        self.doc = doc or ""
        # (name, tags, doc) of the variable Create adds
        self.new = new
        self._closing = False
        self._proxies = []

    @property
    def is_new(self):
        return self.variable_name is None

    def title(self):
        if self.is_new:
            return f'New Image "{self.new[0]}"'
        title = f'Edit Image "{self.variable_name}"'
        return title + (f" (configuration: {self.config})" if self.config is not None else "")

    def init_vue(self, vue):
        self.vue = vue

    def _data(self):
        return getattr(self.vue, "$data")

    def _hide(self):
        self._closing = True
        getattr(self.vue, "$bvModal").hide("pyri_image_editor")

    # ---- The editor ----

    def handle_shown(self, *args):
        self.core.create_task(self._create_editor())

    async def _create_editor(self):
        try:
            await load_image_editor(self.core)
            el = js.document.getElementById("pyri_image_editor_el")
            style = js.document.createElement("style")
            style.textContent = _STYLE
            el.parentElement.appendChild(style)
            host = el.parentElement
            w = max(int(host.clientWidth), 400)
            h = max(int(host.clientHeight), 400)
            options = {
                "includeUI": {
                    "theme": _THEME,
                    "menu": _MENU,
                    "uiSize": {"width": f"{w}px", "height": f"{h}px"},
                    "menuBarPosition": "bottom",
                },
                "cssMaxWidth": max(w - 80, 200),
                "cssMaxHeight": max(h - 240, 200),
                "usageStatistics": False,
                "selectionStyle": {"cornerSize": 16, "rotatingPointOffset": 40},
            }
            self.editor = js.tui.ImageEditor.new(el, to_js2(options))
            # For scripts and tests, as the camera view's pyriImageView
            el.pyriImageEditor = self.editor
            result = await self.editor.loadImageFromURL(self.image_url, "image")
            ui = getattr(self.editor, "ui", None)
            if ui is not None:
                ui.resizeEditor(
                    to_js2(
                        {
                            "imageSize": {
                                "oldWidth": result.oldWidth,
                                "oldHeight": result.oldHeight,
                                "newWidth": result.newWidth,
                                "newHeight": result.newHeight,
                            }
                        }
                    )
                )
                ui.activeMenuEvent()
            self.editor.clearUndoStack()
            on_change = create_proxy(lambda *a: self._update_size())
            self._proxies.append(on_change)
            self.editor.on("undoStackChanged", on_change)
            self._update_size()
            self._data().ready = True
        except Exception:
            traceback.print_exc()
            dialogs.alert(f"Opening the image editor failed:\n\n{traceback.format_exc()}")

    def _update_size(self):
        try:
            size = self.editor.getCanvasSize()
            self._data().size_text = f"{int(size.width)} × {int(size.height)}"
        except Exception:
            pass

    def _changed(self):
        try:
            return self.editor is not None and not self.editor.isEmptyUndoStack()
        except Exception:
            return False

    def _export(self, fmt):
        """(the image's bytes, width, height) in fmt"""
        editor = self.editor
        # Leave the current tool (an unapplied crop box, ...) and the zoom, which the export would otherwise show
        for f in ("stopDrawingMode", "discardSelection", "resetZoom"):
            if getattr(editor, f, None) is not None:
                try:
                    getattr(editor, f)()
                except Exception:
                    traceback.print_exc()
        options = {"format": fmt}
        if fmt == "jpeg":
            options["quality"] = _JPEG_QUALITY
        url = editor.toDataURL(to_js2(options))
        size = editor.getCanvasSize()
        data = data_url_bytes(url)
        if image_format(data) != fmt:
            raise ValueError(f"The browser did not make a {fmt.upper()} image")
        return data, int(size.width), int(size.height)

    # ---- Saving ----

    def handle_save(self, *args):
        self.core.create_task(self._save(self.is_new))

    def handle_save_new(self, *args):
        self.core.create_task(self._save(True))

    async def _new_name(self):
        existing = await name_sources.global_items(self.core, tags=["kind:image"])
        all_names = {i["name"] for i in await name_sources.global_items(self.core)}
        while True:
            name = await dialogs.select_name(
                "New image name (the existing images are listed)", existing, new_name_regex=_NAME_RE
            )
            if name is None or name not in all_names:
                return name
            await dialogs.alert(f"'{name}' already exists. Enter a new name, or use Save to replace this image.")

    async def _save(self, as_new):
        data = self._data()
        if data.busy:
            return
        data.busy = True
        try:
            fmt = str(data.save_format)
            img_bytes, w, h = self._export(fmt)
            db = _db(self.core)
            if as_new:
                if self.is_new:
                    name, tags, doc = self.new
                else:
                    name = await self._new_name()
                    if name is None:
                        return
                    tags, doc = _carried_tags(self.tags), self.doc
                img = new_compressed_image(RRN, db, img_bytes, w, h)  # noqa: F405
                var_consts = RRN.GetConstants("tech.pyri.variable_storage", db)  # noqa: F405
                await db.async_add_variable3(
                    new_variable_definition(
                        RRN,  # noqa: F405
                        db,
                        "globals",
                        name,
                        COMPRESSED_IMAGE,
                        RR.VarValue(img, COMPRESSED_IMAGE),  # noqa: F405
                        list(tags),
                        persistence=var_consts["VariablePersistence"]["const"],
                        doc=doc,
                    ),
                    False,
                    None,
                )
                if not self.is_new:
                    dialogs.alert(f'Image "{name}" saved')
            else:
                img = new_compressed_image(RRN, db, img_bytes, w, h, old=self.value)  # noqa: F405
                value = RR.VarValue(img, COMPRESSED_IMAGE)  # noqa: F405
                if self.config is not None:
                    await db.async_setf_variable_value_for_configuration(
                        "globals", self.variable_name, self.config, value, None
                    )
                else:
                    await db.async_setf_variable_value("globals", self.variable_name, value, None)
                self.value = img
            self._hide()
        except Exception:
            traceback.print_exc()
            dialogs.alert(f"Saving the image failed:\n\n{traceback.format_exc()}")
        finally:
            data.busy = False

    # ---- Closing ----

    def handle_cancel(self, *args):
        getattr(self.vue, "$bvModal").hide("pyri_image_editor")

    def handle_hide(self, evt, *args):
        if self._closing or not self._changed():
            return
        evt.preventDefault()
        self.core.create_task(self._confirm_close())

    async def _confirm_close(self):
        if await dialogs.confirm("Discard the changes to the image?", ok_text="Discard", cancel_text="Keep Editing"):
            self._hide()

    def handle_hidden(self, *args):
        try:
            if self.editor is not None:
                self.editor.destroy()
                self.editor = None
        except Exception:
            traceback.print_exc()
        for p in self._proxies:
            try:
                p.destroy()
            except Exception:
                pass
        self._proxies = []
        try:
            el = getattr(self.vue, "$el")
            el.parentElement.removeChild(el)
        except Exception:
            traceback.print_exc()


def show_image_editor(dialog_obj: ImageEditorDialog):
    """Show the editor dialog for dialog_obj"""
    dialog_html = (
        importlib.resources.files(__package__).joinpath("image_editor_dialog.html").read_text(encoding="utf-8")
    )
    el = js.document.createElement("div")
    el.id = "pyri_image_editor_dialog_wrapper"
    append_dialog_element(el)
    vue = js.Vue.new(
        to_js2(
            {
                "el": "#pyri_image_editor_dialog_wrapper",
                "template": dialog_html,
                "data": {
                    "title": dialog_obj.title(),
                    "is_new": dialog_obj.is_new,
                    "ready": False,
                    "busy": False,
                    "size_text": "",
                    "save_format": dialog_obj.fmt,
                    "format_options": _FORMAT_OPTIONS,
                },
                "methods": {
                    "handle_shown": dialog_obj.handle_shown,
                    "handle_hide": dialog_obj.handle_hide,
                    "handle_hidden": dialog_obj.handle_hidden,
                    "handle_cancel": dialog_obj.handle_cancel,
                    "handle_save": dialog_obj.handle_save,
                    "handle_save_new": dialog_obj.handle_save_new,
                },
            }
        )
    )
    dialog_obj.init_vue(vue)
    getattr(vue, "$bvModal").show("pyri_image_editor")
    return dialog_obj


# ---- Opening ----


async def do_show_edit_image_dialog(variable_name: str, core):
    try:
        db = _db(core)
        info = await db.async_getf_variable_info("globals", variable_name, None)
        config = info.configuration if info.per_configuration else None
        if config is not None:
            value = await db.async_getf_variable_value_for_configuration("globals", variable_name, config, None)
        else:
            value = await db.async_getf_variable_value("globals", variable_name, None)
        img = value.data
        fmt = image_format(img.data)
        show_image_editor(
            ImageEditorDialog(
                core,
                compressed_image_data_url(img),
                fmt,
                variable_name=variable_name,
                value=img,
                config=config,
                tags=[str(t) for t in info.tags],
                doc=info.doc or "",
            )
        )
    except Exception:
        traceback.print_exc()
        dialogs.alert(f'Opening image "{variable_name}" failed:\n\n{traceback.format_exc()}')


def show_edit_image_dialog(variable_name: str, core):
    core.create_task(do_show_edit_image_dialog(variable_name, core))


def _blank_image_url(width: int, height: int, color: str) -> str:
    canvas = js.document.createElement("canvas")
    canvas.width = width
    canvas.height = height
    ctx = canvas.getContext("2d")
    ctx.fillStyle = color
    ctx.fillRect(0, 0, width, height)
    return canvas.toDataURL("image/png")


async def _ask_start(core, new_name):
    """The image a new image starts from: (data URL, format), or None if canceled"""
    images = await name_sources.global_items(core, tags=["kind:image"])
    sources = []
    if images:
        sources.append(("global", "An image in Globals"))
    sources += [("file", "An image file (PNG or JPEG)"), ("blank", "A blank image")]
    fields = [
        {"name": "source", "label": "Start from", "type": "select", "options": sources, "value": sources[0][0]},
        {"name": "width", "label": "Width (blank image)", "type": "number", "value": 640},
        {"name": "height", "label": "Height (blank image)", "type": "number", "value": 480},
        {"name": "color", "label": "Color (blank image)", "type": "color", "value": "#ffffff"},
    ]
    error = None
    while True:
        values = await dialogs.form(f'New image "{new_name}"', fields, error=error)
        if values is None:
            return None
        for f in fields:
            f["value"] = values.get(f["name"], f["value"])
        source = values["source"]
        if source == "global":
            name = await dialogs.select_name("Start from the image", images, allow_new=False)
            if name is None:
                continue
            value = await _db(core).async_getf_variable_value("globals", name, None)
            return compressed_image_data_url(value.data), image_format(value.data.data)
        if source == "file":
            picked = await core.open_file("image/png,image/jpeg,.png,.jpg,.jpeg")
            if picked is None:
                continue
            filename, data = picked
            fmt = image_format(data)
            if not fmt:
                error = f"{filename} is not a PNG or JPEG image"
                continue
            return bytes_data_url(data, fmt), fmt
        try:
            w, h = int(float(values["width"])), int(float(values["height"]))
        except (TypeError, ValueError):
            error = "The width and height must be numbers"
            continue
        if not (1 <= w <= 8192 and 1 <= h <= 8192):
            error = "The width and height must be from 1 to 8192"
            continue
        return _blank_image_url(w, h, values.get("color") or "#ffffff"), "png"


async def do_show_new_image_dialog(new_name: str, variable_tags, core, doc="Image"):
    try:
        start = await _ask_start(core, new_name)
        if start is None:
            return
        url, fmt = start
        show_image_editor(ImageEditorDialog(core, url, fmt, new=(new_name, list(variable_tags), doc)))
    except Exception:
        traceback.print_exc()
        dialogs.alert(f'Creating image "{new_name}" failed:\n\n{traceback.format_exc()}')


def show_new_image_dialog(new_name: str, variable_type: str, variable_tags, core):
    core.create_task(do_show_new_image_dialog(new_name, variable_tags, core))
