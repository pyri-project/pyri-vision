"""The vision subtools of the PyRI MCP server (pyri-mcp), through the pyri.plugins.mcp_tools plugin type: images the
model can look at, and captures saved to globals"""

from typing import Annotated

import cv2

from pyri.plugins.mcp_tools import McpImage, McpTool, McpToolContext, PyriMcpToolsPluginFactory

from .variable_formats import COMPRESSED_IMAGE, IMAGE_TYPES, _encode, _to_array

MaxSize = Annotated[
    int, "The largest width or height of the image you see, in pixels: a larger image is scaled down (64 to 2048)"
]
Camera = Annotated[str, "The camera's device nickname"]


def _shown(ctx, datatype, value, max_size) -> dict:
    """The image's size, and the image scaled down to max_size as a JPEG the model sees"""
    max_size = int(max_size)
    if not 64 <= max_size <= 2048:
        raise ValueError(f"max_size must be between 64 and 2048, not {max_size}")
    arr = _to_array(ctx, datatype, value)
    h, w = arr.shape[:2]
    scale = min(1.0, max_size / max(h, w))
    if scale < 1.0:
        arr = cv2.resize(arr, (max(1, round(w * scale)), max(1, round(h * scale))), interpolation=cv2.INTER_AREA)
    return {"width": w, "height": h, "image": McpImage(_encode("jpeg", arr, 85), "image/jpeg")}


def view_camera(ctx: McpToolContext, camera: Camera = "camera", max_size: MaxSize = 1024) -> dict:
    """What a camera sees now: a frame you can look at (scaled down to max_size). Saves nothing:
    vision.capture_image saves a capture to a global."""
    img = ctx.device(camera).capture_frame_compressed()
    return {"camera": camera, **_shown(ctx, COMPRESSED_IMAGE, img, max_size)}


def view_image(
    ctx: McpToolContext,
    name: Annotated[str, "The global's name (list_globals with kind:image lists the images)"],
    max_size: MaxSize = 1024,
) -> dict:
    """A stored image (a global variable holding an image, such as a capture) that you can look at (scaled down to
    max_size)"""
    v = ctx.variable_storage().getf_variable_value("globals", name)
    datatype = getattr(v, "datatype", None)
    if datatype not in IMAGE_TYPES:
        raise ValueError(f'The global "{name}" holds {datatype}, not an image')
    return {"name": name, **_shown(ctx, datatype, v.data, max_size)}


def capture_image(
    ctx: McpToolContext,
    global_name: Annotated[str, "The global to save the image to (it must not exist yet)"],
    camera: Camera = "camera",
    save_system_state: Annotated[
        bool,
        "Also save the system state (the robots' joint positions, ...) to <global_name>_state, with the image in the "
        "bundle <global_name>, as camera calibrations need",
    ] = True,
    show: Annotated[bool, "Also return the image, to look at"] = False,
    max_size: MaxSize = 1024,
) -> dict:
    """Capture an image from a camera and save it to a global (kind:image), as the WebUI's camera viewer does. Returns
    the globals it saved and, with show, the image."""
    viewer = ctx.device("vision_camera_viewer").get_camera_viewer(camera)
    img = viewer.save_to_globals(global_name, bool(save_system_state))
    ret = {"camera": camera, "image_global": global_name}
    if save_system_state:
        ret["state_global"] = f"{global_name}_state"
        ret["bundle"] = global_name
    shown = _shown(ctx, COMPRESSED_IMAGE, img, max_size)
    ret["width"], ret["height"] = shown["width"], shown["height"]
    if show:
        ret["image"] = shown["image"]
    return ret


class VisionMcpToolsPluginFactory(PyriMcpToolsPluginFactory):
    def get_plugin_name(self):
        return "pyri-vision"

    def get_tool_prefix(self):
        return "vision"

    def get_tools(self):
        return [
            McpTool("view_camera", view_camera, "read", "client"),
            McpTool("view_image", view_image, "read", "client"),
            McpTool("capture_image", capture_image, "write", "client"),
        ]


def get_mcp_tools_factory():
    return VisionMcpToolsPluginFactory()
