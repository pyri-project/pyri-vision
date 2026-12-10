"""Where the vision dialogs add their Vue elements"""

import js

try:
    from pyodide.ffi import jsnull
except ImportError:  # Pyodide before 0.26 converts JavaScript null to None
    jsnull = None


def append_dialog_element(el):
    """Add a dialog's element to the page: the WebUI app's element (the WebUI no longer has the #wrapper element the
    dialogs used), else the body"""
    for host_id in ("wrapper", "pyri-webui-browser-app"):
        host = js.document.getElementById(host_id)
        if host is not None and host is not jsnull:
            host.appendChild(el)
            return
    js.document.body.appendChild(el)
