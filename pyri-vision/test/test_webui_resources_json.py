"""The webui_resources.json of pyri-vision: what pyri-webui-install installs for the browser"""

import importlib.resources
import json

import pytest


def test_webui_resources_json():
    resources = json.loads(importlib.resources.files("pyri.vision").joinpath("webui_resources.json").read_text())
    assert resources["browser_packages"] == ["pyri-vision-browser"]
    plugins = pytest.importorskip("pyri.webui_resources.plugins")
    plugins.validate_resources(resources, "pyri-vision")
