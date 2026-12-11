# PyRI Vision

Optional PyRI packages for cameras and computer vision: camera viewer, calibration, template matching and ArUco detection. This repository is part of the PyRI Robotics Programming Environment: see [pyri-core](https://github.com/pyri-project/pyri-core) for the project and its [documentation](https://github.com/pyri-project/pyri-core#documentation).

| Folder | Package |
|---|---|
| [pyri-vision](pyri-vision) | Plugins and services for cameras and computer vision, blocks and sandbox functions |
| [pyri-vision-browser](pyri-vision-browser) | The WebUI panels and dialogs for cameras and vision, runs in the browser |

Each package is released on PyPI on its own. Install with:

```
python -m pip install pyri-vision
pyri-webui-install
```

`pyri-webui-install` installs the matching `pyri-vision-browser` for the WebUI.

Blocks and functions reference: [vision_blocks_functions.md](pyri-vision/doc/vision_blocks_functions.md)
