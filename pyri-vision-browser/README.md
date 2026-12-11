<p align="center">
<img src="./doc/figures/pyri_logo_web.svg" height="200"/>
</p>

# PyRI Robotics Programming Environment Vision Browser Package

This package is part of the PyRI project. See https://github.com/pyri-project/pyri-core#documentation for documentation. This package is included in the `pyri-robotics-superpack` Conda package.

The `pyri-vision-browser` package contains camera viewers and variable editors for the WebUI.

**This package is not installed using `pip` or used on the host machine**. It must be installed into the WebUI server `wheels` directory. See https://github.com/pyri-project/pyri-core/tree/master/pyri-webui-server#static-data-directory

## WebUI Panels

This package contains the following WebUI panels:

* Vision
  * Camera List
  * Camera Viewers

## WebUI Variable Editors

This package contains the following WebUI variable editors:

* Calibrate Camera Intrinsic Parameters
* Calibrate Camera Extrinsic Parameters
* Calibrate Robot Origin Parameters
* New Image template
* New Image ROI
* Image editor: opens image globals (`com.robotraconteur.image.CompressedImage`) and creates new ones (New Variable > Image, from an image global, a PNG or JPEG file, or a blank image)

## Image Editor

Opening an image global in Globals shows it in the image editor, built on [TOAST UI Image Editor](https://github.com/nhn/tui.image-editor) (MIT license; installed by `pyri-webui-install` from `pyri-vision`'s `webui_resources.json`). Its menus resize, crop, flip and rotate the image, draw freehand and straight lines, add shapes, icons and text, mask it with another image, and apply filters, with undo and redo.

* **Save** replaces the image (image templates and captured images included), as PNG or JPEG (the "Save as" list; the image's own format by default).
* **Save as New...** adds a new image global, with the same `kind:` tags (not the capture's bundle tags).
* **Cancel** asks before discarding changes.

The editor's usage statistics (a Google Analytics ping) are turned off, and its logo (loaded from TOAST's CDN) is not shown.

## Calibration Target

The calibration routines use a chessboard calibration target. It is expected to have the following parameters:

```
width = 7 squares
height = 6 squares
square_size=0.03 m
```

## Acknowledgment

This work was supported in part by Subaward No. ARM-TEC-19-01-F-24 from the Advanced Robotics for Manufacturing ("ARM") Institute under Agreement Number W911NF-17-3-0004 sponsored by the Office of the Secretary of Defense. ARM Project Management was provided by Christopher Adams. The views and conclusions contained in this document are those of the authors and should not be interpreted as representing the official policies, either expressed or implied, of either ARM or the Office of the Secretary of Defense of the U.S. Government. The U.S. Government is authorized to reproduce and distribute reprints for Government purposes, notwithstanding any copyright notation herein.

This work was supported in part by the New York State Empire State Development Division of Science, Technology and Innovation (NYSTAR) under contract C160142.

![](doc/figures/arm_logo.jpg) ![](doc/figures/nys_logo.jpg)

PyRI is developed by Rensselaer Polytechnic Institute, Wason Technology, LLC, and contributors.
