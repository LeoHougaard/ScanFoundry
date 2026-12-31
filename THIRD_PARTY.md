# Third-party notices

Inspire Fusion is distributed as source under the [GNU Affero General Public License, version 3 or later](LICENSE). Upstream material retains its original license and notices. No compiled dependency or proprietary scanner software is distributed here.

## Community projects

- **[INSPIRE 2 Forge](https://github.com/vybesforge/revopointinspire2-forge/tree/e6ecb808af6c962edd2995ebaf5e5f7f2e3dce3a)** by vybesforge and contributors, [Apache License 2.0](notices/INSPIRE-2-Forge-LICENSE). Its [protocol documentation](https://github.com/vybesforge/revopointinspire2-forge/blob/e6ecb808af6c962edd2995ebaf5e5f7f2e3dce3a/protocol.md) informed the USB framing and camera modes. Inspire Fusion implements the controls in [control.h](control.h) using Windows HID reports, fixed presets and a Windows report ID. The [diagnostic reader](sensor.cpp) uses Windows Media Foundation.
- **[PointYoink v2](https://github.com/datboip/point-yoink-v2/tree/529638153277690b013e76bb931c3439f485434b)** by datboip and contributors, [AGPL-3.0-or-later](LICENSE). The optional importer includes [scanner/frames_dataset.py](https://github.com/datboip/point-yoink-v2/blob/529638153277690b013e76bb931c3439f485434b/scanner/frames_dataset.py) unchanged as [pointyoink_frames.py](pointyoink_frames.py). [frames.py](frames.py) uses the format definitions and helpers for reading saved projects.

## Design references

The native implementations in this project are independent. These resources informed the design.

- [Potree point cloud shader](https://github.com/potree/potree/blob/develop/src/materials/shaders/pointcloud.vs) and [Schütz's point rasterizer](https://github.com/m-schuetz/compute_rasterizer) cover projection-dependent point size and depth visibility. Inspire Fusion selects measured samples per screen cell and draws smaller marks for provisional coverage.
- The [PCL resampling tutorial](https://pointclouds.org/documentation/tutorials/resampling.html) discusses fitting local surfaces to noisy measurements. Inspire Fusion checks multiple neighborhood sizes against disjoint groups of camera frames.
- [Blender viewport shading](https://docs.blender.org/manual/en/5.0/editors/3dview/display/shading.html) illustrates cavity lighting. Here **Relief light** uses signed offsets computed from connected triangles to shade the existing mesh.

## Build dependencies

Users provide these components separately. Review the licenses for your own versions before distributing a build. The source license does not grant redistribution rights to separately licensed libraries, drivers, calibration data or SDKs.

| Component | Reference |
| --- | --- |
| OpenCV 4.6 | [Copyright](notices/OpenCV-COPYRIGHT) and [Apache License 2.0](notices/OpenCV-LICENSE) |
| libjpeg-turbo | [License overview](notices/LICENSE.md) and [Independent JPEG Group notices](notices/README.ijg) |
| zlib | [zlib license](notices/zlib-LICENSE) |
| Intel IPP / IPPICV | Terms supplied with the specific binary dependency used by your OpenCV build |
| OpenCL headers, GPU driver, Windows SDK and VC runtime | Terms accompanying each installation |

This software is based in part on the work of the Independent JPEG Group.

Python packages, including NumPy, OpenCV for Python, Pillow and VTK, are installed separately. Their code is not included in this repository.

Product names identify compatible devices, software and file formats. Their trademarks belong to their respective owners.
