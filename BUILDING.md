# Building ScanFoundry

This repository contains the Windows application source. The desktop and the offline reconstruction engine share one executable. The command-line launcher and analysis tools use Python. The native desktop can run without Python.

## Windows build

Use an x64 machine with AVX2, Visual Studio 2022 C++ Build Tools, a Windows SDK, the x64 VC++ runtime and a graphics driver with OpenCL 1.2 support. The desktop uses Windows Media Foundation and HID. The mesher loads OpenCL from the system graphics driver.

The 3D viewer uses the Windows SDK's Direct3D 11, DXGI and DirectComposition libraries for synchronized presentation. It falls back to a buffered GDI copy if the driver cannot create the composition surface.

The tested configuration uses an existing **Release x64** build of OpenCV 4.6 with IPP, libjpeg-turbo and zlib. Bring these dependencies separately. The build script expects a prefix with this layout.

```text
include/
    opencv2/
    turbojpeg.h
    zlib.h
lib/
    turbojpeg-static.lib
    zlib.lib
staticlib/
    opencv_world460.lib
    ippiw.lib
    ippicvmt.lib
```

Use the x64 Native Tools Command Prompt or a PowerShell session with the default Visual Studio 2022 Build Tools installation. Set the paths below to your own directories. The OpenCL include directory must contain `CL/cl.h`.

```powershell
$env:INSPIRE_DEPS = 'C:\deps\inspire\x64'
$env:INSPIRE_OPENCL_INCLUDE = 'C:\deps\OpenCL-Headers'
.\build-native.cmd
```

The script writes `ScanFoundry.exe` into the source folder. Close any instance running from **that folder** before rebuilding. Keep `surface.cl` beside the executable. For an existing compatible dependency cache, the script can also discover `%LOCALAPPDATA%\Inspire Fusion\build-deps\build\OrcaSlicer_dep\usr\local` and the matching OpenCL headers. Other library layouts or versions may need changes to [build-native.cmd](build-native.cmd). No dependencies are downloaded by the build.

To install the current build for your Windows account, run the following command in the same folder.

```powershell
.\install-shortcuts.ps1
```

This gives Start and the desktop one **ScanFoundry** link each. It verifies both links before moving older Inspire Fusion shortcuts for this folder to `build\shortcut-backups`. The old Laser and Calibrate links are redundant. Use **Scan → Calibrate** in the app. If upgrading an old checkout, keep any previous `InspireFusion.exe` as a non-executable backup after checking the new build.

Run `.\inspire.cmd version` to see the build number without opening the scanner. The build uses the local year, month, day and time in 24-hour format. The window title and Windows file properties carry the same number.

The optional [sensor probe](sensor.cpp) is built separately with `.\build-sensor.cmd`. It is unnecessary for the desktop.

## Calibration is local

For direct capture, supply a verified, compatible `calibration.json` for the connected device beside `ScanFoundry.exe`. Use only data you are authorized to use. The project cannot supply your scanner's calibration. If you do not have it, start with the offline checks below. Do not use another unit's coefficients.

The [stereo reader](stereo.hpp) expects the following fields. Dimensions describe the file layout and do not establish that a calibration is accurate.

| Field | Meaning |
| --- | --- |
| `L`, `R` | Each has 25 numeric entries defining lens and rectification parameters for one camera. |
| `Q` | A 4 Ãƒâ€” 4 stereo reprojection matrix for the rectified camera pair. |
| `lines` | The laser model uses the first 11 lines, 5 vertical bands per line and 8 values per band. |

The desktop can save a local correction in `%LOCALAPPDATA%\Inspire Fusion\plate-profile.json`. [Guided calibration](GUIDE.md#guided-calibration) checks that correction against other views. It relies on the base calibration and does not change scanner firmware.

## Offline checks

Use a 64-bit Python environment with `python.exe` on PATH. Python 3.14 was used for the development checks. The launcher uses the active interpreter. The following synthetic block checks need NumPy and OpenCV for Python and run without a camera, driver, executable or calibration file.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install numpy opencv-python-headless
.\.venv\Scripts\python.exe -B -m unittest -v test_block
```

After building the executable, run `.\inspire.cmd objects` from the project folder to print the native presets without opening the scanner. With the correct calibration installed, `.\inspire.cmd check` exercises the hidden viewer, GPU and calibration reader. Neither command starts capture.

The optional recordings for dashboard and masked block evaluation stay local. The ignored `fixtures.local.json` can identify the dashboard fixture by filename and the original masked reference by SHA-256. Never apply those fixed regions to a different scan.

The full offline suite needs the built executable, a compatible calibration, OpenCL, NumPy, OpenCV for Python, Pillow and VTK. Some tests use additional private recordings. Discovery skips tests that need absent scanner files or recordings. The remaining tests still exercise registration, meshing and the missing-calibration error path. Tests that load the laser model require the calibration even for synthetic inputs.

```powershell
.\.venv\Scripts\python.exe -m pip install opencv-python-headless pillow vtk
.\.venv\Scripts\python.exe -B -m unittest discover -v
```

For the Python CLI, activate the environment or run `.\.venv\Scripts\python.exe -B inspire.py` with the same arguments as `inspire.cmd`. Python OpenCV is separate from the C++ libraries. An optional ignored `opencv.local.txt` can point to a trusted, compatible Python site-packages directory when OpenCV is absent from the active environment.

### Test navigation and review

Run these from the build folder with a trusted local scan. Choose a comparison preset different from the one stored in the NPZ. The checks run in a hidden window, leave the camera off and write no scan or mesh files.

```powershell
.\ScanFoundry.exe test-launch "PATH_TO_CAPTURE.npz"
.\ScanFoundry.exe test-orbit "PATH_TO_CAPTURE.npz" --mesh
.\ScanFoundry.exe test-review "PATH_TO_CAPTURE.npz" small
.\ScanFoundry.exe test-present "PATH_TO_CAPTURE.npz"
.\ScanFoundry.exe test-present "PATH_TO_CAPTURE.npz" --fallback
```

`test-orbit` checks mouse gestures and view changes. `test-review` builds two previews and checks camera position, landmarks, settings and recovery after a failed build. `test-present` compares each row of the submitted pane against the complete rendered image during motion and resize. The default check requires a hardware composition surface. The fallback check exercises the buffered copy. Both stop before physical display scanout.

### Test a reconstruction change

With the local optical calibration in place, use the same seed for each build under test. The simulator triangulates noisy stripes on a plane, arc, waves, rounded bead, steps, annular groove and freeform saddle. It sends only camera measurements, poses and tracking metadata to the executable. The evaluator checks the resulting triangles against the hidden analytic surfaces.

```powershell
python -B range_checks.py --simulate --seed 8429 --frames 550
python -B range_checks.py --simulate --seed 8429 --frames 1840
python -B range_checks.py --pair "PATH_TO_CAPTURE.npz" --split 12
```

Check coverage alongside the median and 95th percentile errors. For the groove, also check the recovered depth (0.24 mm) and radius (6.25 mm). The freeform surface tests a ridge that changes width and becomes a depression. The default simulation uses 550 views per shape. Use `--engine` to select another local build with its matching dependencies and the same calibration.

The pair test separates consecutive batches of frames into two recordings. It measures distances between the two reconstructed surfaces in the original marker coordinates. It skips any extra alignment that could hide differences. Use this check for repeatability on unfamiliar parts. A consistent scale error can survive both halves.

## Local data

- Save the original NPZ to retain camera poses and tracked 3D measurements for future reconstructions. Keep a desktop mesh's `.settings.json` beside the PLY to [restore its reconstruction settings](GUIDE.md#rebuild-a-saved-scan).
- Use a dedicated project folder. Exports are stored one level above it under `Exports\Inspire Fusion\Laser`. Desktop state and local session control are under `%LOCALAPPDATA%\Inspire Fusion`.
- Load trusted files only. Keep calibration, captures, diagnostic images, device identifiers, generated binaries and logs out of commits and public issue reports.
- The [legacy importer](GUIDE.md#legacy-revo-project-importer) also uses Tk, VTK and a Python build with SQLite deserialization support. It is optional.
