# Scan

Formerly **ScanFoundry** and **Inspire Fusion**. Open **Scan** from Start or the desktop. Both shortcuts use the same window for scanning, calibration and review. Existing recordings, calibration files and `inspire.cmd` commands still work.

Scan is an independent Windows application for laser-line 3D scanning with a Revopoint INSPIRE 2. The C++ desktop app handles USB capture, marker tracking, multi-view reconstruction and mesh review. You can scan from the desktop or let an agent control the same session through a JSON command line.

**Source release for Windows x64.** A live scan requires a compatible, verified `calibration.json` for your specific scanner. This repository does not contain that file, a prebuilt executable, firmware, an SDK or example scans. The plate wizard refines an existing calibration. It cannot create the initial camera and laser model.

[Build and setup](BUILDING.md) · [Scanning guide](GUIDE.md) · [Agent commands](GUIDE.md#agent-commands) · [Licenses and credits](THIRD_PARTY.md)

## What it does

- Capture 11 parallel laser lines directly over USB. The detector handles bright and weak reflections in the same frame. Choose the size and number of parts once.
- Follow the part in 3D alongside a live camera view and distance gauge. The coverage colors show where measurements agree across frames. Inspect with a mouse or SpaceMouse.
- Revisit a scan, add a second pass, review the depth estimates and export a spaced point cloud or triangle mesh in millimetres. Keep the original NPZ recording to rebuild it with different settings.
- Share a session between one desktop and a local command-line client. Agents can inspect saved recordings without starting the camera.

## Before you scan

Use an authorized scanner and only calibration data you have permission to use. Read the manufacturer's [INSPIRE 2 guide](https://download.revopoint3d.com/support/download/inspire2/inspire2-quickstartguide-en-v1.1-20251107.pdf#page=9). Warm the scanner for 10 minutes before parallel-line scanning or calibration. Aim it at the workpiece and away from people. **Start preview** activates the scanner. Keep a person present during capture, including agent-controlled sessions.

1. [Build the desktop app](BUILDING.md) and check your local calibration. Open **Scan** from Start or run `Scan.exe` from the build folder. Close other scanner clients before starting preview.
2. Select an object preset and keep the part fixed relative to its markers. Use **Free movement** when changing the camera angle. Use **Fixed + turntable** only for a stationary camera and steady rotation.
3. Choose **Start preview**, then **Scan**. Check tracking, range and the coverage map as you move. Choose **Stop and save** before reviewing the scan.
4. In **Review**, use **Lasso** and **Delete** to remove unwanted points through all depths. Ctrl+Z undoes a cut. **Combine scans** adds one or more overlapping recordings. These edits affect the session and leave the source files intact.
5. Choose **Preview mesh**, then **Save mesh (.ply)**. Optional controls are under **Settings**. Press **C** to compare two reconstructions. Keep your source NPZ files for future changes.

See [scanning a small part](GUIDE.md#scan-a-small-part) and [combining views](GUIDE.md#combining-views) for the full workflow.

## Offline commands

Run these in PowerShell from the project folder after building. The first two commands show the installed build and object presets. The surface study compares local fitting with three fixed widths on simulated parts using the local calibration. The remaining commands expect a saved recording. None starts a camera session.

```powershell
.\inspire.cmd version
.\inspire.cmd objects
.\inspire.cmd accuracy --surface-study
.\inspire.cmd inspect latest
.\inspire.cmd coverage latest
.\inspire.cmd mesh latest --object small --dry-run
.\inspire.cmd mesh latest --object small --feature-mm 0.30 --dry-run
```

The default capture directory is `../Exports/Inspire Fusion/Laser/` relative to the executable folder. The agent interface preserves 100 GB of free space for disk writes. For session controls and the distinction between **Preview** and **Record**, see the [CLI guide](GUIDE.md#agent-commands).

## Limits

This is experimental scanning software tested on one INSPIRE 2 setup. Blue coverage indicates repeated agreement, which can still include systematic error. Reflective faces, recesses, moving markers and occluded surfaces can leave gaps or introduce bias. A mesh can have disconnected pieces and open edges. Check dimensions against independent measurements and inspect the underside before using a model for a fit.

## Project and license

The desktop and scanner engine are in [desktop.cpp](desktop.cpp), [window.hpp](window.hpp), [engine.hpp](engine.hpp), [stereo.hpp](stereo.hpp) and [mesh.hpp](mesh.hpp). The [command-line client](inspire.py) uses Python. The [optional saved-project importer](GUIDE.md#legacy-revo-project-importer) is separate from direct scanning.

Scan is licensed under [AGPL-3.0-or-later](LICENSE). It builds on work by [INSPIRE 2 Forge](https://github.com/vybesforge/revopointinspire2-forge) and [PointYoink v2](https://github.com/datboip/point-yoink-v2). See [third-party notices](THIRD_PARTY.md) for attribution, upstream revisions and dependency terms.

Revopoint, INSPIRE 2 and Revo Scan are names of their respective owners. This project is independent and has no affiliation with or endorsement from Revopoint.
