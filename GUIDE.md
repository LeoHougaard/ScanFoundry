# Using Scan

Start with the [build and calibration requirements](BUILDING.md). Read the [hardware precautions](README.md#before-you-scan) before enabling the camera.

## First run

Open **Scan** from Start or the desktop. Opening it again brings the same window forward. Choose **Capture** for scanning and calibration or **Review** for a saved recording. The title bar and `inspire version` show the build number.

In **Review**, switch views at the top and use **Fit view** or **F** to see the selected area. A single part may open zoomed in on its well-observed surfaces. Zooming changes only the view.

- **Bottom left** groups cleanup and alignment. Use **Lasso** in Coverage or Points, then **Delete**. **Undo** appears after a cut. **Combine scans** adds another recording.
- **Bottom right** groups settings, preview and export. **Settings** opens and closes a side panel. In Points it controls spacing, area and evidence. In Coverage or Mesh it holds the mesh preset, surface, filtering and block check.

Scan was previously called ScanFoundry and Inspire Fusion. Your scans, preferences and local calibration stay in their original folders.

On a 4K display the app opens maximized. Press **F11** to use the whole display. Press **Esc** or **F11** to restore the previous window. The controls and text grow with the available space. Window size does not change scan resolution.

1. Choose **Open** and select a saved scan ending in `.npz` to use its archived poses. If the scan has a companion `_views.bin`, open that file instead to re-run tracking in memory with the latest software. Both options leave the scanner off.
2. To change a saved scan, use the **Mesh preset** in **Review**. For the next recording, use the four cards in **Capture**. Start with **Everyday part** or choose **Small part** for a centered workpiece with fine details. A part can have several finishes.
3. Choose **Coverage** to see which faces need attention, **Points** for a spaced cloud, or **Mesh** for a shaded preview in RAM. All three views share one camera. [Try different reconstructions](#rebuild-a-saved-scan) before choosing **Save mesh (.ply)**.
4. For a new scan, use [Free movement](#scan-a-small-part) if the scanner may move at any time. Keep the part rigid relative to its markers. A stationary object with a moving scanner works too.

**RAM and SSD.** The desktop processes frames in RAM, stops the camera, refines tracking, then saves the scan to disk. The scan report records the combined size of the NPZ, PLY and JSON files in decimal MB. The desktop allows 800 MB for a full recording before starting and checks the actual data size before writing. This budget is a free space check. Shorter or less dense scans usually use less. A mesh is a separate export.

If space is tight, choose **Preview / RAM only → Scan in RAM → Stop and review**. Keep the window open. Viewing, **Check block** and **Preview mesh** work without an export. Use **Save scan** when there is room. An unsaved scan is lost if the app or computer stops unexpectedly.

**Agent storage.** The command-line recorder and exports preserve 100 GB of free space. A normal CLI recording needs an additional 800 MB or 874 MB with diagnostic recording. When an agent initiates recording in a desktop preview with too little space for that reserve, the capture stays in RAM. A user can save it from the desktop. Pausing or stopping a manually recorded scan via the CLI does not change the manual save policy.

## See the scan as it happens

**Start preview** activates the scanner. The three panes appear together for a local scan or when viewing an agent's session.

* **3D / Following scanner** uses the tracked angle and perspective of the left camera. Mint points show raw preview returns before recording. Once recording starts, the color changes gradually from gold through teal to blue as repeat support improves. First sightings stay hidden. Zoom in to separate nearby points. A screen grid limits overlap without moving the samples or changing your scan. A depth check hides the far side across narrow gaps. The display can still show surfaces through large openings. It never fills in missing measurements.
* **Laser camera** shows the left scanner image, detected laser samples and marker rings. Watch the marker count and tracking state. The camera and gauge keep updating while the 3D map is paused. If tracking drops, revisit a familiar area. Unregistered frames never update the map.

The strip under the preview counts **24 directions** around a flat marker plate. Dark segments need another look. Teal means the part was seen from that direction, and the white mark follows the camera. After a complete turn the strip counts directions seen at **two heights**. Aim higher or lower while keeping the same part and its markers together. A second height requires at least 12Â° of separation at that direction. The strip measures where the scanner has been. Inspect the blue map for actual surface coverage, especially the inside of holes.
* **Distance** plots the distribution of optical depths. The white pointer is the filtered median across small image regions. The green band defaults to 250–300 mm, a starting target within the [200–400 mm indoor working range](https://download.revopoint3d.com/support/download/inspire2/inspire2-quickstartguide-en-v1.1-20251107.pdf#page=14). The gauge tells you how far to move to reach the band. A custom near/far filter limits or shifts this band. **Part** uses returns above a detected marker plate, **Center** uses the middle of the image or ROI, and **Surface** uses a broader fallback. **Plate only** and **No signal** mean the part cannot be reliably located. The tool needs usable laser returns to determine direction. Move gently back toward the working range when outside it.

Left-drag to orbit, right- or middle-drag to pan, and scroll to zoom around the center. Your SpaceMouse controls the live cloud too. Orbiting or panning freezes the camera angle for inspection. Use **Follow scanner** to return to the live angle. Zoom alone keeps following. **Reset view** restores the default zoom. Moving the 3D view has no effect on capture. The app samples large clouds for drawing and retains the original counts and scan data. Use [Check the block](#check-the-block) to check a block after scanning.

## Guided calibration

Choose **Capture → Calibrate**. Opening the guide leaves the camera off.

1. Close other scanner apps. Follow the [INSPIRE 2 Quick Start Guide](https://download.revopoint3d.com/support/download/inspire2/inspire2-quickstartguide-en-v1.1-20251107.pdf#page=9) and warm up the powered scanner for 10 minutes. Put the [supplied glass plate](https://store.revopoint3d.com/products/calibration-inspire2) on a flat surface with the pattern up. Stop the turntable. Use even light without strong reflections.
2. Aim down at the center from about 30 cm and keep the scanner away from people. Choose **Begin plate check**. Leave the plate still. Follow the height prompts and move the tilt indicator into the ring. Hold steady for about one second per view. A progress bar fills on each successful view. The first five views estimate the correction. Three different check captures evaluate it.
3. If detection stalls, center the pattern in both cameras, keep the plate flat and reduce glare. Only part of the full grid needs to be visible. The laser session stops after three minutes. **Continue plate check** retains completed positions in the same window. Cancel discards the run.
4. Compare current and proposed residuals. **Apply local profile** appears only if the improvement passes the consistency checks. **Done** leaves the prior settings intact. **Restore factory geometry** removes the local override. Check a separate measured part afterward.

The wizard tests two candidate dot grids, 13 Ã— 13 at 20 mm pitch and 9 Ã— 9 at 25 mm pitch. Grid detection uses central disks, stereo spacing and the plane of the laser returns. It does not decode plate serial numbers or certify a particular plate. Use only the supplied matching plate. Physical performance remains unverified.

New reports also compare the 11 laser traces against a separate plane fitted to the plate dots. The wizard can propose a common stereo disparity correction only if it holds up across three additional views after accounting for differences between lines. It also reports how well rays from each camera intersect fitted laser planes. Those plane fits are diagnostics. Original reports without these observations cannot recover the missing checks.

Corrections to scale, relative line disparity and common disparity apply only in Scan. The scanner firmware, factory calibration file and existing captures are left unchanged. A local profile is tied to the calibration file by checksum. Restore factory geometry before changing devices. The routine does not replace the manufacturer's full camera recalibration or establish accuracy across the entire measurement volume. Grid error measures spans normalized to 100 mm. Line error is a relative disparity residual in pixels. Neither is an absolute object accuracy rating.

Agents can run `inspire calibrate` to open the wizard, `inspire status` during the check and `inspire calibration` to read the applied profile and latest completed report. The user starts capture and chooses whether to apply the result in the desktop window. Reports are saved as Plate_*.json in the laser export folder. A proposed correction in the report can differ from the active profile. The profile ID is recorded with each new scan.

## Inspect a scan with a SpaceMouse

Open a capture or a Scan PLY and bring the window to the foreground. Push the cap sideways or lift it to pan, pull toward you to zoom in, and tilt or twist to orbit and roll the part. **F**, **Fit view** and the Pro's **Fit** button restore the opening view. In a live scan they return to following the scanner. Motion changes only the view. The laser image and plate guide stay fixed.

In the **Mesh** view, press **L** or click **Relief light** to bring out shallow ridges and recesses. Toggle it off to check the same area in standard light. Relief light can emphasize noise along open edges. It changes only the shading. Landmarks, depth, measurements and exported geometry stay the same.

The desktop keeps the same triangles in motion and at rest. Direct3D 11 handles the mesh when available, with a two-sided CPU renderer as a fallback. Large mesh viewports render at half width and height during an orbit or pan. Let go before placing landmarks. The viewer rebuilds full-resolution picking depth when motion stops. The point cloud uses local normals for shading and a depth buffer for visibility. The first direction that saw a dot cannot make it disappear during a manual orbit.

Live and Review use a double-buffered 3D pane on Windows displays that support DirectComposition. It submits a complete image at vertical sync. If that path is unavailable, the viewer falls back to a buffered GDI copy paced by the desktop compositor.

The lower right shows a scale in millimetres for the orthographic review view. **Views...** opens standard angles. Press **1** for the original scan axes, **2** for isometric, **3** for top, **4** for front, **5** for right, **6** for left, **7** for back and **8** for bottom. Reference axes follow the marker plane when available. A standalone PLY uses the file axes.

**Fit view** chooses the opening angle once per file. For a capture it uses confirmed surfaces and the plate when available. For a standalone mesh it estimates the long dimension and better-covered side from triangle areas and directions. Press **1** to return to the file orientation. An exactly edge-on flat sheet appears as an outline. Orbit to see its face before placing landmarks. Starting an orbit on an enlarged, off-center detail can move the rotation center onto the visible surface. A pan or wheel zoom that would lose the part backs out to the previous usable camera.

Run `inspire check` to see `spacemouse_registered`, `spacemouse_connected`, `mouse_raw_registered`, `spacemouse_kmj_mice` and `spacemouse_wheel_filter`. Some 3DxWare KMJ profiles map pitch to a virtual wheel. While both devices are present and the viewport is active, Scan uses [Windows Raw Input](https://learn.microsoft.com/en-us/windows/win32/inputdev/about-raw-input) to identify the source of [wheel packets](https://learn.microsoft.com/en-us/windows/win32/api/winuser/ns-winuser-rawmouse). The viewer ignores KMJ wheel packets and the duplicate Windows wheel message. Your physical mouse wheel still zooms. This leaves other applications and your driver profile alone. The Pro report layout was checked against [PySpaceMouse's device definitions](https://github.com/JakubAndrysek/PySpaceMouse/blob/master/pyspacemouse/devices.toml).

## Choose an object

Open **Capture** and choose **Everyday part**, **Small part**, **Several parts** or **Large object**. The card sets the framing and initial mesh settings. Check **Laser mode** and **Tracking** on the right. Use **Free movement** if the camera may move. Keep markers rigidly attached to the part or its plate. The NPZ records the object preset. Review keeps its own settings.

**Auto surface** runs on every stereo pair. Strong laser matches get first choice. The detector looks for dimmer traces that agree in both cameras and continue along the stripe. Weak matches cannot reuse an accepted stripe location in either eye. This happens within one frame, so moving from a dark grip to a shiny edge does not require a mode change. The selected hardware exposure stays fixed. Saturated areas and missing returns may still need another angle.

During recording, some well-supported dots also receive a small display adjustment. The preview checks whether a local change repeats in separate frame groups. It leaves sparse neighborhoods, discontinuities and repeatable relief alone when the fit is unreliable. The adjustment is limited to 0.055 mm. It changes neither the stored samples nor the coverage counts. **Review** rebuilds from the measurements. The **Machined metal** and **Dark surface** recipes remain available in Review and the CLI.

| Object | CLI | Intended setup | Grid |
| --- | --- | --- | --- |
| Everyday part | `general` | Mixed surfaces, automatic plate detection, balanced plane fit | 0.20 mm |
| Small part | `small` | One centered part on a flat marker plate | 0.12 mm |
| Machined metal | `metal` | Review and CLI, main footprint with lower support | 0.20 mm |
| Dark surface | `dark` | Review and CLI, main footprint with softer weighting | 0.20 mm |
| Several parts | `multiple` | Keeps disconnected pieces inside the plate crop | 0.20 mm |
| Large object | `large` | No plate crop and a coarser grid | 0.50 mm |

These are starting settings. Grid spacing controls sampling density. Measure a known part separately to establish accuracy. **Everyday part** checks that the flat marker plane coincides with repeated returns from a support in at least three quadrants, with a raised object visible over several frames. Only then does it remove the plate and the first millimetre above it. It imposes no radius or upper height. This prevents a large plate from using up the reconstruction grid. A thin part touching the plate may need **Plate crop OFF**. The fixed plate and main footprint presets use a cylinder centered at the average marker position with a 64 mm radius and heights of 1 to 96 mm.

**Everyday part** also checks for a surrounding plate and a raised object before giving the part priority in a crowded laser frame. This works during acquisition. Saved frames still contain at most 1,550 points.

In **Review**, **Machined metal** uses a frame-weighted plane fit. Several pixels in one laser stripe supply one centroid per frame and cell. Reliable poses, different viewing directions and agreement between centroids increase the influence of a surface. Weak observations still contribute around sparse edges. **Small part** uses a finer grid with an incidence-weighted estimate that discounts grazing returns. **Dark surface** uses a balanced fit with softer weighting at 0.20 mm. For separate objects choose **Several parts**.

Try different mesh presets on the same recording. To reproduce the older dark reconstruction settings with the current fitter, use `inspire mesh latest --object dark --cut --pitch 0.35 --estimator standard --confidence 0`. Changing the mesh preset cannot restore laser returns missed during acquisition.

## Read the coverage colors

Dots appear on the second observation. Revisit gaps and **gold** areas from a different angle. **Teal** and then **blue** show stronger repeat support. Each tracked frame contributes at most once per 0.65 mm cell. The score combines repeat count, changes in viewing direction, angular spread, marker fit and scatter. It can fall when new readings disagree. The plate and the first millimetre above it are excluded when a plate is detected.

**Support** averages the scores of all cells seen at least twice across the map, including those out of sight. It measures neither completeness nor accuracy in millimetres. New areas can bring the average down. Inspect the part, including the underside, rather than aiming for 100. A low-gain hint appears when recent frames mostly revisit the same cells with little improvement. Move higher or lower, or stop if the area is already covered. The app rechecks the map after final registration.

The separate **Blue only** filter and CLI blue count retain their original thresholds. They require at least four registered frames, a 2-degree change from the first direction, marker RMS at most 0.32 mm and centroid RMS spread at most 0.30 mm. The continuous display does not change those filters.

The colored dots show where the scanner has evidence. Empty regions may be holes in the part or missing observations. The off-screen side needs a separate inspection. The live 3D map stays in the part coordinate system as the scanner moves. After a mesh build the toggle shows the original scan coverage, including observations outside the mesh crop. Select **Mesh** to place landmarks. Standalone PLY files do not store observation history.

Mouse rotation uses the current screen axes even after tilting or rolling the model. Drag with the left button to turn the part, or the right or middle button to pan. Scroll up to zoom in and down to zoom out, centered on the view. On a mesh, click and release without dragging to mark a landmark. Shift-click removes the last one.

## Review the point cloud

Open the **NPZ**. The PLY saved with each scan contains the registered camera returns. It lacks the individual camera poses and stereo history. **Coverage** shows the original observations. Choose **Points** for a separate cloud with checked depths or **Mesh** for triangles directly from the recording.

Choose **Review → Points → Settings**. **Point spacing** sets minimum separation in a new point cloud. The default is 0.50 mm. The available values range from 0.05 to 2 mm. The app combines samples by location, favors cells supported by more distinct frames, and rejects output points that are too close across cell boundaries. This controls point density. Changing the spacing leaves the input samples, coverage, mesh grid and calibration alone. For a close inspection start at 0.50 mm, then try 0.10 mm if you want a denser cloud. These settings describe separation between points. They give no guarantee about accuracy.

**Settings → Area** lets you inspect a single footprint, all points above the marker plate, or the full scene. When a single well-supported part dominates, the app can start with **Main part**. This may hide disconnected features. Check **Above marker plate** or **Full scene** if something is missing. **Export points** writes the current cloud to a new file. Save an in-memory scan before exporting. In Coverage or Mesh, choose **Settings** for the triangle grid, plate crop, surface method and repeat requirements.

Agents can use `inspire points latest --distance 0.5 --part --evidence adaptive --dry-run`. Omit `--dry-run` to export, omit `--part` to keep other items above the plate, or use `--keep-plate --evidence all` for the unfiltered scene.

## Clean up a scan

1. In **Review**, open the NPZ and orient the part in **Coverage** or **Points**. Choose **Lasso** and drag around stray points. The hatched loop selects through the full depth, including hidden samples and points excluded by the display crop. Press Esc to cancel.
2. Click **Delete** or press the Delete key. The original file stays intact. Use **Undo** or Ctrl+Z to restore samples. Deleting invalidates any existing mesh previews and landmark picks.
3. Click **Preview mesh** and then **Save mesh (.ply)**. To export cleaned points, choose **Points** and **Export points**. Cuts and pass combinations live in the current session. Reopening the original NPZ starts from the original measurements.

## Try Precision on a small part

Choose **Small part** or **Everyday part**. Scan from a few different angles, then stop and save. New desktop captures with either preset start with **Surface → Precision** in Review. Select **Preview mesh**. To compare the same data, choose **Surface → Fine detail**, then **Update preview**. Press **C** to switch between the two results. On a reopened NPZ choose Precision manually. Changing surface settings leaves the saved measurements alone.

Precision is experimental. It starts with Fine detail, groups tracked frames by viewing direction at each supported location and downweights large residuals. Each group must have several effective frames and enough spatial support. The groups can reinforce the same measured deviation or reduce a conflicting one. The additional correction before mesh constraints is capped at 0.045 mm. Sparse regions keep the ordinary fit. Systematic error can remain even where views agree. This option affects the mesh only.

For a CLI comparison run `inspire mesh latest --object small --precision --dry-run` or `inspire block latest --reconstruct metal --precision`. Remove `--precision` for the baseline. `repeat_vertices` counts vertices with an additional proposed correction before mesh constraints. `coverage` reports `repeat_support` on a 0 to 1 scale and `low_recent_gain`.

## Rebuild a saved scan

1. Finish recording or open an **NPZ**. Open **Settings** in Coverage to see the current mesh preset. Open an exported PLY and choose **Open base scan** if the matching NPZ is in the same folder under its original name.
2. Select **Preview mesh** to make a first preview. Zoom in on a feature such as a stamped letter or the rim of a hole. Press **L** for relief lighting.
3. Open **Settings** to pick another mesh preset or change several values together. A star marks a modified preset. The model stays on the last successful build until you choose **Update preview**. **Undo changes** discards pending edits. **Reset** selects the original capture defaults. Older scans without a preset start on **Everyday part**.
4. Switch between **A** and **B** with the buttons or press **C**. Both meshes stay in memory at the same angle and zoom, with separate landmark picks. A new build replaces the other slot. The app warns you if that slot has unsaved picks. Save important meshes and landmarks before replacing a slot, adding a pass or closing the window. A failed build keeps both successful previews.
5. Choose **Save mesh (.ply)** while viewing the version you want. Each save writes a new file with the previewed triangles. For a standard single-pass desktop export, keep the small `.settings.json` next to the PLY. **Open base scan** can restore those settings. Opening the NPZ directly starts with the original capture preset. Add the other passes again for a merged model.

The NPZ stores the retained 3D measurements, camera poses, markers and available tracking history. Each mesh starts from those measurements. Point display density, lighting and earlier mesh edits do not affect them. Laser exposure, sensitivity, missed frames and discarded returns require another recording. A standalone PLY lacks the per-frame data.

**Grid** controls sampling density. **Support** controls how much evidence a surface needs. Raising it can suppress noise and create holes. The fit menu selects Standard, Robust, Incidence or Balanced. **Weight** controls how much confidence affects local surface fitting. For a fair comparison, change one setting at a time.

**Settings → Smallest detail** defaults to **Auto**. To protect a particular feature, choose its width across the surface, such as the width of a groove or a raised stroke. The choices are 0.30, 0.50, 0.80 and 1.20 mm. They set the size of the narrowest local fit. A smaller target can admit more noise. A wider one can soften small features. The width is separate from the height of a bump and from dimensional accuracy.

Use **Precision**, **Fine detail** or **Fine + align** with **Adaptive** or **Blue only**. The menu shows when the grid needs to become finer to give the feature at least two grid intervals. Choosing a coarser incompatible grid resets the width to Auto. Fast, Raw rays, Recorded depth and All returns turn the control off. Areas with too few usable views fall back to the supported estimate. Compare the results with **A** and **B** before exporting.

On wide scans the mesher can process separated patches on the same fine grid, skipping gaps that contain no surface samples. The CLI reports the number of regions in `volume_regions`. If a continuous scene still exceeds the grid budget for a selected width, try **Main footprint** for a single centered part, select a wider detail, or return to **Auto**. Auto can increase the grid spacing to fit. The preview title and `spacing_mm` show the spacing actually used.

## Choose which measurements to use

Use **Settings → Evidence** in Review for both spaced points and the native mesh. **Coverage** keeps all the observations in its original map so you can still see the weak regions.

* **Adaptive** is the default. It keeps blue cells and stable nearby or repeatedly observed detail. For dim faces it also checks for a consistent local plane near three blue cells within 4 mm. A dense stripe on its own cannot confirm a surface. When there are fewer than 24 blue cells, or the map reaches its limit, Adaptive falls back to the returns in the crop and gives a reason.
* **Recorded depth** uses the same Adaptive selection and spacing rules with the new optical checks switched off. Choose this for a comparison with the same scan. Other options such as Fine + align still have their own effect.
* **Blue only** requires the original measurements to come from blue cells before fitting normals or constructing triangles. This can leave larger gaps, especially on shiny faces. It fails explicitly if confidence cannot be established. Plate returns excluded from the coverage map cannot be blue.
* **All returns** includes all eligible observations within the selected crop and any optional repeat filter. This is useful for investigating a missing edge. To disable cropping as well, choose **Plate crop OFF** or pass `--full-scene` to the native mesher.

In **Points**, changing Evidence refreshes the points. In **Mesh**, choose **Update preview** to apply changes. **Point spacing** applies only to the separate point cloud. Previewing keeps the NPZ unchanged and writes no mesh files.

In **Review → Settings → Surface**, use **Fine detail** for a final fit to the measured surface. This is the default for Everyday part, Small part, Machined metal and Dark surface. **Fast** skips that fit. **Fine + align** also tries small frame corrections and reverts to marker poses if the check on reserved patches fails. **Raw rays** skips local planes. **Largest surface only** discards every disconnected piece. Leave it off for assemblies and parts with deep holes unless you have checked what will be lost.

With **Main footprint** and Adaptive or Blue only, the app checks separation in 3D before building the point cloud or fusion grid. When one object dominates, it excludes small groups floating well above the supported surface. The full observation history stays in the NPZ. Choose **Several parts** to keep separate objects or compare with **All returns** to check the unfiltered measurements inside the crop.

### Compare depth from different views

**Adaptive** and **Blue only** enable the optical checks for **Points** and **Fine detail**. When the archive contains matching stereo data, the engine checks the marker fit in both cameras and compares independent laser measurements at a common location. It gives less weight to clusters of nearly identical directions. Each estimate uses the original observations. Sparse or poorly tracked regions can keep their original depth. Fine detail reads the full selected measurements, even after you export a sparse point cloud.

On dense patches, Fine detail compares broad and narrow fits to the original laser returns. It checks whether two separate groups of frames show the same local change in depth. Agreement gives more weight to the narrow fit and helps preserve shallow relief. Smooth areas favor the broad fit. Weak support falls back to the existing surface estimate. This step keeps the triangle connections and limits final vertex motion to 0.095 mm. That limit controls the adjustment and gives no guarantee of accuracy. Extra passes from a different angle can help distinguish a small feature from noise.

New recordings include the original stereo corrections and accepted frame times. Reopening a scan does not reapply the current calibration. Older recordings can still use the checks if the stereo geometry matches. Marker fitting needs an unambiguous correspondence between the frames and their marker timestamps. The software skips that step if tracking gaps prevent it. A standalone PLY has no such correspondence.

Check a reference part with independent measurements before using a scan for a fit. The spaced point count can decrease when the software rejects stray measurements. Small features on weakly observed faces can also be lost. Inspect **Recorded depth** and **All returns** before deciding whether to rescan an area.

## Check for repeat observations

In **Settings**, open **Repeats** and choose **Optional**, **Two angles** or **Two passes**. Add a second aligned pass before choosing **Two passes**. This requirement runs before Evidence and can reduce coverage further. The original capture stays available.

* **Two angles** keeps a 0.40 mm grid cell if a second frame views its center from at least 2 degrees away from the first observed direction. A single turn can supply both views.
* **Two passes** requires hits in the same cell from two separate aligned captures. Use **Combine scans** first and choose how the part moved between recordings. Copies of the same recording cannot establish repeatability.

Both modes retain all samples in qualifying cells. Poor alignment and cell boundaries can discard good data. Nearby surfaces can share a cell. Interpolation can still bridge small gaps. Inspect the result for missing features before using dimensions. Repeated readings can share a systematic error.

    .\inspire.cmd mesh SCAN_ID --part --surfels --repeat views
    .\inspire.cmd mesh SCAN_ID --add SECOND_ID --part --surfels --repeat passes
    .\inspire.cmd block SCAN_ID --mesh "PATH_TO_EXPORTED_MESH.ply" --nominal 25 50 75

Use the original base scan to supply the marker plane for a mesh measurement. The mesh diagnostic fits vertices referenced by the exported triangles. Omitting `--mesh` fits the registered cloud. Neither method scales the scan to nominal dimensions.

## Check the block

Open **Settings → Check block** on the registered scan. Choose **Machined metal**, build the mesh, and check it with coverage off. Switch between **Check mesh** and **Check scan points** to see which readings survive both methods. The app reads distances between flat areas. Height uses the surrounding support where possible and assumes flush contact unless an aligned reverse pass actually observes the underside. Sparse patches, unstable fits and disagreement between point and mesh readings are flagged. This is a diagnostic for one centered rectangular block. It cannot certify a mesh.

For earlier fixed-camera turntable recordings with 6 mm marker centers, hold Shift while choosing **Open** to test a geometric correction to the rotation center in memory. It applies to eligible old passes added to that base as well. New recordings use the updated optical model. Do not use this option with an unknown marker size.

## Scan a small part

1. Close Revo Scan and other camera clients. Connect the INSPIRE 2 directly to USB. Aim it at the workpiece, away from people. The preview activates the scanner. Position the part within 200–400 mm. Keep at least five clean, non-repeating reflective markers visible throughout the turn.
2. Leave **Free movement** selected when you might move the scanner. Choose **Fixed + turntable** only when the scanner stays still and the plate turns steadily. Secure the part rigidly relative to the markers. In **Laser mode**, **Parallel** and **Alternate** both use 11 parallel lines with automatic surface detection. Alternate changes the device exposure. Switching object cards keeps the selected laser mode.
3. Click **Start preview**. Check the live camera and distance gauge before pressing **Scan**. Cover the visible faces, rotating at least a full turn if using a turntable. **Pause** suspends recording. **Resume** continues. **Stop and save** releases the camera and saves registered data. Manual desktop scanning continues until you stop or the pass reaches its data budget (about 24 million samples or 30,000 recorded frames, including tracking attempts). Preview and pause do not use that budget. A warning appears near the limit. Start a second scan and combine the passes if needed. CLI recordings still have a time limit set with `--seconds` (1 to 1800). In RAM mode use **Stop and review** and keep the window open until the result has been saved or inspected.
4. Left-drag to orbit, right- or middle-drag to pan, and scroll to zoom around the center. **Open** loads a laser NPZ or the app's binary PLY. In **Settings**, open the crop menu to choose Automatic, No crop, a 64 by 96 mm cylinder, a 45 by 54 mm cylinder, or the main connected footprint. Cylinder sizes are radius by height. Use a fixed crop with flat, coplanar markers. Main footprint can discard detached features.
5. Select **Preview mesh** and inspect the shape, open edges and disconnected regions before saving. Choose **Fine detail** for a final surface fit, or **Fine + align** to try small frame corrections. **Raw rays** integrates the original rays after filtering. The GPU processes up to 34 million grid nodes at once. Very large scans may need a coarser grid. Check the reported spacing. A missing underside requires another scan from a different orientation.

## Working together

Run `inspire open` to open the desktop or bring the current window to the front. Use `inspire open latest --mesh` for a mesh preview, or `inspire open "part.ply"` for an existing file. The command reports the window owner's PID and whether it reused the window. Loading and meshing then proceed in that window. `inspire calibrate` opens the same app at the plate guide. None of these commands begins capture.

When a task is active or work needs saving, a request to replace the current view returns an error. Save your work before switching. You can always use `inspire open` without a file to bring the current session forward.

Open Scan before or during an agent capture. An idle window can attach to the active local session. A window holding unsaved work stays on the current model. The **Shared** label identifies a viewer. **Scan**, **Pause** and **Stop and save** affect the same capture for everyone. Closing a viewer detaches. Closing the camera-owning window stops the camera. After a saved scan the viewer opens the resulting capture. In RAM mode only the owner retains the data.

`inspire status` provides the last distance, estimate source, target, guidance and preview age. Positive `distance.move_back_mm` means back up. A negative value means move closer. Ignore stale or missing readings. `inspire snapshot --session SESSION_ID` writes the camera image to preview.bmp. Add `--dashboard` to save all three panes in dashboard.bmp using the standard 3D framing. These explicit snapshots require free space. They contain private camera images. The live feed stays in local shared memory.

Use `inspire mesh ... --share` to send a finished native mesh to the next idle window. This replaces the current view and leaves source files intact. Only the newest queued result is retained. **Open** reopens earlier results. A finished mesh has no frame data, so reopen the original NPZ to rebuild.

## Combining views

* For different camera heights keep the part fixed on the same plate. Load one NPZ, choose **Combine scans → Same setup** and select one or more additional NPZ files together. A failed match leaves the whole batch out. Click **Preview mesh** to fuse the accepted passes. The registration requires at least five matching plate markers, at most 0.45 mm RMS and at least 35% overlapping occupied cells on the smaller observed surface.
* If the part shifted on the same flat plate, try **Shifted slightly** for small motions. Use **Repositioned upright** after a larger in-plane turn or slide. The search checks surface agreement separately from the plate. It can refuse ambiguous results, particularly on symmetric parts. Keep the side touching the plate the same. The moved plate data are excluded when estimating the support height.
* To see the underside, record another scan after turning the part over. Use broad overlap on the sides. Build each pass separately with plate crop. On the shaded first mesh, left-click four or more widely separated, unambiguous points on the part that can be seen in both passes. Shift + left-click undoes the last point. **Save picks** writes ordered XYZ coordinates in mm to the exports folder. Repeat in exactly the same order on the second mesh. Avoid repetitive features that can be confused after a flip.
* Reopen the first NPZ. Choose **Combine scans → Flipped part (landmarks)** (or Ctrl + **Combine scans**), then choose the second NPZ, the first pick file and the second pick file. Keep plate crop on. Each plate is removed in its own coordinate system. The fit rejects RMS of 0.6 mm or more and checks surface overlap. Inspect for doubled walls or missing features before trusting a merge. A symmetric part can align incorrectly despite passing these checks. The synthetic flip test verifies the transform and underside retention. A physical flip remains unverified.

Open `../Exports/Inspire Fusion/Laser/` for the frame archive with camera-space samples and poses (NPZ), registered points (PLY), acquisition statistics (JSON) and optional triangle meshes (PLY). Coordinates are in millimetres. Exports use distinct filenames. Retain the NPZ for remeshing. Only load trusted local archives.

Hold Shift while selecting **Combine scans** to try a small rigid adjustment against overlapping surfaces. Hold Ctrl + Shift when using ordered picks. The adjustment must improve the reserved surface regions. Check the result for mismatched features. The equivalent CLI option is `--refine-alignment` with `--add`. The response includes `pass_to_base` transforms. Use `--align-part` for small shifts or `--align-upright` for a larger slide or rotation. Choose one method at a time. Keep the same flat marker pattern for automatic alignment. Only the manual landmark method supports a flipped part.

## Agent commands

Run `.\inspire.cmd` from this folder. The examples below use `inspire` as shorthand for this launcher. Commands emit one JSON object. Check `ok` and the exit code. Start a scan only after the operator has positioned the hardware. The desktop and background sessions share the camera lock. Agent commands can also control an active desktop preview.

Use `--object` on start, scan or mesh to select the matching desktop preset. The default free movement mode supports changing camera angles while scanning. Only use `--turntable` with a stationary camera. For example, `inspire mesh latest --object metal --share` builds the existing capture with metal settings and queues the mesh for an idle desktop viewer.

Capture uses automatic detection by default. Run `inspire objects` to see the four desktop options marked `scan_choice`, each preset's default `auto_surface` setting and the supported `feature_widths_mm` values. Explicit `--object metal` and `--object dark` retain the legacy detectors for compatibility. Add `--auto-surface` to use automatic detection with either recipe. Use `--standard` to compare with bright-only capture. The status JSON exposes `auto_surface`, `sensitive_before_sampling` and `extra_before_sampling`. The last two counters describe additional weak and faint returns before the frame budget. `preview_refined_points` counts adjusted dots in the shared view.

Use `inspire mesh latest --feature-mm 0.30 --dry-run` to try a target width without saving. Omit the width or use 0 for Auto. An explicit `--pitch` must be at most half the target. Check `spacing_mm`, `feature_applied` and `depth_fit.curve_checks`. The fit checks curved and tangent predictions on opposite frame groups and pools the evidence, leaving each vertex to use its own measurements. A positive count does not certify the dimensions. `inspire accuracy --simulate mixed` runs a simulated turn comparing the standard, Metal and automatic detectors with fixed reconstruction settings.

Run `inspire accuracy --surface-study` to isolate the effect of changing the local fit width. Four synthetic scans combine a smooth patch and narrow ridges on the same surface. The benchmark switches which side has noisier returns, uses identical inputs for all four fits, and compares height against the known shape at the same locations. Look under `synthetic.surface_fitting.rms_mm` for the smooth, relief and combined errors. This test uses the installed calibration and GPU. It never starts USB or writes a mesh.

To inspect a saved scan without activating hardware or exporting any geometry, use the following commands.

~~~powershell
.\inspire.cmd check
.\inspire.cmd objects
.\inspire.cmd accuracy
.\inspire.cmd accuracy --simulate metal --seed 309 --angle 32 --frames 240
.\inspire.cmd coverage latest
.\inspire.cmd mesh latest --object metal --dry-run
.\inspire.cmd mesh latest --object metal --detail --refine-frames --dry-run
.\inspire.cmd block latest --base support --reconstruct metal --detail --refine-frames
.\inspire.cmd block latest --base support --reconstruct metal --feature-mm 0.30
.\inspire.cmd mesh recording_views.bin --object multiple --dry-run
~~~

For a mixed plate, open a saved `_views.bin` in the desktop and choose **Several parts**. If the marker plane cannot be fitted reliably, inspect the uncropped scene with **Everyday part**. A file ending in `_stereo.bin` contains a different diagnostic format.

`check` reports `capture_shortfall_bytes` for an ordinary CLI recording and `desktop_capture_shortfall_bytes` for a manual recording. A zero shortfall means the free space check passed. `inspire inspect latest` and `inspire list` return `capture_bytes` and `file_bytes` for the core scan files, excluding optional diagnostics and later exports.

`coverage` reports red (single sightings hidden in the viewer), gold and blue counts and any map limit. `inspire mesh latest --evidence blue --dry-run` reconstructs in memory. Both `points` and `mesh` take `--evidence adaptive|blue|all` and report `evidence_applied`, `evidence_note`, `blue_samples`, `input_samples` and `retained_samples`. Blue samples are counted only when a confidence filter was applied. For meshes, input samples are counted after the crop, before optional repeat checks. The mesh report includes actual pitch, plate removal, removed specks, triangle, component, boundary and non-manifold edge counts. `--dry-run` leaves the export path empty. Archives without a preset open as Everyday part, matching Studio.

Use `--estimator standard` for local planes, `robust` for bounded residuals, `incidence` for grazing-angle weighting or `balanced` for cross-frame agreement. Explicit estimator selection resets the confidence weight to 1 for balanced or 0 for other methods. `--confidence` controls the weight from 0 to 1 independently of the Evidence filter. Use `--rays` for direct ray fusion. To inspect a capture and its mesh preview in the Scan window, use `Scan.exe view capture.npz --mesh`. The command leaves the scanner off.

For more detailed diagnostics, `inspire retrack "PATH_TO_VIEWS.bin" --poses` returns markers and one row per tracked frame in `trajectory`. Each row contains time in seconds, marker RMS in millimetres and the twelve row-major entries of a 3 Ã— 4 camera-to-world transform. Inspect the leading, internal and trailing gaps. No poses are interpolated across gaps. The offline solve can start from a later, better-supported view and work backward.

For diagnostics, `--replay-data` explicitly retains additional local camera data. This reduces stored frame rate and writes sampled stereo JPEG pairs and camera-space observations, including frames with no reliable pose. Keep these private. To replay one observation file without activating the scanner, run `inspire retrack "PATH_TO_VIEWS.bin"`. Use `--save` to export the replay as a new capture. The replay uses existing triangulated points and cannot change the original laser exposure. To inspect existing registered data, `inspire coverage latest` returns the number of observed and blue cells, cell size, plate exclusion status and whether the live map hit its memory limit.

~~~powershell
.\inspire.cmd check
.\inspire.cmd status
.\inspire.cmd start --preview --turntable --seconds 160 --preset parallel
.\inspire.cmd status
.\inspire.cmd record --session SESSION_ID
.\inspire.cmd pause --session SESSION_ID
.\inspire.cmd resume --session SESSION_ID
.\inspire.cmd stop --session SESSION_ID
.\inspire.cmd status
.\inspire.cmd list
.\inspire.cmd inspect latest
.\inspire.cmd coverage latest
.\inspire.cmd block latest --nominal 25 50 75
.\inspire.cmd mesh latest --part --surfels --pitch 0.20 --support 2 --share
~~~

Use the session returned by start. Wait for each requested phase change before sending another command. After stopping, wait for inactive status and use the capture ID under last.capture in place of latest. If a scan failed or no frames were recorded, latest may still refer to an older scan. The foreground alternative is `inspire scan --seconds 15 --preset alternate`. Options include `--near 200 --far 400` and `--roi 0 0 640 512` in preview pixels. The ROI filters depth only. Mesh accepts `--cut` for the larger plate crop, `--small` for the smaller one and no crop flag for the whole scene.

For a one-off block check without saving a file, `inspire scan --object metal --turntable --seconds 132 --measure-only` activates USB, processes the turn in memory and returns a `block` report. This is a foreground command. Only run it with the operator's go-ahead, with a fixed camera and the part rotating rigidly with the marker plate. Omit `--turntable` for free movement. This command does not save or retain the scan after returning the measurements. Prefer an ordinary saved scan when there is space for it.

The convenience CLI uses Python 3.14 for command handling, session control and NumPy diagnostics. The GUI, camera processing, tracking, turntable fitting, saving and default mesh builder run in C++. Optional legacy CLI filters `--largest` and `--smooth` use Python and VTK. For direct integration without Python, launch the Windows executable with redirected stdout and wait for its exit. Native commands include `block capture.npz --reconstruct metal --base support`, `check [capture.npz]`, `scan --seconds 15 [--turntable]` and `mesh capture.npz --small --pitch 0.20 --support 2`. Check runs a hidden desktop test, initializes calibration and the GPU, and leaves the camera off.

Use `--object metal` for the complete machined-metal preset including extra recovery on faint stripes. The simpler `--metal` flag enables basic weak-return processing. The full-turn test used 132 seconds, near 260, far 395 and ROI 80 120 466 505 for this camera placement. Use the full frame after moving the camera. During turntable recording the app processes full-rate pairs and selects frames at least 27 ms apart with up to 1,550 samples each for storage. Live tracking is provisional. After capture it fits the rotation axis using marker motion over multiple time intervals and estimates the final poses against a map built from the entire pass. Check the final gap and the mesh separately.

For a comparison, add `--recorded-depth` to `points`, `mesh` or `block --reconstruct PRESET`. The native result includes a `depth_fit` object, nested inside `in_memory_mesh` for a reconstructed block. Check `active`, `reason` and `adjusted_frames`. Point reports include `adjusted` and `unsupported`. Mesh reports include `verified_vertices`. Of those, `local_fit_vertices` received a multiscale fit and `fine_scale_vertices` gave the narrow estimate more than half the weight before the final triangle checks. A scan's automatic PLY carries the label `registered_returns` in the scan information. The point export reports `spaced_points`.

For the native mesher, `--surfels` selects local planes, `--part` selects the dominant footprint, and `--main` keeps only the largest connected surface. Check `discarded_triangles` before trusting that option. Adaptive and Blue only preserve disconnected parts while removing isolated specks below 0.55 mmÂ², except for the largest component. The following command combines two compatible captures. For a flipped part supply `--picks base.xyz flipped.xyz` alongside a single `--add`. `--detail`, `--fast` and `--refine-frames` work on the native mesh and on `block --reconstruct`. The mesh's `frame_fit` field says whether the adjustment was accepted. Check `remote_samples_removed` and `detached_triangles` to audit the single-object crop and largest-surface option separately.

~~~powershell
.\inspire.cmd mesh FIRST_ID --add SECOND_ID --part --surfels --pitch 0.20 --support 1 --main --share
~~~

## Legacy Revo project importer

Use the optional **import_revo.py** importer only on your own trusted saved projects or those you have permission to process.

Reconstruct a saved INSPIRE 2 scan on Windows using OpenCL and VTK. This experimental application uses Revo Scan 6 for camera control, frame generation and tracking. It reads the saved frames and poses directly. It needs no manual export, separate SDK, CUDA translation, modified Revo executable or network connection.

### Import a saved project

1. Finish and save a scan in Revo Scan 6. Close the project so its files stop changing. No Revo fusion or meshing step is required. Use a source scan rather than a merge.
2. Run the legacy import_revo.py importer. Select the date and time. The picture is the original project thumbnail. Refresh after saving a new scan.
3. Choose **Build and save PLY**, then **View last result**. Left-drag to orbit, use the wheel to zoom and press **F** to fit the view. **Open exports** opens `../Exports/Inspire Fusion/`. Each build writes a separate binary PLY in millimetres with vertex normals and a JSON report. View last result always opens the latest successful build, even if the selection changed.
4. Look for missing edges, fixtures, tracking errors and stray surfaces. Measure critical features on the part. A PLY can have open boundaries and disconnected faces. Check before printing.

**Spacing** controls the reconstruction grid. Start at 0.18 mm. Smaller spacing needs more samples and memory. The app works through the grid in overlapping sections, using at most 34 million nodes per section. It increases the spacing for grids over 136 million nodes or over 4 million nodes per horizontal slice. It reports the actual spacing and the CLI reports the section count as `volume_slabs`.

**Minimum support** is the accumulated kernel weight needed at a grid node. It is not a count of independent frames. Lower it toward 2 for sparse or thin surfaces. Raise it to suppress isolated noise. **Keep largest** can discard real parts and can select the table. Untick it for disconnected shapes. **Smooth** applies a 20-iteration windowed sinc filter with fixed open edges. It can alter features and is off by default.

**Region** uses a coarse mask made from the saved raw preview, expanded by two 1 mm cells. It approximates the edited region and can include deleted geometry or miss thin features. It never uses the vendor mesh or fused point cloud to build the output. When there is no preview the app estimates bounds from a sample of the frames. Use the command-line box for a specific region. It includes a small margin.

### Implementation and limits

[PointYoink v2](https://github.com/datboip/point-yoink-v2/blob/529638153277690b013e76bb931c3439f485434b/scanner/frames_dataset.py) by datboip and contributors is the starting point. Its unmodified scanner/frames_dataset.py is included as pointyoink_frames.py under AGPL-3.0-or-later. Its format definitions, journal-aware database copying and Full Field depth decoder are used here. This project uses the same [license](LICENSE). The importer reads the local project in place.

* **Laser** uses the version 4 XYZ records documented by PointYoink. The new reader matches each point frame to its world pose, preferring complete optimized poses. This keeps Revo's coordinate system. Additional per-point fields, frame exclusions, exact edit masks and colors are not interpreted. A failed tracking pose can spoil the result.
* **Full Field** uses the upstream masked depth decoder and an experimental pinhole projection scaled from the project's Pl.bin. The projection, distortion and scale still need a calibrated target check. Only one local Full Field project was tested.
* **GPU** transforms samples, applies the region mask and accumulates oriented signed distances in a narrow neighborhood of each hit using integer atomics. The signed distances are projected along the viewing ray. This is an approximation, particularly at grazing angles and thin walls. VTK extracts a zero surface on the CPU and removes triangles crossing into unsupported space. No automatic hole filling. CPU priority is below normal and VTK has a three-thread limit.
* **Storage** uses a private in-memory SQLite image up to 1.5 GB for settled datasets. Projects with outstanding journal entries need a temporary copy. The app checks free space before temporary copies and exports using a 100,000,000,000 byte reserve. Only process trusted local projects. The original project is never opened for writing.

### Reproduce or modify

Use 64-bit Python 3.11+ with sqlite3.deserialize, Tk, NumPy, VTK and a graphics driver with OpenCL 1.2. The app prefers an Arc B580 if several OpenCL GPUs are present. There is no CPU fusion fallback.

Run in PowerShell from this folder. Omit --benchmark to save a new file. The CLI defaults to 0.20 mm, support 2 and all components.

~~~powershell
python -B import_revo.py
python -B fusion.py
python -B fusion.py PROJECT_ID --pitch 0.18 --support 5 --largest --benchmark
python -B fusion.py PROJECT_ID --box 8 -11 266 23 36 306 --smooth --benchmark
python -B test_fusion.py -v
python -B compare.py "result.ply" "reference.ply"
~~~

The optional diagnostic is built with Visual Studio C++ Build Tools and the Windows SDK. Close scanner applications before running the burst probe. The probe retains no images. The executable without arguments lists modes only.

~~~powershell
.\build-sensor.cmd
.\inspire-mf.exe
python -B probe.py
~~~
