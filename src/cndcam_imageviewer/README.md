# cndcam_imageviewer

Viewer module that takes `cndcam::Frame` and displays 2D color/depth plus a 3D point cloud.

## Responsibilities

- `ImageViewer`
- 2D color panel
- 2D depth panel
- 3D point cloud panel
- Calibration view: recalibrating the stream a `StereoPipeline` rectifies
- ImGui + GLFW-based visualization

## Characteristics

- public headers do not expose OpenCV / GL / ImGui types
- supports both desktop GL and GLES paths
- worker-thread-based conversion separation
- display-side post-processing via `cndcam_depthfilter`, the same on every
  source and path (2D/3D, host/CUDA); `setHoleFillUnavailable()` turns Hole Fill
  off for a source with no holes
- optional OpenCV CUDA conversion and CUDA/OpenGL PBO presentation
- latest-frame handling for both host and GPU-resident `Frame` data
- draws only when there is something new: a frame, input, or every 100 ms
- `memoryUsage()` lists the GL textures, CUDA-GL buffers and host buffers it holds

## Driving The Loop

`spinOnce()` draws when a frame has been handed over or there was input, and otherwise
waits up to 100 ms. `update()` and `updateStereo()` end the wait themselves. A caller
that keeps its own latest frame -- filled by a worker thread and handed over from the
GUI loop -- hands it over before `spinOnce()` and wakes the wait from the worker:

```cpp
// worker thread
{ std::lock_guard<std::mutex> lock(mutex); latest = frame; ready = true; }
viewer.notifyFrame();

// GUI thread
while (true) {
    { std::lock_guard<std::mutex> lock(mutex); if (ready) { viewer.update(latest); ready = false; } }
    if (!viewer.spinOnce()) break;
}
```

## Application Controls

An application describes its own controls as data, and the viewer draws them in
the Controls panel and calls back on the GUI thread. None of them is needed to
show frames.

| Call | What it draws |
|---|---|
| `setDeviceSelectors()` | Device lists, each with an optional `visible` callback |
| `setOptions()` | Drop-downs (`OptionControl`), optionally placed above a button (`before_action`) and hidden by `visible` |
| `setActions()` | Buttons (`ActionControl`), with a section header and a count field for saves |
| `setTextFields()` | Text fields (`TextControl`). `browse` adds a Browse button that opens a file picker, narrowed by `browse_extensions` |
| `setSourceSelector()` | One row of radio buttons at the top of the panel (e.g. Device / Image Pair) |
| `setHardwareControls()` | Exposure, gain and white-balance sliders bound to the camera |

For an application that runs several kinds of camera, one at a time:

| Call | What it does |
|---|---|
| `setSessionBar()` | Session buttons at the top right, and the view buttons as tabs under them, with each view's tools on a strip below. `confirm_switch` asks before leaving a streaming session |
| `setStatusText()` | One short line beside the session buttons (e.g. `Fail`) |
| `setOverlayText()`, `hideOverlayOnFrame()` | A line over the views (e.g. `Opening...`), taken down by the next picture after `hideOverlayOnFrame()` |
| `setCurrentView()`, `resetViewState()` | Put the user on a view; back to a fresh window before showing another camera |

cndcam-viewer (`apps/cndcam_viewer.cpp` and its sessions in `apps/session/`) uses all of these.

## Build Note

`cndcam_imageviewer` now defaults to `desktop_gl3` on regular Linux and Windows development environments, including Jetson Ubuntu.

Use `-DNXVIEW_GL_BACKEND=gles3` explicitly when building for embedded Wayland targets such as Yocto images.

`CNDCAM_WITH_CUDA=ON` enables CUDA conversion. On the desktop GL backend, GPU-resident color/depth can be written directly to mapped OpenGL PBOs. Runtime CUDA failure falls back to CPU conversion where supported. The CUDA/OpenGL interop source is not included in the GLES3 build.

## When To Use It

- when you want to inspect SDK `Frame` output directly
- when color, depth, and point clouds should be debugged in one UI
- when a reusable viewer component is needed for standalone demos or downstream apps

## Depth Display Range

`ViewerOptions::depth_min_m` and `ViewerOptions::depth_max_m` control only
the viewer's depth colormap range. They do not modify the underlying Z16
depth data.

`ImageViewer::setDepthRange()` changes them after `init()`, for an application
that learns its camera only once the window is up. The viewer apps pick the
range by the camera's baseline (`apps/common/view_helpers.hpp`) rather than take
it as an option: 0.07-0.94 m for a 20 mm module, 0.19-2.83 m for a 60 mm one.

## Calibration View

When a `StereoPipeline` in the same process is rectifying a stream in software,
the toolbar shows a **Calibration** button next to Preview / 2D / 3D. The
application passes nothing for it: the pipeline publishes itself on `open()`
(`cndcam/live_rectification.hpp`) and the viewer finds it there.

A module that rectifies and computes depth on the chip (eSP876: CND100, CND110)
has no such pipeline. There the application publishes the link itself, from the
camera's `IChipRectification` (`cndcam/depth_capabilities.hpp`): cndcam-viewer's CND session does
in L'+R'+D modes. The pair shown is the chip's, and a correction turns the right
eye in the chip's rectifier registers, so the chip's own depth follows it. It is
volatile -- a stream restart or a mode change reloads the slot from flash -- and
saving is available when the link exposes `IChipCorrectionStore`. Save folds the correction
into the running mode's R2 and module rectification table after backing up the original
slot in `flash_backup_<serial>_<timestamp>` under the working directory. Reopen the
device before recalibrating against the saved state. Without saving, the correction
remains volatile.
cndcam-viewer does not show the CND Calibration tab in a default build; configure it with
`-DCNDCAM_VIEWER_CND_RECALIBRATION=ON` to bring the tab back.

For a live stream it shows:

- the rectified pair side by side, with guide rows and the row under the mouse
  drawn across both
- the row error (|dy| median, 95th percentile and rms of matched points), measured about once a
  second, and judged against `RowErrorGate` (median 0.27, p95 0.75, edge p95 0.9 px).
  Scene matches are not board corners, so this is indicative: the calibration's QC
  verdict and the depth error are measured with a ChArUco board
- **Recalibrate [R]**: `cndcam::RecalibrationSession` measures, applies the
  correction it found, measures again and keeps it only when the row error went
  down; **Correction ON/OFF [T]** compares
- **Save to calibration**, as a correction block (format 2) or folded into R2
  (format 1, which overwrites):
  - module EEPROM: GMSL modules (CNS100, CNS101). The current document is backed
    up to `eeprom_backup_<serial>_<time>.yaml` in the working directory, then
    written and read back. Refused when the EEPROM holds another calibration than
    the stream is rectified with.
  - calibration file: the YAML the stream was opened with, written beside it as
    `<name>_recal_<time>.yaml`.

A correction that is not saved is live only: it is gone when the stream closes.
After a save the stream keeps running on what it was opened with plus the live
correction; reopen it before recalibrating against what is now stored.

To the application `currentView()` reports this view as `View2D`, because it
reads the pairs the depth path rectifies, which a producer skips on Preview.

Built when `cndcam_rectify` is part of the build; EEPROM storage also needs
`cndcam_calibstore`.

## Related Documents

- [DESIGN.md](DESIGN.md)
