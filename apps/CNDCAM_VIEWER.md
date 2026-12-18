# cndcam-viewer Usage Guide

English | [한국어](CNDCAM_VIEWER_KO.md)

`cndcam-viewer` displays CND (USB) and CNS (GMSL) cameras in a single window. Each camera family
runs in its own **session**.

```mermaid
flowchart LR
    subgraph CND["CND Session"]
        USB["CND100 / CND110<br/>(USB)"] --> CHIP["On-chip rectify + depth"]
    end
    subgraph CNS["CNS Session"]
        GMSL["CNS100 / CNS101<br/>(GMSL)"] --> ISP["SW ISP"] --> RECT["Rectifier"] --> CALC["SGBM / NSDNet"]
        PAIR["Saved image pair"] --> RECT
    end
    CHIP --> VIEW["cndcam_imageviewer"]
    CALC --> VIEW
```

| | CND Session | CNS Session |
|---|---|---|
| Cameras | CND100, CND110 | CNS100, CNS101, saved image pairs |
| Depth computation | Camera chip | Host (SGBM or NSDNet) |
| Platforms | Linux PC, Jetson, Windows | Jetson (Linux) |
| Selection | Device, Image Mode, resolution, fps | Camera nodes, resolution, fps, calibration, depth engine |

---

## 1. Running

### 1.1 Build and Run

Built automatically as part of the SDK superbuild (`CNDCAM_BUILD_APPS`, default ON).

```bash
cmake -S src/standalone -B build                         # Jetson: -C cmake/jetson.cmake
cmake --build build -j --target cndcam_viewer
./build/apps/cndcam-viewer                               # Windows: build\apps\Release\cndcam-viewer.exe
```

Run with `sudo` if CNS camera device nodes require elevated permissions. When launching onto the
board display over SSH, prefix with `DISPLAY=:<n>`.

Run from the `libcndcam` directory. Saved files (`capture/`) are created relative to the working
directory.

### 1.2 CLI Options

| Option | Meaning |
|---|---|
| `--config <file>`, `--config=<file>` | Path to `cndcam_config.yaml`. Falls back to the `CNDCAM_CONFIG` environment variable, then default locations ([5.1](#51-locations-and-rules)) |
| `--help`, `-h` | Print help |

Startup defaults and tuning are set in [cndcam_config.yaml](#5-cndcam_configyaml); runtime camera,
resolution, calibration, and depth engine changes are made in the Controls panel. An unrecognized
argument prints `Unknown option` and exits.

### 1.3 Initial Open

The startup session and initial CNS camera, mode, engine, and auto-connect behavior are configured
under `startup` in `cndcam_config.yaml`. By default the viewer starts in CNS / left 101 / right 100
/ NSDNet / 1920x1080 30 fps and connects automatically when entering the CNS session.
If `startup.cns.auto_apply: 0`, the camera is not opened until you press **Apply**. With
`auto_apply: 1`, both `left_camera` and `right_camera` must specify distinct nodes. In the CND
session, select a device and press Apply as usual.
See [5. cndcam_config.yaml](#5-cndcam_configyaml) for details and examples.

| Session | Default mode on first Apply |
|---|---|
| CND | `L'+D` 1280x720 30 fps. Otherwise fastest `L'+D` at 1280x720, then the device's current mode, then the first mode |
| CNS | `startup.cns` in YAML (default 1920x1080 30 fps when omitted) |

From the second Apply onward, the mode selected in the panel is used. While opening (several seconds
for CND), `Opening...` is shown in the center of the window and clears once the first frame of the
new stream arrives; the window appears frozen during this time. On failure, `Fail` appears at the
top right of the toolbar and the reason is printed to the terminal log.

---

## 2. Window Layout

```
┌──────────────┬────────────────────────────────────────────────────┐
│              │ [Preview] [2D] [3D] [Calibration]     Status CNS CND│  <- Tabs, session buttons
│   Controls   │ Pause Grid  (3D: Reset Diffuse Measure Color)       │  <- View tools
│              ├────────────────────────────────────────────────────┤
│  Source      │                                                    │
│  Device/Opts │                  View (Preview / 2D / 3D)           │
│  Apply       │                                                    │
│  Capture     ├────────────────────────────────────────────────────┤
│  HW Controls │  Log: [Sensor] [Temp] [Performance] [Memory] [CPU] │
└──────────────┴────────────────────────────────────────────────────┘
```

- **Session buttons (top right):** `CNS`, `CND`. Switching while streaming prompts for confirmation.
  Switching sessions completely closes the current session (camera, worker threads, and any pending
  capture batch) and opens the other session in its initial state. When built without CNS (Windows
  default), the `CNS` button remains disabled.
- **Tabs:** Preview (unrectified left/right pair), 2D (color and depth), 3D (point cloud), and
  Calibration (CNS session only, while rectification is running). Tabs with nothing to display are
  disabled.
- **Controls:** Top to bottom: source and device selection, Apply, Capture, HW Controls (exposure,
  gain, etc.), and post-processing. While recalibration updates the camera, the panel, tabs, and
  session buttons are locked.
- **Log:** Bottom strip. Section names and layout are identical in both sessions ([6.3](#63-log)).

---

## 3. CND Session

Because rectification and depth are computed on the camera chip, there is no host stereo
computation. Selecting what to receive is the main role of this session.

### 3.1 Panel

| Item | Applied | Condition |
|---|---|---|
| Devices | Selection only; opened on Apply | Always |
| Image Mode / Resolution / Frame Rate | Apply | Only modes advertised by the device |
| HW Controls > Sensor Options | Immediately | Only items supported by the device |

### 3.2 Image Mode

| Mode | Output | Shown in |
|---|---|---|
| `L'+D` | Rectified left eye + depth | 2D, 3D |
| `L'+R'+D` | Rectified pair (one stream) + depth (second stream) | 2D, 3D |
| `L+R` | Unrectified pair only, no depth | 2D |

A prime (`'`) indicates on-chip rectification. The Preview tab is disabled in the CND session, and
the `L+R` pair is shown on the 2D tab.

- **Mode list comes from the device.** Modes enumerated by the device are grouped by flags (depth
  present, rectified, stereo pair). Depth-only, interleaved, and D11 disparity variants that do not
  differ visually are omitted from the viewer list, though all remain accessible through
  `ICaptureModeControl`.
- **Switching between `L+R` and other modes reopens the device.** The camera exposes two interfaces
  (depth camera and raw stereo source) and only one can be open at a time. HW Controls in `L+R`
  match the other modes except Power Line.
- **Link speed filters the list.** On USB 2.0 only `L'+D` is listed (see the table in
  [README](../readme.md) for resolutions and fps). Stereo pair modes exceed USB 2.0 bandwidth and
  stall or time out. Selection is based on the negotiated link speed, not the product model. The
  window title displays the link speed.
- **Color on USB 2.0 is MJPEG.** The host decodes it to BGR so downstream handling is unchanged.
  Color and depth frames are paired by timestamp instead of frame counter (JPEG encoding discards
  the embedded counter bytes).

### 3.3 Exposure and Gain

Sensor Options are `Auto Exposure`, `Exposure(us)`, and `Gain`. While auto exposure is enabled, both
sliders are locked and track live values; disabling it allows manual adjustment.

- **Values are read from and written to the sensor.** Standard UVC exposure controls return only the
  last manual setting during auto exposure. Because the module's AE drives the sensor directly,
  `ISensorExposureControl` queries the S5K3LU integration time, analog gain, and digital gain. On
  non-S5K3LU sensors, `the camera's loop owns this` is shown.
- **Manual exposure also targets the sensor.** Its range is the integration time allowed by the
  active mode. CND110 firmware treats UVC exposure as a brightness target and adjusts analog gain
  instead of exposure time.
- **One row per control.** Both sensors are driven together by one controller, so the same value is
  applied to both sensors and sensor 0's readout is displayed.
- **`Gain` is total gain.** Range x1–x64, split between analog (up to x16) and digital (above x16).
  While auto exposure is enabled, module AE overwrites manual changes.
- The `Gain` row appears after streaming starts and the first sensor readout completes (~1 s).
- White balance controls appear only when supported by the device.

### 3.4 Depth Color Range

When a camera is selected, the display range is chosen from its baseline
(`apps/common/view_helpers.hpp`): CND110 (20 mm) 0.07–0.94 m, CND100 (60 mm) 0.19–2.83 m. This
affects display color mapping only and does not alter depth values.

### 3.5 Calibration Tab

The CND session has no Calibration tab by default.
(For development, building with `-DCNDCAM_VIEWER_CND_RECALIBRATION=ON` re-enables it.)

### 3.6 Environment Variables (Bring-Up)

| Variable | Value | Meaning |
|---|---|---|
| `CNDCAM_CND_USB_CALIB` | File path | Override camera model with a rectification YAML. Not needed on modules whose flash can be read |
| `CNDCAM_CND_USB_STEREO_MODE` | `raw` / `rectified` | Color-only mode used by `L+R`. Default `raw` |

---

## 4. CNS Session

Captures raw sensor frames and runs ISP, rectification, and depth computation on the host. Requires
the [nv_s5k3lu driver](../resource/driver/tools/BUILD_GUIDE.md) on Jetson.

### 4.1 Panel

```
Source        (•) Device  ( ) Image Pair
Left Camera   /dev/video101            <- Device
Right Camera  /dev/video100
ISP Usage     [view_low_light ▾]       <- usage/*.yaml | <name> (user)
Sensor Mode   [1920x1440 ▾]
Capture FPS   [30 fps ▾]
Calibration   [EEPROM ▾]               <- Device: EEPROM | File
Depth Engine  [SGBM ▾]                 <- SGBM | NSDNet
SGBM Mode ... WLS Sigma                <- When SGBM (4.5)
[ calib.yaml ][Browse] Calibration File <- When File
[Apply]
```

| Item | Applied | Condition |
|---|---|---|
| Source | Selection only | Always |
| Left / Right Camera | Apply | Device |
| ISP Usage | Apply (reopens camera) | Always. Changing it resets ISP settings to that usage profile |
| Sensor Mode / Capture FPS | Apply | Device, when driver exposes `sensor_mode` |
| Calibration (EEPROM / File) | Apply | Device |
| Depth Engine (SGBM / NSDNet) | Apply | Always |
| SGBM Mode, SGBM Downscale, Uniqueness Ratio, Disp12 Max Diff, WLS, WLS Lambda, WLS Sigma | Apply | Depth Engine is SGBM (WLS rows hidden on GPU; Lambda/Sigma when WLS On) |
| Left / Right Image, Input Stage | Apply | Image Pair |
| Calibration File | Apply | Calibration is File, or Image Pair |
| HW Controls (Exposure L/R, Gain L/R, AE, AWB) | Immediately | When supported by driver |

### 4.2 Cameras

- Distinct device nodes must be selected for left and right. Selecting only one side or the same
  node for both prevents opening, shows `Fail`, and logs the reason.
- CNS100 vs. CNS101 is not known before opening; select the device nodes and the calibration's
  baseline identifies the module.

### 4.3 Sensor Mode

s5k3lu selects resolution via the `sensor_mode` control rather than `VIDIOC_S_FMT`. The list shows
resolutions only.

Resolutions and frame rates come directly from the driver (`VIDIOC_ENUM_FRAMESIZES`,
`VIDIOC_ENUM_FRAMEINTERVALS`) and follow driver updates. The table below shows driver 1.7.1:

| Resolution | FPS | Listed in 2D / 3D |
|---|---|---|
| 4000x3000 | 15, 28 | No (no calibration mode) |
| 2000x1500 | 10, 15, 30 | Yes |
| 1920x1440 | 10, 15, 30 | Yes |
| 1920x1080 | 10, 15, 30 | Yes (startup default, 30 fps) |
| 1280x960 | 15, 30, 60 | Yes |
| 1280x720 | 15, 30, 60 | No |
| 640x480 | 30, 60, 120 | No |

- The frame rates above are delivered as requested.
- Frame rates outside the list may be accepted by the driver but clamped to each mode's minimum
  (4000x3000: 4.58, 2000x1500: 7.52, 1920x1080: 9.02, 1280x960: 11.45, 1280x720: 14.24, 640x480:
  21.36 fps).
- **The Preview tab lists all modes.** The 2D/3D tabs list only resolutions that have an NSDNet
  engine in `cndcam_config.yaml` (even when using SGBM). If no engines are listed in
  `cndcam_config.yaml`, all modes present in the calibration are shown.
- On the 2D/3D tabs, if the currently open resolution is not in the list, it remains shown with a
  `(no depth)` suffix.
- Modes 1–6 are center crops of the 2x2-binned 2000x1500 image; calibration is derived accordingly.
- On initial open, the mode matching `startup.cns` `width`, `height`, and `fps` is chosen from the
  left camera driver's list. Leave `sensor_mode` as `auto` or omit it; if numeric, it must match
  the selected mode. If no mode matches, the camera is not opened and the supported list is logged.
  Subsequent Apply presses use the panel selection.

### 4.4 Calibration

| Source | Calibration | Used |
|---|---|---|
| Device | EEPROM (default) | Module EEPROM calibration. Apply fails if missing or in an old format (camera is not opened) |
| Device | File | Calibration File only; EEPROM is not read |
| Image Pair | (always File) | Calibration File is required; EEPROM is unavailable without a camera |

- There is no fallback calibration. Another unit's calibration causes silent depth errors, so a
  missing or unusable EEPROM fails with `Calibration: <StatusCode>: ...` (`DeviceNotFound` when the
  EEPROM cannot be opened, `CalibError` when empty or in an old format). Each open logs the active
  calibration as `[CNS] Calibration ...`.
- A calibration file (or EEPROM) stores multiple resolution modes
  ([CALIBRATION_FORMAT.md](../doc/CALIBRATION_FORMAT.md)). The viewer picks the mode matching the
  open sensor mode and size where output size equals read size. Without a matching mode, Preview
  still works while 2D/3D do not update.
- A warning is logged if the chosen mode did not pass QC or has no QC record.
- Browse for Calibration File filters for `.yaml` and `.yml`.

### 4.5 Depth Engine

| Engine | Compute | Engine file |
|---|---|---|
| SGBM | CPU / CUDA (OpenCV StereoSGBM) | None |
| NSDNet | Jetson GPU (TensorRT) | Selected in `cndcam_config.yaml` by baseline and resolution ([5.2](#52-nsdnet-engines)) |

Applied when rebuilding the pipeline on Apply. NSDNet requires a build with NSDNet enabled
(`cmake/jetson.cmake`).

- Engine files are not portable. They are tied to the TensorRT version and GPU architecture, so
  `.engine` files built elsewhere must be regenerated on the target board.
- NSDNet preprocessing in the viewer is fixed to RGB and `(pixel/255 - mean) / std` with
  mean `(0.485, 0.456, 0.406)` and std `(0.229, 0.224, 0.225)`. `depth.model_input` is read but
  ignored; `depth.model_fit` selects `letterbox` or `stretch`.
- Depth engines do not apply post-processing filters. Filters live in Controls under
  Depth > Post-Processing ([6.2](#62-post-processing-viewer)). WLS remains an SGBM matcher option
  (see below).
- NSDNet 3D point clouds are generated from float disparity and baseline instead of Z16, avoiding
  millimeter quantization steps.

SGBM settings: when Depth Engine is SGBM, the rows below appear and take effect on Apply. Each Apply
starts from the built-in defaults, so switching to NSDNet clears SGBM overrides. Defaults are in
**bold**.

| Item | Values | Matcher key |
|---|---|---|
| SGBM Mode | **3way**, hh4, sgbm | `sgbm_mode` |
| SGBM Downscale | **1**, 0.5 | `downscale` |
| Uniqueness Ratio | 5, **10**, 12, 15 | `uniqueness_ratio` |
| Disp12 Max Diff | off(-1), **1**, 2, 4 | `disp12_max_diff` |
| WLS | **On**, Off | `disp_filter` wls / none |
| WLS Lambda | 4000, **8000**, 9000, 16000 | `wls_lambda` |
| WLS Sigma | 1.0, **1.5**, 1.6, 2.0 | `wls_sigma` |

Fixed parameters: `min_disparity 0`, `num_disparities 96`, `block_size 5`, `speckle_window_size 100`,
`speckle_range 32`, `pre_filter_cap 63`, `crop 1`, `conf_threshold 0`. SGBM runs on GPU when built
with CUDA SGBM support and on CPU otherwise (no runtime toggle). On GPU, WLS rows are hidden,
`num_disparities` is 128, `3way`/`hh4` use 4 paths, and `sgbm` uses 8 paths. When
`matched_size × disparity × 8` overflows `int` (1920x1080 fits; 1920x1440 and 2000x1500 overflow at
downscale 1), `sgbm` falls back to 4 paths and logs a warning once (`8-path SGBM cannot match ...`).
Active settings are logged under `[CNS] SGBM:`.

### 4.6 Image Pair

Feeds a saved left/right image pair into the pipeline.

| Item | Description |
|---|---|
| Left / Right Image | Select via Browse (png, jpg, bmp, tif) |
| Calibration File | Calibration of the camera that captured the pair (required) |
| Input Stage: Before Rectify (default) | Pair saved by Save Frame (after ISP, before rectify): rectify -> depth |
| Input Stage: After Rectify | Already rectified pair: directly to depth. Preview is also not undistorted. Calibration input and output sizes must match |

- The calibration mode is matched by image size. If none matches, `Fail` is shown; no automatic
  resizing is performed.
- Files are read once and replayed at 30 fps so 2D/3D switching and post-processing changes take
  effect immediately.
- RAW (pre-ISP) playback is not supported in the viewer; use
  [tutorial_stereo](../tutorials/tutorial_stereo/README.md) instead.

### 4.7 Preview L/R

Preview left and right images have lens distortion correction (LDC) applied without rectification,
so each camera keeps its orientation while straight lines appear straight. Rectification and depth
do not run on the Preview tab.

- Even if the frame size differs from the calibration window, center crops of the same sensor frame
  are corrected by shifting the principal point. Different binning scales such as unbinned 4000x3000
  are left uncorrected and the reason is logged once.
- **Save Frame always saves the raw, uncorrected image** so saved frames can be used as calibration
  input.

### 4.8 Exposure and Gain

- Exposure and gain ranges are queried from the driver via `VIDIOC_QUERY_EXT_CTRL`. Moving a slider
  for the first time enables `override_enable`, which is restored when the session closes.
- Auto exposure (AE) and auto white balance (AWB) are driven by Nexell SW ISP (`libnexell_swisp`)
  and toggled with the panel checkboxes.
- Depth color range is set from the calibration baseline: below 40 mm (20 mm module) uses
  0.07–0.94 m; otherwise (60 mm module) uses 0.19–2.83 m. Before calibration is loaded (or if
  baseline is absent), the product profile baseline is used. Each update logs
  `[CNS] Depth display range:` with the range, baseline, and source (`calibration` or
  `product profile`).

### 4.9 Calibration Tab

Enabled when software rectification is active. Displays rectified left/right images and epipolar row
error (`|dy|`), lets you run **Recalibrate [R]** to correct mechanical misalignment, compare with
**Correction ON/OFF [T]**, and optionally save to the module EEPROM (backed up first) or next to the
calibration file. Unsaved corrections are discarded when the stream closes. See the Calibration View
section of [cndcam_imageviewer README](../src/cndcam_imageviewer/README.md).

---

## 5. cndcam_config.yaml

Configures the startup session, initial CNS settings, NSDNet engine mapping, and ISP preset mapping.
SGBM matcher parameters are configured in the Controls panel rather than this file ([4.5](#45-depth-engine)).
`startup` holds values directly, while `depth_engines` and `isp_presets` reference engine/preset
files. Restart the viewer to apply YAML changes without rebuilding.

`startup.cns.depth_threshold` defaults to `0.5` (range `0`–`1`). When an NSDNet engine outputs both
disparity and an FP32 confidence mask, the viewer locates the left confidence box within the left
sixth of the image (threshold `0.1`) and zeros disparity inside the box and at pixels below the
cutoff outside it. Setting `0` disables the per-pixel cutoff only. Disparity-only engines and SGBM
are unaffected. To use a confidence-map engine for a resolution, update the `file` entry under
`depth_engines.nsdnet.engines[].sizes`.

### 5.1 Locations and Rules

Search order:

1. File passed via `--config <file>`
2. File pointed to by `CNDCAM_CONFIG`
3. `cndcam_config.yaml` next to the executable
4. `<prefix>/etc/cndcam/cndcam_config.yaml` (installed viewer)
5. `apps/config/cndcam_config.yaml` in the source tree configured at build time (`build/apps/cndcam-viewer` normally reads this)

Entries 1 and 2 are strict (exit with a read error if missing). Entries 3–5 use the first existing
file and fall back to built-in defaults if none exists.

- Relative paths inside the file are resolved against the directory containing `cndcam_config.yaml`
  (absolute paths are also accepted).
- Empty entries (`""`, `[]`) mean none; no preset is applied and built-in defaults are used.
- If the startup config cannot be read or `startup` contains invalid keys/values, the viewer exits
  before creating the UI. Engine/preset errors and unmatched `width`/`height`/`fps` sensor modes are
  reported when the CNS session opens the camera ([4.3](#43-sensor-mode)).
- Loaded files and applied settings are logged (`[CNS] Config:`, `SGBM:`,
  `Engine (cndcam_config.yaml, …)`, `ISP preset:`).
- Uses OpenCV FileStorage YAML (`%YAML:1.0`).
- Unknown keys are errors. Remove legacy keys (`depth_engines.sgbm`, `depth_engines.nsdnet.preset`,
  `isp_module_profile`) from older configs (SGBM is in [4.5](#45-depth-engine), ISP in
  [5.4](#54-sw-isp-module-profile)).

```yaml
%YAML:1.0
cndcam_viewer_config:
  version: 1
  startup:
    session: "cns"
    cns:
      left_camera: 101
      right_camera: 100
      depth_engine: "nsdnet"
      depth_threshold: 0.5
      sensor_mode: "auto"
      width: 1920
      height: 1080
      fps: 30
      auto_apply: 1
  depth_engines:
    nsdnet:
      engines:
        - baseline_mm: 60       # CNS100
          sizes:
            - { width: 2000, height: 1500, file: "../../resource/models/nsdnet_baseline60_960x720_large_base2_fp16_v1.2.engine" }
            - ...
        - baseline_mm: 20       # CNS101
          sizes: [ ... ]
  isp_presets: []               # none
```

### 5.2 NSDNet Engines

Each engine is trained for a single baseline. The viewer selects the group closest to the active
calibration baseline (within ±15 mm) and then the entry matching the exact rectified output size.
Engine input resolution is roughly half the rectified output size.

| Rectified output | Engine (same for 60 mm and 20 mm) |
|---|---|
| 2000x1500, 1920x1440 | `960x720_large` |
| 1920x1080 | `960x540_large` |
| 1280x960 | `640x480_small` |
| 1280x720, 640x480 | None |

If no matching entry or file exists, the camera still opens, 2D/3D do not update, and status shows
`Fail`; no other size is substituted. See the model descriptions for engine lists and performance
([JetPack 6.2.1](../resource/models_jetpack6.2.1/README_Model.md),
[JetPack 7.2.2](../resource/models_jetpack7.2.2/README_Model.md)). In the config, `resource/models/`
is a symlink created by the Linux build pointing to `resource/models_jetpack6.2.1/` or
`resource/models_jetpack7.2.2/` for the board's JetPack version.

### 5.3 ISP Preset Mapping

| Key | Matching criterion | Applied | Section read |
|---|---|---|---|
| `isp_presets` | Calibration baseline | On camera open (unused for Image Pair, which is post-ISP) | `isp` |

```yaml
  isp_presets:
    - { baseline_mm: 20, file: "my_isp_20mm.yaml" }   # User-created file with an isp section
```

- ISP presets overlay the open settings (ISP, AE, and AWB keys in the `isp` section). `isp.gain*`
  and `isp.exposure*` in presets are ignored (controlled by panel sliders). Switching to a module
  with a different baseline retains keys set only by the previous preset.

### 5.4 SW ISP Module Profile

Sensor, lens, color calibration, and ISP tuning for CNS cameras always come from the module profile
installed with the SW ISP (`<prefix>/share/nexell_swisp/profiles/cns/module.bin`). Starting with
SW ISP 0.10, the installed profile is bundled into this single file (encrypted and integrity-checked),
leaving usage profiles and `overrides_example.yaml` as human-readable YAML. `cndcam_config.yaml`
has no key to replace it.

The panel's ISP Usage list shows `*.yaml` files from the two directories below. Initially the
module's default usage (`view_low_light` for CNS) is selected and used on open. Selecting another
usage and pressing Apply reopens the camera with that usage.

- `../usage/` next to the module profile (`/usr/share/nexell_swisp/profiles/usage/`): installed by
  the SW ISP package. Version 0.10 ships `view_low_light` (≤200 lux) and `view_high_light`
  (≥400 lux). Do not edit package-managed files.
- `/var/lib/nexell_swisp/usage/`: user-created usages, listed as `<name> (user)`. Preserved across
  package upgrades and removals.

Only `isp_config` and `awb_calibration` are read from usage files; `tuning` keys are ignored with a
warning per key.

To override specific values on a single board, put only the keys to change (`isp_config`,
`awb_calibration`) in `/var/lib/nexell_swisp/overrides.yaml` (see the installed
`overrides_example.yaml`). It overlays the module profile last and survives library upgrades. The
active override file is logged on open as `overrides: <path>`.

Do not modify installed profiles (upgrades overwrite them). After editing usages or overrides,
switch to the CND session and back to the CNS session to reload.

---

## 6. Common Features

### 6.1 Saving (Capture)

| Button | Tab | Saved content | Format |
|---|---|---|---|
| Save Frame | Preview (CNS), 2D (CND) | Color. CNS saves uncorrected raw L / R / L+R | CNS: PNG or RAW (Bayer). CND: PNG |
| Save Frame (2D, CNS) | 2D | Rectified reference eye (L' or R') | PNG |
| Save Depth | 2D | Depth | RAW (Z16) or CSV |

- The count field next to the button saves N consecutive frames.
- Files are saved under **`capture/` in the working directory** (created if missing). On Windows
  this is the executable directory when launched from Explorer, or the current directory when run
  from a terminal.
- Leaving the filename empty generates a timestamped name: `frame_20261022_153012_L.png`,
  `frame_20261022_153012_L_rect.png`, `frame_20261022_153012_2_depth_2000x1500_Z16mm.raw`. A custom
  name is used as given; an absolute path writes there instead of `capture/`.
- Existing files with the same name are overwritten and logged. RAW saves log shape, pattern, and
  byte order.
- Switching sessions during a batch cancels the remaining saves.

### 6.2 Post-Processing (Viewer)

Post-Processing in Controls affects **display only**. 2D and 3D maintain separate settings:
Decimation, Threshold, Spatial (edge-preserving), Hole Fill, and Temporal. All filters convert depth
to disparity (px), run `cndcam_depthfilter`, and convert back. `Frame.depth` delivered to the app
and saved depth files are unchanged. In CUDA builds, filters run on the GPU. Parameters and defaults
are documented in [imageviewer DESIGN §13.1](../src/cndcam_imageviewer/DESIGN.md).

- If the source does not provide a stereo baseline (`f·B` unknown), filters are disabled and the
  panel indicates so.
- The same filters apply to all sources (CND, CNS NSDNet/SGBM) in both 2D and 3D. CNS 3D also
  offers Point Cloud Filters.
- With NSDNet, Hole Fill is greyed out and skipped on all paths (2D/3D, CPU/CUDA) because NSDNet
  depth has no holes (static chart fill rate 1.000). CND and SGBM remain unaffected.
- Temporal Reset defaults to 2 px across all cameras; larger values leave trails behind moving
  objects.
- The 3D info strip shows the point count (`points=`).

### 6.3 Log

| Section | Items | CND | CNS |
|---|---|---|---|
| `[Sensor]` | FPS, Resolution, Pixel Format, exposure/gain | Measured arrival rate at the viewer loop | Same |
| `[Temperature]` | Single value (°C), no sub-label | Module board temperature (`IDeviceTemperature`), polled every 1 s (`-` if unavailable) | Camera board temperature (`IStereoBoardTemperature`, CS board), polled every 1 s (`-` on ES board or on failure; failures logged once per reason) |
| `[Performance]` | Framerate, Total, per-stage time | No stages (computed on chip) | Capture, ISP, Rectify, Depth |
| `[Memory Usage]` | Buffers | Viewer | Source, Rectify, Depth, Viewer |
| `[Processor Usage]` | CPU, GPU | Same | Same |

Memory reports buffers allocated directly by each module, not total process memory (TensorRT engine
memory excluded). It is computed once after 30 frames and recomputed when another camera is opened.

### 6.4 3D View

Drag with the left mouse button to rotate and with the right button to pan. The mouse wheel zooms
from `0.1×` to `10×` around the point-cloud centroid; rotation also pivots around the centroid.
Click `Reset` to restore the default view and zoom.

- Enable **Measure** and left-click two points to display the 3D distance between them. Right-click
  or press **Clear measure** to clear. Wheel zoom remains active in Measure mode.
- Under the color menu, **Color** uses the camera image colors and **Depth** colors points by
  distance.

NSDNet Z16 depth is back-projected to 3D after Post-Processing (3D). **Controls -> Point Cloud
Filters** adjusts outlier removal and voxel downsampling; outlier removal runs first.

| Setting | Default | Behavior |
|---|---|---|
| **Neighbors within 6 cm** | `3` | Removes points with fewer than this many neighbors within a 6 cm radius (`0` disables) |
| **Voxel size (m)** | `0` (off) | When enabled, merges points in the same voxel by averaging position and color |

---

## 7. Preset Files

Format of preset files referenced by `cndcam_config.yaml`. The root key is `cndcam_preset`
(`gmsl_demo_preset`, `stereo_pipeline_preset`, and `stereo_params` are also accepted). Missing keys
keep built-in defaults; **unknown keys are errors**. Booleans accept `0/1`, `on/off`, `true/false`.
Do not place `:` in a comment after an unquoted value (OpenCV YAML parses the value as empty).

No ISP preset ships by default. ISP tuning comes from the installed module profile
([5.4](#54-sw-isp-module-profile)); if needed, create a file with only an `isp` section and point
`isp_presets` to it. Without a preset, the ISP uses source defaults
(`cndcam::defaultStereoOpenParams(DeviceFamily::CNS)`) with all features enabled (except FPN).
Presets may contain only the `isp` section (any other section is an error).

### 7.1 `isp` Section

Defaults come from the installed SW ISP profile (installed profile -> usage ->
`/var/lib/nexell_swisp/overrides.yaml`). The defaults below are the SW ISP 0.10 common defaults
(`isp_defaults`); usages override some values (for example, `view_low_light` and `view_high_light`
set luma radius 4 and sharpen `natural` 1.8). Only listed keys are overridden.

| Key | Default | Description |
|---|---|---|
| `auto_exposure` | on | Sensor exposure loop. Tuning: `ae.target` (8-bit sRGB 1..254, default 118 = linear 0.18), `ae.max_exposure` (µs, default 16667, -1 = max, 0 = default), `ae.flicker` (0\|50\|60, default 60), `ae.ev` (-2..2 stops), `ae.speed` (0.25..2), `ae.roi.{x,y,w,h}` (frame fraction) |
| `auto_white_balance` | on | Start with AWB loop enabled |
| `awb` | Module profile `awb_calibration` | Override color calibration file (relative to working directory; falls back to module's) or `off` (disables AWB and CCM) |
| `ccm.mode` | `on` | Color correction matrix: `on` = calibrated matrix for current white balance, or `off` |
| `tone.curve` / `tone.gamma` | `srgb` / 2.2 | Display curve `gamma`\|`srgb`, gamma in (0, 4] |
| `tone.lift`, `tone.contrast` | 0, 0 | Mid-tone lift 0..0.12, S-curve contrast 0..1 |
| `tone.toe_sigmas` | 0.17 | Dark-end toe (in read-noise sigma units at current gain) 0..1, 0 = off |
| `denoise.enabled`, `denoise.strength`, `denoise.chroma_strength` | on, 1, 1.5 | Toggle luma + chroma denoise together, strength 0..3 |
| `denoise.luma`, `denoise.radius` | `bilateral`, 2 | Luma denoise `bilateral`\|`nlm`, radius 1..4 px (may be capped by sensor mode: 1 at 4000x3000) |
| `denoise.chroma_radius`, `denoise.chroma_coarse` | 3, 2 | Chroma radius 1..4 (1/4-res cells), coarse radius 0..4 (16-px cells, 0 = off) |
| `shading.strength`, `shading.gain_limit` | 1, 4.6 | Lens shading correction strength 0..4, max correction gain 1..4.6 (1 = off) |
| `shading.high_gain_limit`, `shading.high_gain_from_x` | 4.6, 4 | Lower gain ceiling toward this value (1..gain_limit) starting at sensor gain `high_gain_from_x` (1..16) |
| `sharpen.profile`, `sharpen.strength`, `sharpen.gain_floor` | `off`, 1, 0.5 | Sharpening `off`\|`natural`\|`crisp`, strength 0..2, strength fraction kept at x16 gain (0.01..1) |

Out-of-range `ae.target` or `ae.flicker` rejects the preset; other out-of-range values are clamped
by the SW ISP and logged. `gain*` and `exposure*` are ignored in ISP presets ([5.3](#53-isp-preset-mapping)).

Legacy keys are accepted with a log notice and ignored:

| Legacy key | Current |
|---|---|
| `ae.dark_ref`, `dark_slope`, `highlight_max`, `clip_limit` | Removed with the previous exposure loop |
| `shading.enabled`, `shading.limit` | `shading.strength` (0 = off) or `gain_limit` (1 = off), `shading.gain_limit` |
| `fpn.*` | FPN correction removed |
| `ccm.mode: custom`, `ccm.matrix` | Rejected; use color calibration file (`awb`) |

Sensor black level (s5k3lu 10-bit 64 LSB) is always subtracted using the value in the profile's
`sensors/s5k3lu.yaml`.

## 8. Build Options

| Option | Default | Meaning |
|---|---|---|
| `CNDCAM_VIEWER_WITH_CNS` | Linux ON, Windows OFF | Build the CNS session (requires `rectify`, `calcdepth`, `calibstore`) |
| `CNDCAM_DEMO_PROFILE` | OFF | CNS session prints per-stage `[timing]` every 30 frames |
| `CNDCAM_DEMO_PRINT_SETTINGS` | OFF | CNS session prints all applied settings on open |
| `CNDCAM_VIEWER_CND_RECALIBRATION` | OFF | Show the Calibration tab in the CND session (on-chip rectified modes; requires `cndcam_rectify`) |

---

## 9. Related Documents

- [../doc/QUICK_GUIDE.md](../doc/QUICK_GUIDE.md) — Building and running overview
- [../doc/CALIBRATION_FORMAT.md](../doc/CALIBRATION_FORMAT.md) — Calibration file format
- [../resource/models_jetpack6.2.1/README_Model.md](../resource/models_jetpack6.2.1/README_Model.md),
  [../resource/models_jetpack7.2.2/README_Model.md](../resource/models_jetpack7.2.2/README_Model.md) — NSDNet models (JetPack 6.2.1, 7.2.2)
- [../src/cndcam_depthcam/README.md](../src/cndcam_depthcam/README.md) — `IDepthCamera` / `IStereoRawSource` and capability interfaces
- [../src/cndcam_calcdepth/DESIGN.md](../src/cndcam_calcdepth/DESIGN.md) — `StereoParams` and `StereoPipeline`
- [../src/cndcam_imageviewer/README.md](../src/cndcam_imageviewer/README.md) — Viewer library
