# CNDCAM Viewer User Guide

English | [한국어](USER_GUIDE_KO.md)

## Contents

- [1. Overview](#1-overview)
  - [1.1 Building](#11-building)
  - [1.2 Starting](#12-starting)
  - [1.3 Window Layout](#13-window-layout)
  - [1.4 About](#14-about)
- [2. CND Session](#2-cnd-session)
  - [2.1 Selecting a Device](#21-selecting-a-device)
  - [2.2 Image Mode, Resolution, and FPS](#22-image-mode-resolution-and-fps)
  - [2.3 HW Controls](#23-hw-controls)
  - [2.4 USB 2.0 Connection](#24-usb-20-connection)
- [3. CNS Session](#3-cns-session)
  - [3.1 Opening the Camera](#31-opening-the-camera)
  - [3.2 Sensor Mode](#32-sensor-mode)
  - [3.3 Calibration Data Selection](#33-calibration-data-selection)
  - [3.4 Depth Engine](#34-depth-engine)
  - [3.5 HW Controls](#35-hw-controls)
  - [3.6 cndcam_config.yaml and Presets](#36-cndcam_configyaml-and-presets)
  - [3.7 Image Pair](#37-image-pair)
  - [3.8 Calibration Tab](#38-calibration-tab)
  - [3.9 Log](#39-log)
  - [3.10 Capture](#310-capture)
- [4. Common Features](#4-common-features)
  - [4.1 2D View](#41-2d-view)
  - [4.2 3D View](#42-3d-view)
  - [4.3 Post-Processing and Capture](#43-post-processing-and-capture)
- [Appendix A. Preset](#appendix-a-preset)
  - [A.1 isp](#a1-isp)

## 1. Overview

`cndcam-viewer` opens CND and CNS cameras and shows color, depth, and 3D point clouds. With it you can change
settings such as resolution, exposure, and the depth engine and check the result, save images and depth to files, and
check the calibration.

The viewer has one session per camera family.

| Session | Cameras | Depth computed by | Platform |
|---|---|---|---|
| CND | CND100, CND110 | the camera chip | Linux PC, Raspberry Pi, Windows, Jetson |
| CNS | CNS100, CNS101, saved image pairs | the host (SGBM, NSDNet) | Jetson |

Sections 2 and 3 cover features specific to each session. Section 4 covers the views and controls common to both.

### 1.1 Building

See the [Quick Guide](QUICK_GUIDE.md).

### 1.2 Starting

Run the viewer from the top-level libcndcam directory.

**Linux, Jetson**

```bash
./build/apps/cndcam-viewer
```

**Windows**

```powershell
build\apps\Release\cndcam-viewer.exe
```

| Option | Description |
|---|---|
| --help, -h | Print the help |

The startup session, the CNS session's startup settings, and its tuning are set in
[cndcam_config.yaml](#36-cndcam_configyaml-and-presets).

### 1.3 Window Layout

The viewer starts in the session set by `startup.session` in `cndcam_config.yaml`. The CNS session opens the camera
right away with the `startup.cns` settings. In the CND session, select a camera in Devices and press Apply to open it.
After a camera is open, changes to the camera, mode, calibration, or depth engine take effect when you press Apply.
HW Controls and Post-Processing take effect at once.

<p align="center">
  <img src="images/user_guide/cnd_start.png" alt="CND session" width="900">
</p>

| Area | Content |
|---|---|
| 1. Session buttons | Select the CNS or CND session |
| 2. Tabs | Preview, 2D, 3D, Sparse, Calibration, Validation<br>A tab with nothing to show is disabled |
| 3. View | The selected tab's images and toolbar |
| 4. Controls | Device and mode selection, Apply, Capture, HW Controls, post-processing |
| 5. Log | Sensor, performance, memory, and CPU/GPU usage |
| 6. About | Version, system, and camera information ([1.4](#14-about)) |

If a camera fails to open, "Fail" is shown at the top right and the reason is printed in the terminal. Windows builds
have no CNS session, and the CNS button is disabled.

### 1.4 About

The About button at the top right shows the viewer, the system, and the open camera. Include it when reporting a problem.
L4T, the CNS driver, and the Nexell SW ISP are shown depending on the platform and build.

<p align="center">
  <img src="images/user_guide/about.png" alt="About" width="900">
</p>

| Area | Content |
|---|---|
| 1. Version | Viewer release, build time, commit, build type, compiler |
| 2. System | Platform, L4T, CNS driver, Nexell SW ISP, CUDA, and OpenCV versions |
| 3. Device | The open camera<br>CND: model, USB serial, firmware<br>CNS: model, serial in each module's EEPROM |
| 4. Copy | Copies the contents to the clipboard as text |

## 2. CND Session

The session for CND cameras (CND100, CND110), connected over USB. The camera chip rectifies the images and
computes depth; the viewer shows the color and depth the camera sends.

### 2.1 Selecting a Device

Select a camera in Devices and press Apply. Cameras that are not connected are shown as (not connected).

When a camera opens, the window title shows the camera name and the USB link speed.

### 2.2 Image Mode, Resolution, and FPS

Select Image Mode, Resolution, and Frame Rate, then press Apply.

<p align="center">
  <img src="images/user_guide/cnd_mode_select.png" alt="Selecting Image Mode" width="900">
</p>

| Image Mode | 2D Color | 2D Depth | 3D |
|---|---|---|---|
| L'+D | Rectified left image | Depth | Yes |
| L'+R'+D | Rectified left and right images | Depth | Yes |
| L+R | Unrectified left and right images | None | No |

Rectification corrects lens distortion and warps the left and right images so that a point appears on the same row
in both.

For the resolutions and frame rates of each mode, see the [README](../readme.md#resolution-and-frame-rate). The
Preview tab is disabled in the CND session.

<p align="center">
  <img src="images/user_guide/cnd_mode_lrd.png" alt="L'+R'+D" width="900"><br>
  L'+R'+D
</p>

<p align="center">
  <img src="images/user_guide/cnd_mode_lr.png" alt="L+R" width="900"><br>
  L+R
</p>

L+R has the same HW Controls as the other modes, without Power Line.

### 2.3 HW Controls

Color > HW Controls > Sensor Options. Only the controls the device supports are shown.

<p align="center">
  <img src="images/user_guide/cnd_hw_controls.png" alt="HW Controls" width="900">
</p>

| Control | Description |
|---|---|
| Auto Exposure | Auto exposure<br>While it is on, the camera adjusts Exposure and Gain and the sliders show its values |
| Exposure(us) | Exposure time (µs)<br>The same value is set on both sensors |
| Gain | Sensor gain, x1–x64<br>A shown value of 100 is x1<br>Appears about one second after the stream starts |
| Auto White Balance | Auto white balance<br>Turn it off to adjust White Balance(K) |
| Power Line | Anti-flicker frequency<br>Disabled, 50Hz, 60Hz, Auto |

### 2.4 USB 2.0 Connection

On USB 2.0, the window title shows USB 2.0 High-Speed (480 Mb/s), and only L'+D can be selected as the Image Mode.
Color is transferred as MJPG.

<p align="center">
  <img src="images/user_guide/cnd_usb20_modes.png" alt="USB 2.0 connection" width="900">
</p>

| Resolution | FPS |
|---|---|
| 1280x960 | 3 |
| 1280x720 | 5 |
| 640x480 | 15 |

## 3. CNS Session

The session for CNS cameras (CNS100, CNS101), connected over GMSL. The camera sends only the left and right
images; the Jetson runs the ISP, rectification, and depth computation. Depth can also be computed from saved left and
right images.

Press CNS at the top right to switch. The [nv_s5k3lu driver](../resource/driver/tools/BUILD_GUIDE.md) and the Nexell SW
ISP package ([Quick Guide 4.4](QUICK_GUIDE.md#44-install-the-nexell-sw-isp-for-cns)) must be installed on the Jetson.

### 3.1 Opening the Camera

<p align="center">
  <img src="images/user_guide/cns_panel.png" alt="CNS session Controls" width="900">
</p>

| Item | Setting |
|---|---|
| 1. Source | Input<br>Device for the camera's images, Image Pair for saved left and right image files ([3.7](#37-image-pair)) |
| 2. Left Camera, Right Camera | Devices of the left and right cameras<br>The device follows the camera port: left `/dev/video101`, right `/dev/video100` ([Quick Guide 2.2](QUICK_GUIDE.md#22-cns-cameras)) |
| 3. ISP Usage | SW ISP usage profile, applied on Apply (the camera reopens)<br>Rows: the files in `usage/` beside the module profile ([3.6](#36-cndcam_configyaml-and-presets)), then your own in `/var/lib/nexell_swisp/usage` ("(user)")<br>It starts on the one the module profile names (`view_low_light`)<br>Changing it starts the ISP settings again from that profile's |
| 4. Sensor Mode, Capture FPS | Resolution and frame rate ([3.2](#32-sensor-mode)) |
| 5. Calibration | EEPROM or File ([3.3](#33-calibration-data-selection)) |
| 6. Depth Engine | SGBM or NSDNet ([3.4](#34-depth-engine)) |

When the CNS session is selected, the viewer opens the camera with the `startup.cns` settings in `cndcam_config.yaml`
([3.6](#36-cndcam_configyaml-and-presets)). With `startup.cns.auto_apply` set to 0, it opens when you press
Apply. Settings changed in the panel take effect on Apply.

The ISP Usage list shows the profiles in `usage/` and `/var/lib/nexell_swisp/usage`, starting on the module's (`view_low_light`).

<p align="center">
  <img src="images/user_guide/cns_isp_usage.png" alt="ISP Usage" width="900">
</p>

Preview shows the left and right images without rectification. Lens distortion correction is applied. Rectification
and depth computation do not run during Preview.

<p align="center">
  <img src="images/user_guide/cns_preview.png" alt="Preview" width="900">
</p>

### 3.2 Sensor Mode

The Sensor Mode list shows resolutions only. On the 2D, 3D, and Calibration tabs, the list shows only the resolutions that depth
can be computed for. On the Preview tab, it shows all resolutions.

| Tab | Resolutions |
|---|---|
| Preview | 4000x3000, 2000x1500, 1920x1440, 1920x1080, 1280x960, 1280x720, 640x480 |
| 2D, 3D, Calibration | 2000x1500, 1920x1440, 1920x1080, 1280x960 |

The list on the 2D, 3D, and Calibration tabs follows the NSDNet engine list in `cndcam_config.yaml` ([3.4](#34-depth-engine)), also with SGBM.
All resolutions except 4000x3000 are center crops of the 2000x1500 image.

### 3.3 Calibration Data Selection

<p align="center">
  <img src="images/user_guide/cns_calibration_file.png" alt="Calibration File" width="900">
</p>

| Calibration | Calibration used |
|---|---|
| EEPROM (default) | The camera module's EEPROM<br>If it has none, Apply fails |
| File | The YAML in Calibration File<br>Select it with Browse |

- If the module's EEPROM holds no calibration, or one in an older format, Apply fails and the camera is not opened. The terminal prints the reason as "Calibration: ...". Write the calibration to the module, or set Calibration to File and select one.
- The calibration in use is printed in the terminal as "[CNS] Calibration ..." each time the camera opens.
- If the calibration has no mode for the resolution being opened, only Preview is shown and 2D and 3D are not updated.

### 3.4 Depth Engine

Both engines compute disparity; the viewer converts it to depth and shows that.

| Depth Engine | Processing | Engine file |
|---|---|---|
| NSDNet | GPU (TensorRT) | Selected by cndcam_config.yaml from the baseline and resolution |
| SGBM | CPU | None |

#### NSDNet

NSDNet is a deep-learning stereo matching model that estimates disparity from rectified left and right images. It
runs on the Jetson GPU as a TensorRT engine.

**Engine selection**

Each engine is trained for one baseline, and there is a file for each input size. Register engine files in
`cndcam_config.yaml` by baseline and camera resolution; when the camera opens, the viewer picks the one for the
calibration's baseline (CNS100 60 mm, CNS101 20 mm) and the camera resolution. If there is no matching engine, the
camera opens, but 2D and 3D are not updated and "Fail" is shown.

The engines in `resource/models/` and the camera resolutions each can be used for are below. `resource/models/` is a
link that the Linux build makes to the board's JetPack: `resource/models_jetpack6.2.1/` or `resource/models_jetpack7.2.2/`. `baseline20` and
`baseline60` have the same set. Files are named `nsdnet_baseline<B>_<W>x<H>_<variant>_base2_fp16_<version>.engine`.

<table>
  <tr><th>Engine</th><th>Camera resolution</th></tr>
  <tr><td>960x720_large v1.0</td><td rowspan="2">2000x1500, 1920x1440</td></tr>
  <tr><td>960x720_normal v1.0</td></tr>
  <tr><td>960x540_large v1.0</td><td rowspan="2">1920x1080</td></tr>
  <tr><td>960x540_normal v1.0</td></tr>
  <tr><td>640x480_small v1.0</td><td rowspan="2">1280x960</td></tr>
  <tr><td>640x480_nano v1.0</td></tr>
</table>

To use another engine, change its path in `cndcam_config.yaml` ([3.6](#36-cndcam_configyaml-and-presets)). For
accuracy, speed, and how to choose a model, see [README_Model](../resource/models_jetpack6.2.1/README_Model.md).

**Filters**

The NSDNet result is not filtered by the depth engine. To reduce jitter, use Depth > Post-Processing
([4.3](#43-post-processing-and-capture)), for example Temporal.

#### SGBM

SGBM (Semi-Global Block Matching) is an algorithm that computes disparity from rectified left and right images by
matching blocks between them. It runs on the CPU with OpenCV.

SGBM needs no engine file. Its matcher is set in the Controls panel: while Depth Engine is SGBM, the rows below
appear under it and take effect on Apply. Depth filters are set in Depth > Post-Processing
([4.3](#43-post-processing-and-capture)).

<p align="center">
  <img src="images/user_guide/cns_sgbm.png" alt="SGBM" width="900">
</p>

| Row | Values (default in bold) | Description |
|---|---|---|
| SGBM Mode | **3way**, hh4, sgbm | How matching cost is gathered<br>3way: fast<br>hh4: 4 directions<br>sgbm: 5 directions |
| SGBM Downscale | **1**, 0.5 | Scale of the computing resolution<br>0.5: computes at half resolution and restores full resolution |
| Uniqueness Ratio | 5, **10**, 12, 15 | The best match must beat the second by this ratio (%)<br>Higher removes ambiguous matches |
| Disp12 Max Diff | off, **1**, 2, 4 | Left-right consistency tolerance (px) |
| WLS | **On**, Off | WLS disparity refinement (one extra matching pass) |
| WLS Lambda | 4000, **8000**, 9000, 16000 | WLS smoothing strength (shown while WLS is On)<br>Higher is smoother but loses detail |
| WLS Sigma | 1.0, **1.5**, 1.6, 2.0 | Sensitivity to color edges (shown while WLS is On) |

SGBM runs on the GPU when the build has it (a CUDA build of OpenCV with the `cudastereo` module from
opencv_contrib) and on the CPU otherwise; there is no setting. On the GPU it is a different matcher (census cost): 3way and hh4 run 4 directions and sgbm 8, the disparity
search is 0–128, and there is no WLS, so the WLS rows are hidden. At 1920x1440 and above with SGBM Downscale 1, sgbm runs
4 directions too, because 8 directions do not fit the GPU matcher's buffer; the log then shows `8-path SGBM cannot match ...`.

The other matcher values are fixed: disparity search 0–96, block 5, speckle window 100 and range 32, pre-filter cap
63, the invalid left band cropped, no confidence threshold.

### 3.5 HW Controls

Color > HW Controls > Sensor Options. Exposure and gain are set per sensor.

<p align="center">
  <img src="images/user_guide/cns_hw_controls.png" alt="HW Controls" width="900">
</p>

| Control | Description |
|---|---|
| Auto Exposure | Auto exposure<br>Turn it off to adjust Exposure and Gain |
| Exposure(us) L, R | Exposure time of the left and right sensors (µs) |
| Gain L, R | Gain of the left and right sensors |
| Auto White Balance | Auto white balance |

### 3.6 cndcam_config.yaml and Presets

The viewer reads the first of: the file given with `--config <file>`, the file in the `CNDCAM_CONFIG` environment
variable, `cndcam_config.yaml` in the folder of the executable, and then `<prefix>/etc/cndcam/cndcam_config.yaml` for an
installed viewer or `apps/config/cndcam_config.yaml` for one run from the build folder. The file sets the viewer's startup settings and the paths of the NSDNet engine and
ISP preset files.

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
      width: 1920
      height: 1080
      fps: 30
      auto_apply: 1
  depth_engines:
    nsdnet:
      engines: ...
```

<table>
  <tr><th>Section</th><th>Key</th><th>Range</th><th>Default</th><th>Description</th></tr>
  <tr><td>startup</td><td>session</td><td>cns, cnd</td><td>cns</td><td>Startup session</td></tr>
  <tr><td rowspan="5">startup.cns</td><td>left_camera, right_camera</td><td>-1 or more</td><td>101, 100</td><td>Left and right device number (N of /dev/videoN)<br>-1 means none<br>The two must be different devices</td></tr>
  <tr><td>depth_engine</td><td>nsdnet, sgbm</td><td>nsdnet</td><td>Startup Depth Engine</td></tr>
  <tr><td>width, height, fps</td><td>A value in the Sensor Mode and Capture FPS lists</td><td>1920, 1080, 30</td><td>Startup resolution and frame rate</td></tr>
  <tr><td>sensor_mode</td><td>auto</td><td>auto</td><td>Set by width, height, and fps<br>Can be omitted</td></tr>
  <tr><td>auto_apply</td><td>0, 1</td><td>1</td><td>1: open when the CNS session is selected (both left_camera and right_camera must be set)<br>0: open on Apply</td></tr>
  <tr><td rowspan="3">depth_engines.nsdnet</td><td>engines[].baseline_mm</td><td>20, 60 (mm)</td><td>60, 20</td><td>Baseline of an engine group<br>The group nearest to the calibration&#x27;s baseline (within ±15 mm) is used</td></tr>
  <tr><td>engines[].sizes[].width, height</td><td>A resolution in the Engine table in 3.4</td><td>2000x1500, 1920x1440, 1920x1080, 1280x960</td><td>Camera resolution the engine is used for</td></tr>
  <tr><td>engines[].sizes[].file</td><td>File path</td><td>The v1.0 large and small engines in 3.4</td><td>Engine file for that resolution</td></tr>
  <tr><td rowspan="2">isp_presets[]</td><td>baseline_mm</td><td>20, 60 (mm)</td><td>None</td><td>Baseline of the entry<br>The entry nearest to the calibration&#x27;s baseline (within ±15 mm) is used</td></tr>
  <tr><td>file</td><td>File path</td><td>None</td><td>ISP preset file to apply</td></tr>
</table>

- Paths are relative to the folder that contains `cndcam_config.yaml`.
- An empty value (`""`, `[]`) means none. A missing `startup` key uses its default.
- An unknown key is an error. A `cndcam_config.yaml` from an earlier version may still have `depth_engines.sgbm`, `preset` under `depth_engines.nsdnet`, or `isp_module_profile`: delete them. SGBM is now set in the Controls panel ([3.4](#34-depth-engine)), and the ISP always uses the installed module profile.

**Preset files**

`isp_presets` names ISP preset files. No ISP preset ships (the ISP's tuning is the module profile's); an ISP preset is a file of your own with an `isp` section. These files apply only when their paths are set. With an
empty path (`""`, `[]`), no preset is applied and the code's default values are used.

Exposure and gain are not set by presets; adjust them in HW Controls. For the keys of preset files, see
[Appendix A](#appendix-a-preset).

**Engine files**

`depth_engines.nsdnet.engines` names an engine file per baseline and camera resolution. For the engines available, see
[3.4](#34-depth-engine). The example below sets the 960x540_normal engine for CNS101 at 1920x1080.

```yaml
      engines:
        - baseline_mm: 20       # CNS101
          sizes:
            - { width: 1920, height: 1080, file: "../../resource/models/nsdnet_baseline20_960x540_normal_base2_fp16_v1.0.engine" }
```

**Applying changes**

- After editing `startup`, restart the viewer to apply it.
- After editing `depth_engines` or `isp_presets`, select the CND session and then the CNS session again to apply it.
- After editing the contents of a preset file that `cndcam_config.yaml` points to, press Apply to apply it.

### 3.7 Image Pair

Feeds saved left and right images into depth computation. Set Source to Image Pair.

<p align="center">
  <img src="images/user_guide/cns_image_pair.png" alt="Image Pair" width="900">
</p>

| Item | Setting |
|---|---|
| Left Image, Right Image | The left and right images<br>Select them with Browse (png, jpg, bmp, tif) |
| Calibration File | Calibration YAML of the camera that took the images<br>Required |
| Input Stage | Before Rectify (default): images saved as PNG in Preview<br>Rectified, then depth is computed<br>After Rectify: rectified images<br>Depth is computed directly |

- The image size must match the input size of the calibration. There is no automatic resizing.
- After Rectify can use only calibration modes whose input and output sizes are the same.
- RAW images cannot be used.

### 3.8 Calibration Tab

The Calibration tab shows the rectified left and right images and the calibration status.

<p align="center">
  <img src="images/user_guide/cns_calibration.png" alt="Calibration tab" width="900">
</p>

| Item | Content |
|---|---|
| 1. Lines | Horizontal lines for checking camera misalignment<br>The same point should lie on the same line in both images<br>8, 16, or 32 rows sets the spacing<br>The mouse row is shown in yellow with its number |
| 2. Calibration | The calibration in use<br>The module serial and calibration date tell which one it is<br>Also shows the sensor area read, the image size after rectification, the focal length (px), and the baseline (mm) |
| 3. Row error | Height difference of the same point between the left and right images (px)<br>Closer to 0 means less misalignment<br>Shown as median, p95 (the top 5% bound), and rms |
| 4. QC rows | A reference verdict comparing the row error with the factory QC limits (median 0.27, p95 0.75, edge p95 0.9 px)<br>PASS if within them, FAIL otherwise |
| 5. Recalibrate [R] | Computes and applies a correction<br>Kept only if Row error decreases |

QC rows is a reference measured from scene features, so it can show FAIL depending on the scene even when the
calibration is fine. A FAIL alone is no reason to recalibrate. Recalibrate when:

- The depth has become clearly worse than before: more holes, or wrong distances.
- After a shock to the camera or remounting it, the Row error median is well above the limit (0.27 px).

Recalibrate does not calibrate the camera from scratch. It corrects only the small misalignment that arises after this
camera's own calibration. If there is no calibration, or it belongs to another unit, calibrate the camera with a ChArUco
board first.

Recalibrate collects matched points from the scene, computes a correction, and applies it at once. The result is shown in
1; save it in 2.

<p align="center">
  <img src="images/user_guide/cns_recalibration.png" alt="Recalibrate result" width="900">
</p>

**1. Recalibrate Result**

| Item | Description |
|---|---|
| row error gate | Verdict on the row error after the correction<br>Same limits as QC rows |
| Result | Row error before and after, and the correction applied (pitch: up-down tilt, roll: rotation, vscale: vertical scale) |
| Correction ON/OFF [T] | Turns the correction on and off for comparison |

- If the row error does not drop, the correction is dropped and "the correction did not help" is shown.
- With too few matched points, no correction is found. Point the camera at a textured scene and press it again.
- roll and vscale are applied only when they move rows by 0.1 px or more at the image edge. Otherwise the result shows "roll too small to apply" or "vscale too small to apply".
- Even when the row error gate shows FAIL, the correction is applied and can be saved. The verdict uses scene features,
  so it tends to fail when the image edges have little texture. Trying again on a scene textured up to the edges can help.

**2. Store**

The correction applies at once to rectification and depth computation. If it is not saved, it is lost when the stream closes.

<table>
  <tr><th>Item</th><th>Choice</th><th>Description</th></tr>
  <tr><td rowspan="2">Format</td><td>correction block (format 2)</td><td>Keeps the original values and saves the correction separately<br>Older programs cannot read it</td></tr>
  <tr><td>fold into R2 (format 1)</td><td>Merges the correction into the original values<br>Older programs can read it</td></tr>
  <tr><td rowspan="2">Destination</td><td>module EEPROM</td><td>Saves to the camera EEPROM<br>The existing content is backed up in the working directory</td></tr>
  <tr><td>calibration file</td><td>Enter the path of the calibration YAML the stream was opened with<br>Saved as a new file in the same folder</td></tr>
  <tr><td>Save to calibration</td><td>-</td><td>Saves<br>Enabled only when Correction is ON</td></tr>
</table>

### 3.9 Log

Besides the items in [4.1](#41-2d-view), the Log at the bottom shows the CNS session's processing time and memory. Use
it to see which stage takes the time when the Framerate is lower than the Capture FPS.

| Item | Content |
|---|---|
| Performance | Processing time per frame (ms): Total, and the ISP, Rectify, and Depth stages<br>On the Preview tab, Total and ISP only |
| Memory Usage | Memory used by Source, Rectify, Depth, and Viewer (MB)<br>TensorRT memory is not included |

### 3.10 Capture

Save Frame saves as many consecutive frames as the number beside it, as image files. In the CNS session, the saved image depends on the selected tab. For
saving depth and where files are saved, see [4.3](#43-post-processing-and-capture).

| Tab | Save Frame Eye | Saved image |
|---|---|---|
| Preview | L, R, L+R | Unrectified left and right images |
| 2D | L' or R' | Rectified reference image<br>The list has only one entry |

When Source is Device, choose PNG or RAW with Save Format on the Preview tab. RAW is the sensor data before the ISP (Bayer). Left and right
images saved as PNG can be used as Image Pair input ([3.7](#37-image-pair)).

## 4. Common Features

The window layout and controls are the same in both sessions. Unless noted, the screenshots in this section show
the CND session with a CND110.

### 4.1 2D View

The CND session starts on the 2D tab.

<p align="center">
  <img src="images/user_guide/common_2d.png" alt="2D view" width="900">
</p>

| Area | Content |
|---|---|
| 2D Color | Color image |
| 2D Depth | Depth image<br>Hover to show the depth (Z) at that pixel |
| Log | Sensor FPS, resolution, pixel format, performance, memory, CPU/GPU usage |

The toolbar above the 2D view has the following items.

| Item | Action |
|---|---|
| Pause | Pauses and resumes the image |
| Grid | Draws a grid on 2D Color<br>2x2, 3x3, 4x4 |

<p align="center">
  <img src="images/user_guide/common_grid.png" alt="Grid 2x2" width="900"><br>
  Grid 2x2
</p>

#### Sparse tab

In the CND session, the Sparse tab switches the module's depth between dense and sparse. Dense, the default, gives
dense depth. Sparse sets a pixel to 0 when it fails the module's confidence checks. The tab shows the controls above the depth image.

<p align="center">
  <img src="images/user_guide/cnd_sparse.png" alt="Sparse tab" width="900">
</p>

| Item | Action |
|---|---|
| 1. Sliders | DEPTH_LRCHECK_DIFF, SGBM_SAD_THD, SGBM_SAD_RATIO, TEXT_LMT, TEXT_PGAIN, TEXT_NGAIN, SPARSE_THD<br>How strict the checks are. They take effect at once, and only while Enable is on |
| 2. Enable | Turns sparse on. Clearing it goes back to dense |
| 3. Reset | Back to the saved values, or to the defaults when nothing is saved |
| 4. Save | Saves the slider values to `cndcam_sparse_mode.yaml`, next to `cndcam_config.yaml` |
| 5. Factory Reset | Back to the camera's default values, and removes `cndcam_sparse_mode.yaml`. Press Save afterwards to keep different values |

Turning Enable on applies the saved slider values, or the defaults when none are saved. The setting stays across mode changes and lasts until the device is closed;
the next open starts dense. The tab is available with a mode that has depth; otherwise it says it is not supported.

#### Validation tab

The Validation tab shows the depth quality of the centre of the picture (the yellow box) on every frame. ROI on the toolbar sets
the box's size: 20, 40, 60 or 80% of the width and of the height (20% by default). Drag on the picture to move the box; it stays
inside the picture, and Center puts it back in the middle. A new size keeps the box where it is. When the resolution or the mode
changes, the box keeps the same size ratio and the same relative place. Moving or resizing the box starts the figures over. Type the real
distance from the camera to a flat target, in metres, into the GT box on the toolbar and it starts at once. For the target, print the [white noise chart](images/user_guide/white_noise_chart.png)
(A4, 300 dpi) and attach it to a flat board. Face it square to the camera so that it fills the box.

<p align="center">
  <img src="images/user_guide/cns_validation.png" alt="Validation tab" width="900">
</p>

| Area | Content |
|---|---|
| 1. Toolbar | GT: real distance to the target (m)<br>ROI: size of the box<br>Center: puts the box back in the middle |
| 2. Results | The figures below |
| 3. Measured area | The yellow box at the centre |

| Item | Meaning |
|---|---|
| ROI | The box's ratio, its size in pixels, and `center` or its centre in pixels |
| Fill rate | Share of pixels in the box that have depth |
| Z accuracy (median) | Median of (measured - GT) / GT. Positive: reads farther than it is |
| Z accuracy (MAE) | Mean of \|measured - GT\| / GT. Always positive: how far off on average, either way |
| Spatial noise | RMS of (measured - GT) / GT |
| Temporal noise | RMS of each pixel's deviation from its own mean / GT. Updated every 10 frames |
| Module temperature | Camera module temperature (C), read once a second. `-` when the camera has no sensor (CNS ES board) or the read failed. Shown even without depth |

The top and bottom 0.5% of errors are dropped first. Below 95% fill rate the two noise figures show N/A. Without a GT only the fill
rate is shown.

### 4.2 3D View

Open the 3D tab to show a point cloud.

| Item | Action |
|---|---|
| Pause | Pauses and resumes the point cloud |
| Reset | Resets the viewpoint |
| Diffuse | Shading |
| Measure | Distance measurement mode<br>See Distance Measurement below |
| Color / Depth | Color of the point cloud: the color image's colors or a color by distance<br>See Color / Depth below |

Use the mouse on the point cloud as follows.

| Mouse | Action |
|---|---|
| Left drag | Rotate |
| Right drag | Pan |
| Wheel | Zoom |
| Hover | Depth (Z) of that point |

#### Color / Depth

<p align="center">
  <img src="images/user_guide/common_3d.png" alt="3D view" width="900"><br>
  CND session, Color
</p>

<p align="center">
  <img src="images/user_guide/cns_3d.png" alt="CNS session 3D view" width="900"><br>
  CNS session, Depth
</p>

#### Distance Measurement

In the 3D view, turn on Measure and left-click two points to show the distance between them. Right-click or press
Clear measure to clear it. While Measure is on, drag rotation and panning do not work; wheel zoom still works.

<p align="center">
  <img src="images/user_guide/common_measure.png" alt="Measure" width="900">
</p>

### 4.3 Post-Processing and Capture

Post-processing is a set of filters on the color and depth shown on screen. They reduce the resolution, remove depth
outside a range, smooth the depth, fill holes, or steady it over time. They apply only to the display.
Capture saves frames to files.

<p align="center">
  <img src="images/user_guide/common_depth_filters.png" alt="Controls panel expanded" width="900">
</p>

**Color > Post-Processing**

Post-processing on the color image.

| Item | Effect | Settings |
|---|---|---|
| Decimation | Reduces resolution | Magnitude<br>2, 3, 4: scales width and height to 1/N |

**Depth > Post-Processing**

Post-processing on the depth.

The depth filters work on disparity: the depth is converted with the camera's focal length and baseline, filtered in
pixels of disparity, and converted back. A camera that does not report its baseline gets no depth filters; the panel
says so.

| Item | Effect | Settings |
|---|---|---|
| Decimation | Reduces resolution | Magnitude<br>2, 3, 4: scales width and height to 1/N |
| Threshold | Removes depth outside a range | Min(m), Max(m)<br>0–20: depth outside this range becomes invalid |
| Spatial | Smooths surfaces, keeps depth edges | Iterations<br>1–5<br>Sigma (px)<br>Differences much larger than this are treated as edges<br>Lambda<br>0.05–0.25: step size |
| Hole Fill | Fills short holes along rows, then columns | Max side diff (px)<br>Sides this close are joined smoothly; further apart, the hole takes the farther side<br>Max width<br>Longest hole filled (default 16); 0: any, which can leave horizontal streaks<br>Greyed out with the NSDNet engine, whose depth has no holes |
| Temporal | Reduces frame-to-frame jitter | Alpha<br>0.05–1: weight of the current frame; lower is steadier but follows motion later<br>Reset (px)<br>A change of this much or more is taken as motion and not blended (default 2; larger values leave trails behind moving objects)<br>Hold holes (frames)<br>How long a pixel that drops out keeps its last value |

- 2D and 3D have separate post-processing settings. The section name changes to Post-Processing (2D) or
  Post-Processing (3D) with the view.
- The filters apply the same way to every camera and depth engine (CND, NSDNet, SGBM). For CNS in 3D, Point Cloud
  Filters are available as well.
- The line under the 3D view shows the number of points.

**Capture**

Saves the color image and depth to files. It saves the frames that arrive after the button is pressed, so during Pause it
saves new frames, not the paused one. Files go to the `capture/` folder under the directory the
viewer was started from. Started from the top of the repository, that is `libcndcam/capture/`.

| Item | Description |
|---|---|
| Save Frame | Saves the color image to a file<br>If the name is empty, frame_&lt;time&gt;_&lt;eye&gt;<br>For the CNS session, see [3.10](#310-capture) |
| Depth Format | RAW: headerless uint16 little-endian<br>CSV: a table of Z values<br>For the unit, see the .meta.txt saved with it<br>0 is invalid |
| Save Depth | Saves the depth to a file<br>If the name is empty, frame_&lt;time&gt;_depth_&lt;W&gt;x&lt;H&gt; |
| Number, -, + | Number of consecutive frames saved per press |

- An absolute path in the name saves to that path instead of `capture/`. A file with the same name is overwritten.
- Saved depth does not include the viewer's Post-Processing. The CND session saves the depth sent by the camera.

## Appendix A. Preset

A preset file is a YAML file with ISP settings. Preset file paths are set per baseline under `isp_presets` in
`cndcam_config.yaml` ([3.6](#36-cndcam_configyaml-and-presets)). Without a path, the code's default values are used.

```yaml
# cndcam_config.yaml
cndcam_viewer_config:
  isp_presets:
    - { baseline_mm: 20, file: "my_isp_20.yaml" }
    - { baseline_mm: 60, file: "my_isp_60.yaml" }
```

A preset file puts its sections under the top-level `cndcam_preset` and lists only the keys to change. Keys left out
use their default values; an unknown key is an error. For on and off, 1 and 0 can also be used.

This is a preset file example.

```yaml
# my_isp_20.yaml
%YAML:1.0
---
cndcam_preset:
   isp:
      auto_white_balance: off
      ae:
         flicker: 50
```

The keys the `isp` section can hold are below.

### A.1 isp

ISP settings. None ships: the ISP's tuning is the module profile installed with the SW ISP, with `/var/lib/nexell_swisp/overrides.yaml` over it when present; write the keys you want to change in the `isp` section of a file of your own and name it under `isp_presets`.

| Key | Values | Description |
|---|---|---|
| auto_exposure | on, off | Auto exposure |
| auto_white_balance | on, off | Auto white balance |
| awb | File path, off | Color calibration file used instead of the module profile's (white balance and color correction)<br>Relative to the folder the viewer runs from; when the file is not there, the module profile's is used<br>off: no auto white balance and no color matrix |

The gain and exposure keys are not applied. Adjust them in HW Controls. An ae.target or ae.flicker out of range is an error, and
the camera opens without the preset; other values out of range are clamped into range by the SW ISP, which says so in
the log. The defaults are those of the SW ISP 0.10's common settings (`isp_defaults`); the module and usage
profiles and `overrides.yaml` can change them (the installed `view_low_light`/`view_high_light` usages set luma radius 4 and sharpening
natural 1.8).

**isp.ae** (auto exposure)

| Key | Values | Description |
|---|---|---|
| target | 1–254 | Target brightness, as an 8-bit sRGB value<br>Higher is brighter<br>Default 118 (linear 0.18, mid grey) |
| max_exposure | Integer | Longest exposure time auto exposure uses (µs)<br>Gain makes up the rest<br>Longer gives more motion blur<br>-1: the longest the frame rate allows, 0: the default (16667) |
| flicker | 0, 50, 60 | Holds the exposure time to the lighting flicker frequency<br>0: off, 50: 50 Hz, 60: 60 Hz (default) |
| ev | -2–2 | Exposure compensation (stops)<br>+ brighter, - darker<br>Default 0 |
| speed | 0.25–2 | Convergence speed, a multiple of the tuned steps<br>Faster also overshoots more on a large change<br>Default 1 |
| roi.x, roi.y | 0–1 | Top-left corner of the metering region, as fractions of the frame<br>Default 0 |
| roi.w, roi.h | 0.1–1 | Width and height of the metering region, as fractions of the frame<br>Default 1 (the whole frame) |

**isp.denoise** (noise reduction)

| Key | Values | Description |
|---|---|---|
| enabled | on, off | Luma and chroma noise reduction together |
| strength | 0–3 | Luma noise reduction strength<br>Higher removes more noise but loses detail<br>Default 1 |
| chroma_strength | 0–3 | Chroma noise reduction strength<br>Higher removes more noise but can bleed color edges<br>Default 1.5 |
| luma | bilateral, nlm | Luma noise reduction method<br>bilateral: edge-preserving average (default)<br>nlm: non-local means, slower |
| radius | 1–4 | Luma window radius (pixels)<br>A sensor mode may allow less (4000x3000: 1); the SW ISP lowers it and logs it<br>Default 2 |
| chroma_radius | 1–4 | Chroma window radius (quarter-resolution cells)<br>Default 3 |
| chroma_coarse | 0–4 | Coarse chroma level radius (16-pixel cells)<br>0: off<br>Default 2 |

**isp.shading** (lens shading correction)

| Key | Values | Description |
|---|---|---|
| strength | 0–4 | Share of the module's lens curve applied<br>0: off, 1: the measured curve (default), above 1 over-corrects |
| gain_limit | 1–4.6 | Highest correction gain<br>1: off<br>Default 4.6 |
| high_gain_limit | 1–gain_limit | The ceiling at high sensor gain, so dark corners do not lift the read noise as far<br>Default 4.6 (not lowered) |
| high_gain_from_x | 1–16 | Sensor gain (x) from which the ceiling is lowered<br>Default 4 |

**isp.tone** (tone curve)

| Key | Values | Description |
|---|---|---|
| curve | srgb, gamma | Tone curve<br>srgb: the sRGB standard curve (default)<br>gamma: a curve set by the gamma value |
| gamma | Above 0, up to 4 | Value of the gamma curve<br>Giving only this key selects the gamma curve<br>Default 2.2 |
| lift | 0–0.12 | Lifts the mid-tones<br>Higher makes them brighter<br>0: off (default) |
| contrast | 0–1 | Mid-tone contrast<br>Higher gives stronger contrast<br>0: off (default) |
| toe_sigmas | 0–1 | Shadow toe: crushes the darkest values, in read-noise sigmas at the running gain, so dark noise does not show on black<br>0: off<br>Default 0.17 |

**isp.sharpen** (sharpening)

| Key | Values | Description |
|---|---|---|
| profile | off, natural, crisp | Sharpening profile<br>off: none (default) |
| strength | 0–2 | Multiplies the profile's strength<br>Default 1 |
| gain_floor | 0.01–1 | Share of the strength left at x16 sensor gain (falling from x2)<br>1: does not back off<br>Default 0.5 |

**isp.ccm** (color correction matrix)

| Key | Values | Description |
|---|---|---|
| mode | off, on | Color correction matrix<br>off: not used<br>on: the color calibration's matrix for the white balance in use (default) |

**Keys no longer applied**

Older presets still load, but these keys are ignored with a message in the log.

| Key | Where it is now |
|---|---|
| ae.dark_ref, ae.dark_slope, ae.highlight_max, ae.clip_limit | Removed with the old exposure loop |
| shading.enabled, shading.limit | `shading.strength` (0: off) or `shading.gain_limit` (1: off); `shading.gain_limit` |
| fpn.* | Fixed-pattern noise correction was removed |
| ccm.mode custom, ccm.matrix | A matrix of your own is not taken; use a color calibration file (`awb`) |
