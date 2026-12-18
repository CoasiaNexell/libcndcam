# CNDCAM SDK

The CNDCAM SDK is a C++ SDK for CND depth cameras and CNS stereo cameras. This page provides an
overview, and each section links to the related documents.

[Quick Guide](doc/QUICK_GUIDE.md) ([Korean](doc/QUICK_GUIDE_KO.md)) — Download, build, and run your first demo.

[User Guide](doc/USER_GUIDE.md) ([Korean](doc/USER_GUIDE_KO.md)) — Use the cndcam-viewer application.

## 1. Cameras

The SDK supports two camera families. CND cameras are depth cameras, which output depth computed on
the camera. CNS cameras are stereo cameras, which output left and right images for depth computation
on the host.

<table>
  <tr>
    <td align="center"><b>Baseline</b></td>
    <td colspan="2" align="center"><b>CND</b></td>
    <td colspan="2" align="center"><b>CNS</b></td>
  </tr>
  <tr>
    <td rowspan="2" align="center"><b>60 mm</b></td>
    <td colspan="2" align="center">CND100</td>
    <td colspan="2" align="center">CNS100</td>
  </tr>
  <tr>
    <td align="center"><img src="doc/images/readme/cnd100_front.jpg" alt="CND100 front" width="200"><br>Front</td>
    <td align="center"><img src="doc/images/readme/cnd100_side.jpg" alt="CND100 side" width="200"><br>Side</td>
    <td align="center"><img src="doc/images/readme/cns100_front.jpg" alt="CNS100 front" width="200"><br>Front</td>
    <td align="center"><img src="doc/images/readme/cns100_back.jpg" alt="CNS100 back" width="200"><br>Back</td>
  </tr>
  <tr>
    <td rowspan="2" align="center"><b>20 mm</b></td>
    <td colspan="2" align="center">CND110</td>
    <td colspan="2" align="center">CNS101</td>
  </tr>
  <tr>
    <td align="center"><img src="doc/images/readme/cnd110_front.jpg" alt="CND110 front" width="200"><br>Front</td>
    <td align="center"><img src="doc/images/readme/cnd110_side.jpg" alt="CND110 side" width="200"><br>Side</td>
    <td align="center"><img src="doc/images/readme/cns101_front.jpg" alt="CNS101 front" width="200"><br>Front</td>
    <td align="center"><img src="doc/images/readme/cns101_back.jpg" alt="CNS101 back" width="200"><br>Back</td>
  </tr>
  <tr>
    <td align="center"><b>Connection</b></td>
    <td colspan="2" align="center">USB</td>
    <td colspan="2" align="center">GMSL</td>
  </tr>
  <tr>
    <td align="center"><b>Depth is calculated by</b></td>
    <td colspan="2" align="center">a chip in the camera</td>
    <td colspan="2" align="center">the host, in software</td>
  </tr>
  <tr>
    <td align="center"><b>Host</b></td>
    <td colspan="2" align="center">Linux PC, Raspberry Pi, Jetson, Windows</td>
    <td colspan="2" align="center">Linux, on a Jetson board</td>
  </tr>
  <tr>
    <td align="center"><b>Application</b></td>
    <td colspan="2" align="center">cndcam-viewer (CND session)</td>
    <td colspan="2" align="center">cndcam-viewer (CNS session)</td>
  </tr>
</table>

The ISP, rectification, and depth computation run in the camera on CND cameras and on the host on CNS cameras.

<p align="center">
  <img src="doc/images/readme/cnd_cns_processing.png" alt="Where processing runs on CND and CNS cameras" width="900">
</p>

The baseline is the distance between the two lenses. A shorter baseline is suited to near-range
measurement, and a longer baseline to longer-range measurement.

A CND camera is connected to the host with a USB cable. A CNS camera is connected to a Jetson board
with two FAKRA cables.

### Specifications

| | CND100 | CND110 | CNS100 | CNS101 |
|---|---|---|---|---|
| Depth range | Varies by resolution\* | Varies by resolution\* | Varies by resolution & depth engine\* | Varies by resolution & depth engine\* |
| Interface | USB 3.2 Gen 1 | USB 3.2 Gen 1 | GMSL2 | GMSL2 |
| Operating temperature | 0 – 40 °C | 0 – 40 °C | -20 – 60 °C | -20 – 60 °C |

\* Depth range varies with the selected resolution and baseline (and, on CNS cameras, with the host depth engine and disparity settings). Typical reference ranges are around 0.23 – 5 m (CND100), 0.10 – 1 m (CND110), 0.19 – 2.83 m (CNS100), and 0.07 – 0.94 m (CNS101).

### Resolution and Frame Rate

#### CND100 and CND110

| Image mode | Color stream | Depth stream | FPS |
|---|---|---|---|
| L+R | 1920x1440 (x2) | - | 20 |
| L+R | 1920x1080 (x2) | - | 25 |
| L+R | 1280x960 (x2) | - | 20 (for calibration) |
| L+R | 1280x720 (x2) | - | 30 (for calibration) |
| L+R | 640x480 (x2) | - | 120 (for calibration) |
| L'+R'+D | 1280x960 (x2) | 1280x960 | 20, 15, 10 |
| L'+D | 1280x960 | 1280x960 | 20, 15, 10 |
| L'+R'+D | 1280x720 (x2) | 1280x720 | 30, 15, 10 |
| L'+D | 1280x720 | 1280x720 | 60, 30, 15 |
| L'+D | 640x480 | 640x480 | 120, 60, 30, 15 |

- In the image mode, L and R are the left and right sensor images, a prime (') marks an image
  rectified by the camera, and D is depth computed by the camera, aligned to L'.
- Color resolution is that of one image. (x2) marks modes that output the left and right images side
  by side in one frame.
- The color and depth images arrive on two video devices.
- L+R at 1920x1440 and 1920x1080 is also available with MJPEG color.

On USB 2.0, only L'+D is available, with MJPEG color, at 3 fps (1280x960), 5 fps (1280x720), and 15 fps
(640x480).

#### CNS100 and CNS101

| Resolution | FPS |
|---|---|
| 4000x3000 | 28, 15 |
| 2000x1500 | 30, 15, 10 |
| 1920x1440 | 30, 15, 10 |
| 1920x1080 | 30, 15, 10 |
| 1280x960 | 60, 30, 15 |
| 1280x720 | 60, 30, 15 |
| 640x480 | 120, 60, 30 |

- The unrectified left and right images arrive on two video devices, one per sensor.
- Resolution is that of one image; both images have the same resolution.
- Rectification and depth are computed on the host.

## 2. SDK Overview

The SDK provides camera access and depth processing through a common frame format for both camera
families. Applications link the required C++ libraries; a C API is also available for camera functions, and a Python module (`cndcam`) binds part of the C++ API.

- **Camera access and control:** Capture color and depth frames, and control resolution and exposure.
- **Host depth processing:** Process CNS stereo images with ISP, rectification and depth computation.
  Choose SGBM on the CPU or NSDNet on the Jetson GPU.
- **Depth post-processing:** Filter depth from any source in disparity (edge-preserving smoothing,
  hole fill, temporal) on the CPU or the GPU, with functions your code calls.
- **Calibration access:** Read calibration from the camera or load it from a file.
- **Visualization:** Display color, depth, and 3D point clouds.
- **Error reporting:** Status-aware camera and pipeline operations return a status code and a message
  (DeviceNotFound, PermissionDenied, Timeout, Disconnected, ...), through Status in C++ and
  cndcam_last_status() / cndcam_last_message() in C. Device hot-plug is reported through
  Context::setDevicesChangedCallback(), and setLogCallback() can redirect SDK diagnostics from the default console sink
  (stdout for lower levels, stderr for warnings and errors). Other bool APIs follow their individual contracts.
  See [Depth Camera](src/cndcam_depthcam/README.md#error-handling).

Depth is output as a 16-bit value per pixel. Multiply it by the frame's depth scale to obtain depth
in meters. A value of 0 indicates an invalid measurement, which can occur on textureless surfaces
or objects closer than the minimum range.

## 3. SDK Architecture

The SDK is positioned between the application and platform layers, and consists of the parts shown
below.

<p align="center">
  <img src="doc/images/readme/architecture.png" alt="CNDCAM SDK architecture" width="1158">
</p>

Blue indicates components provided by this project, violet indicates external platforms and libraries,
and orange indicates hardware.

### Modules

The CNDCAM SDK area of the diagram contains the following modules, together with
[AI Models](#ai-models) and [Data Files](#data-files).

| Module | Library | Role |
|---|---|---|
| [Depth Camera](src/cndcam_depthcam/README.md) | `cndcam_depthcam` | Camera access and capture for both families; ISP for CNS cameras |
| [Calibration Store](src/cndcam_calibstore/README.md) | `cndcam_calibstore` | Access to calibration stored on the camera |
| [Rectify](src/cndcam_rectify/README.md) | `cndcam_rectify` | Lens distortion correction and rectification |
| [Calculate Depth](src/cndcam_calcdepth/README.md) | `cndcam_calcdepth` | Depth computation (SGBM, NSDNet) |
| [Depth Filter](src/cndcam_depthfilter/README.md) | `cndcam_depthfilter` | Depth post-processing in disparity, called by the application (CPU and CUDA) |
| [Image Viewer](src/cndcam_imageviewer/README.md) | `cndcam_imageviewer` | Viewer for color, depth, and 3D point clouds |
| [Core](src/cndcam_core/README.md) | `cndcam_core` | Types shared across modules |

CND applications primarily use Depth Camera. CNS applications also use Rectify and Calculate Depth.

### Stereo Depth Pipeline

On CND cameras, depth is computed on the camera. On CNS cameras, the following modules run on the
host.

```mermaid
flowchart LR
    D["Depth Camera"] --> R["Rectify"] --> C["Calculate Depth"] --> V["Image Viewer"]
    B["Calibration Store"] --> R
```

Arrows show the data flow between modules. The SDK publishes depth (and, for host stereo, disparity)
unfiltered; Depth Filter holds the post-processing functions that applications call themselves, and
Image Viewer is one such user.

Rectify needs calibration for the individual camera unit. Calibration Store reads it from the camera;
a calibration file can also be supplied. Using another unit's calibration can cause depth errors.
Calibration is generated by a separate tool, outside this SDK.

### Software ISP

Software ISP is part of Depth Camera. It uses CUDA on Jetson to convert CNS raw Bayer images to
BGR or grayscale images, with image correction and statistics for auto exposure.

### AI Models

NSDNet runs on TensorRT using the engine files in `resource/models/`, which the Jetson build links to the board's
JetPack (`resource/models_jetpack6.2.1/` or `resource/models_jetpack7.2.2/`). Models cover 20 mm and 60 mm
baselines in Large, Normal, Small, and Nano variants. Engine files depend on the TensorRT version and
GPU architecture, so an engine built elsewhere may need to be regenerated on the target. See the
[model description](resource/models_jetpack6.2.1/README_Model.md) for variants and performance.

### Data Files

CNS processing uses YAML files for calibration and image-quality tuning:

| Data | Location | Purpose |
|---|---|---|
| [Calibration](doc/CALIBRATION_FORMAT.md) | Module EEPROM, or a file given at open | Per-camera lens parameters and geometry for Rectify |
| [Tuning](prebuilt/nexell_swisp/README.md) | `/usr/share/nexell_swisp/profiles/cns/` | White balance and color correction for Depth Camera |

## 4. Platform

### CUDA

CUDA is the GPU runtime on a Jetson board. When the SDK is built with CUDA, Software ISP, Rectify,
Image Viewer, and the NSDNet engine of Calculate Depth use it to run on the GPU.

### nv_s5k3lu Driver

nv_s5k3lu is the Jetson kernel driver for CNS cameras. It provides the video devices and access to
the calibration stored on the camera. It consists of kernel modules and a device tree overlay. To
build and install the driver, see the [driver build guide](resource/driver/tools/BUILD_GUIDE.md).

## 5. Applications

The SDK includes one viewer application, `cndcam-viewer`. It shows both camera families in one
window, each in a session of its own: the CND session displays what a CND camera outputs, and the
CNS session computes and displays depth from a CNS camera or from a saved image pair. Switch sessions
with the CNS and CND buttons at the top right; change the camera and its mode in the Controls panel and
press Apply. See the [User Guide](doc/USER_GUIDE.md) ([Korean](doc/USER_GUIDE_KO.md)).

The viewer's settings are in `apps/config/cndcam_config.yaml`. Its `startup` section sets the session
the viewer starts in and the CNS camera, mode, and depth engine it opens at startup. The rest maps each
case to its files: the NSDNet engine for the module's baseline and the resolution, and, if any, an
ISP preset per baseline. The SGBM matcher is set in the viewer's Controls panel (rows under Depth Engine while SGBM
is picked), and depth post-processing in its Depth > Post-Processing panel. No ISP preset ships: the ISP's
tuning is the module profile installed with the SW ISP (with `/var/lib/nexell_swisp/overrides.yaml` over it for a board's own changes), and an ISP preset is a file of your own with an
`isp` section. By default none is applied.

## 6. Getting Started

The Quick Guide describes how to download and build the SDK, connect a camera, and run a viewer
application on Linux PC, Jetson, and Windows. See the [Quick Guide](doc/QUICK_GUIDE.md).

## 7. Application Development

To develop an application with the SDK, see the following tutorials.

- [Stereo tutorial](tutorials/tutorial_stereo/README.md): computes depth with NSDNet on a Jetson board, from CNS cameras or recorded images
- [Depth camera tutorial](tutorials/tutorial_depth/README.md): opens a CND camera and displays its color and depth frames

To publish camera output as ROS 2 topics, see the [ROS 2 package](ros2/README.md).

For the classes and functions of each SDK module, see the [API Reference](doc/API_REFERENCE.md).

## 8. License

libcndcam is licensed under the [Apache License 2.0](LICENSE); see also [NOTICE](NOTICE).

Two parts are under licenses of their own:

- `prebuilt/nexell_swisp/`: the Nexell SW ISP, a proprietary binary package of CoAsia Nexell ([its license](prebuilt/nexell_swisp/LICENSE)).
- The driver BSP submodule (`resource/driver/platform/Jetson/cndcam_jetson_bsp`): GPL-2.0-only.
