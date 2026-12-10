# CNDCAM Python API Reference

This document lists the public API of the `cndcam` Python module: the classes, functions, and the rules for using
them. Each entry names the C++ call it corresponds to; what the call does is in the
[C++ API Reference](API_REFERENCE.md). To build and load the module, see the [README](../python/README.md) (Korean).

## Contents

- [1. Overview](#1-overview)
  - [1.1 The Module](#11-the-module)
  - [1.2 Names](#12-names)
  - [1.3 Errors](#13-errors)
  - [1.4 Images and GPU Buffers](#14-images-and-gpu-buffers)
  - [1.5 Threads](#15-threads)
- [2. Common Types](#2-common-types)
  - [2.1 StatusCode and Error](#21-statuscode-and-error)
  - [2.2 PixelFormat](#22-enums)
  - [2.3 Intrinsics](#23-intrinsics)
  - [2.4 CudaImage](#24-cudaimage)
  - [2.5 Frame](#25-frame)
  - [2.6 Calibration Types](#26-calibration-types)
- [3. Cameras](#3-cameras)
  - [3.1 create_depth_camera](#31-create_depth_camera)
  - [3.2 DepthCamera](#32-depthcamera)
  - [3.3 create_stereo_camera](#33-create_stereo_camera)
  - [3.4 StereoOpenParams](#34-stereoopenparams)
  - [3.5 StereoFrame](#35-stereoframe)
  - [3.6 StereoCamera](#36-stereocamera)
  - [3.7 Capabilities](#37-capabilities)
  - [3.8 Pipeline API](#38-pipeline-api)
  - [3.9 AlignDecorator](#39-aligndecorator)
  - [3.10 Library Version](#310-library-version)
- [4. Calibration Store](#4-calibration-store)
- [5. Rectification](#5-rectification)
  - [5.1 Calibration Files](#51-calibration-files)
  - [5.2 Rectifier](#52-rectifier)
- [6. Depth Computation](#6-depth-computation)
  - [6.1 StereoParams](#61-stereoparams)
  - [6.2 create_calc_depth](#62-create_calc_depth)
  - [6.3 CalcDepth](#63-calcdepth)
  - [6.4 StereoPipeline](#64-stereopipeline)
  - [6.5 cuda_synchronize](#65-cuda_synchronize)
- [7. cndcam.swisp](#7-cndcamswisp)
  - [7.1 ISP Settings](#71-isp-settings)
  - [7.2 IspSession](#72-ispsession)

## 1. Overview

What the module contains and the rules that apply to every call.

### 1.1 The Module

Import it as `import cndcam`. Building the module and putting it on the module search path are described in the
[README](../python/README.md#빌드) (Korean).

A class is in the module only when the library behind it is part of the SDK build. `hasattr(cndcam, "Rectifier")`
tells whether the stereo classes are there. The sections of the optional parts say what they need.

### 1.2 Names

A Python name is the C++ name in `snake_case`, with the same arguments in the same order (the rules are in the
[README](../python/README.md#이름과-호출-규칙)), so what a call does is in the C++ API Reference under the same name.

- `DepthCamera`, `StereoCamera`, and `StereoPipeline` work with `with`; leaving the block calls `close()`.
- A feature that a camera may not have is asked for with an `as_*()` method, which returns `None` when the camera
  does not have it (see [3.7 Capabilities](#37-capabilities)).

### 1.3 Errors

A call returns its result and raises `cndcam.Error` when it fails. The error carries a
[StatusCode](#211-enum-statuscode), the reason, and the OS error number.

- `as_*()` returns `None` when the camera does not have the feature, and does not raise.
- A capability call that fails raises `Error` with `StatusCode.BackendError` (see [3.7](#37-capabilities)).
- An argument of the wrong Python type raises `TypeError`. A numpy array of the wrong dtype or shape raises `Error`
  with `InvalidParam`.

The codes these calls raise:

| Call | Code | When |
|---|---|---|
| `create_depth_camera`, `create_stereo_camera`, `create_calc_depth` | `NotSupported` | unknown name, or a backend not in the build |
| `load_stereo_calibration_yaml` | `IoError` | the file cannot be read |
| `load_stereo_calibration_yaml`, `parse_stereo_calibration_yaml` | `CalibError` | the text is not a calibration |
| `select_stereo_rectify_params` | `CalibError` | no mode, or more than one, matches the query |
| `Rectifier.rectify`, `rectify_cuda` | `InvalidParam` | the rectifier is not ready, an input is empty, or the size differs from the calibration mode's |
| `Rectifier.rectify_cuda` | `NotSupported` | the build or the machine has no CUDA rectifier |
| `StereoPipeline.process`, `rectify_stage`, `depth_stage` | `InvalidParam` / `BackendError` | the pipeline is not open, an input is empty, or the size differs / the rectifier or the depth engine fails |
| `StereoPipeline.copy_depth_to_host`, `copy_color_to_host` | `InvalidParam` | the frame has no such image |
| `StereoCamera.set_host_frames` | `NotSupported` | the camera has no `IStereoHostFrames` capability |
| `cuda_synchronize` | `NotSupported` / `BackendError` | the module has no CUDA / CUDA reported an error |
| a numpy image argument | `InvalidParam` | not `uint8`, or not `(h, w, 3)` or `(h, w)` |
| an image of a format numpy cannot hold (YUYV, NV12) | `NotSupported` | |


### 1.4 Images and GPU Buffers

Host images are numpy arrays. The SDK's buffers are copied, so an array stays valid for as long as Python keeps
it. An image that a frame does not have is `None`.

| PixelFormat | numpy array |
|---|---|
| `BGR8`, `RGB8` | `uint8`, shape `(height, width, 3)` |
| `GRAY8` | `uint8`, shape `(height, width)` |
| `Z16`, `BAYER_*16` | `uint16`, shape `(height, width)` |
| `DEPTH_F32`, `DISPARITY_F32` | `float32`, shape `(height, width)` |

A `Z16` depth value times `intrinsics().depth_scale` is meters. A raw value of `0` is invalid depth.

Images you pass to a call are `uint8` arrays of shape `(h, w, 3)` (BGR8) or `(h, w)` (GRAY8). The ISP takes
`uint16` Bayer mosaics of shape `(h, w)`.

GPU memory is a [CudaImage](#24-cudaimage). Python cannot read it. A `CudaImage` goes from the call that produced
it to the next call (`Rectifier.rectify_cuda`, `CalcDepth.calc_cuda_frame`), or is copied to the host with
[StereoPipeline.copy_color_to_host](#64-stereopipeline) and `copy_depth_to_host`. It is valid until the producer's
next call. Frames from a camera keep their memory alive for as long as the
`CudaImage` is held.

### 1.5 Threads

These calls release the Python global interpreter lock while they wait or compute, so other Python threads run:
`open_device`, `grab_frame`, `open_engine`, `calc_frame`, `calc_cuda_frame`, `Rectifier.rectify`,
`rectify_cuda`, `StereoPipeline.open_with_status`, `grab_with_status`, `process`, `rectify_stage`, `depth_stage`,
`StereoPipeline.copy_*_to_host`, `cuda_synchronize`, `IspSession.process`, the capability calls that return
`bool` (they talk to the device), and the pipeline API's calls that open, start, stop, or wait (`Context.query_devices`,
`create_device`, `get_device*`, `Sensor.open`, `start`, `stop`, `close`, `Pipeline.start`, `stop`, `wait_for_frames`,
`poll_for_frames`).

A callback of the [pipeline API](#38-pipeline-api) runs on an SDK thread and holds the lock while it runs, so keep it
short. An exception it raises is printed and does not reach the SDK thread.

Which objects can be used from several threads: [10.2 Threads](API_REFERENCE.md#102-threads) of the C++ API Reference.

## 2. Common Types

Types that the other parts pass around. They correspond to cndcam_core.

### 2.1 StatusCode and Error

#### 2.1.1 enum StatusCode

C++: [StatusCode](API_REFERENCE.md#98-statushpp). The names and the numbers are the same.

| Value | Number |
|---|---|
| `Ok` | 0 |
| `InvalidParam` | 1 |
| `DeviceNotFound` | 2 |
| `DeviceBusy` | 3 |
| `PermissionDenied` | 4 |
| `Timeout` | 5 |
| `BackendError` | 6 |
| `NotSupported` | 7 |
| `Disconnected` | 8 |
| `IoError` | 9 |
| `CalibError` | 10 |
| `InternalError` | 11 |

#### 2.1.2 exception Error

A failed SDK call. A subclass of `RuntimeError`. `str(error)` is the code name and the reason, such as `DeviceNotFound: no camera with serial ...`.

| Attribute | C++ | Description |
|---|---|---|
| `status` | `Status::code()` | the [StatusCode](#211-enum-statuscode) |
| `message` | `Status::message()` | the reason |
| `system_code` | `Status::systemCode()` | the OS error (errno or `GetLastError()`), `0` when none |

```python
try:
    camera.open_device()
except cndcam.Error as error:
    if error.status == cndcam.StatusCode.DeviceNotFound:
        ...
```

#### 2.1.3 class Status

C++: [Status](API_REFERENCE.md#98-statushpp). What a callback of the [pipeline API](#38-pipeline-api) receives (a
streaming failure, a reconnect) and what `Sensor.get_last_status()` returns. A call that fails raises
[Error](#212-exception-error) instead of returning a `Status`.

| Python | C++ |
|---|---|
| `Status()`, `Status(code, message="", system_code=0)` | `Status()`, `Status(code, message, system_code)` |
| `ok()`, `bool(status)` | `ok()`, `operator bool` |
| `code()`, `message()`, `system_code()` | `code()`, `message()`, `systemCode()` |
| `to_string()` | `toString()` |

### 2.2 Enums

C++ names; the same values.

| Enum | C++ | Values |
|---|---|---|
| `PixelFormat` | [PixelFormat](API_REFERENCE.md#911-enum-class-pixelformat) | `Unknown`, `BGR8`, `RGB8`, `YUYV`, `NV12`, `GRAY8`, `Z16`, `DEPTH_F32`, `BAYER_GRBG16`, `BAYER_RGGB16`, `BAYER_BGGR16`, `BAYER_GBRG16`, `DISPARITY_F32` |
| `DeviceFamily` | [DeviceFamily](API_REFERENCE.md#921-enum-class-devicemodel-devicefamily) | `CND`, `CNS` |
| `DeviceModel` | [DeviceModel](API_REFERENCE.md#921-enum-class-devicemodel-devicefamily) | `CND100`, `CND110`, `CNS100`, `CNS101` |
| `DistortionModel` | [DistortionModel](API_REFERENCE.md#927-enum-class-distortionmodel) | `None_`, `PlumbBob`, `RationalPolynomial`, `Equidistant` |
| `CalibrationSource` | [CalibrationSource](API_REFERENCE.md#928-enum-class-calibrationsource) | `Unknown`, `Estimated`, `HostFile`, `DeviceFlash`, `DeviceEeprom` |
| `DepthComputeDevice` | `DepthComputeDevice` (`types.hpp`) | `Unknown`, `Cpu`, `Cuda` |

`None` and `pass` are Python keywords, so these names end in `_`: `DistortionModel.None_`, `CalibrationModeQc.pass_`.

### 2.3 Intrinsics

#### 2.3.1 class Intrinsics

C++: [Intrinsics](API_REFERENCE.md#9211-struct-intrinsics). The camera model of a depth image.

| Attribute | Type | Description |
|---|---|---|
| `width`, `height` | int | image size the model applies to |
| `fx`, `fy`, `cx`, `cy` | float | focal length and principal point (px) |
| `depth_scale` | float | `Z16` value to meters |
| `distortion_model` | `DistortionModel` | distortion model |
| `distortion` | list of 5 floats | k1, k2, p1, p2, k3 |
| `calibration_source` | `CalibrationSource` | where fx, fy, cx, cy came from |

`Intrinsics()` makes an empty model. `Intrinsics(camera_intrinsics)` takes the size and the pinhole values of a
[CameraIntrinsics](#261-class-cameraintrinsics). A `CameraIntrinsics` is also accepted wherever an `Intrinsics`
is wanted, such as `StereoParams.left_intrinsics`.

#### 2.3.2 class StereoIntrinsics

C++: [StereoIntrinsics](API_REFERENCE.md#9220-struct-stereointrinsics). Read-only attributes: `left` and `right`
(`Intrinsics`), `baseline_m` (float), `calibration_source` (`CalibrationSource`).

#### 2.3.3 class OpenParams

C++: [OpenParams](API_REFERENCE.md#9212-struct-openparams). How to open a depth camera, given to
[DepthCamera.open_device](#32-depthcamera). `OpenParams()` holds the C++ defaults. All attributes can be read and
written.

| Attribute | Description |
|---|---|
| `model` | `DeviceModel`. The device's own model is used when they differ |
| `width`, `height` | depth resolution. `0` for the model's default |
| `fps` | frame rate. `0` for the model's default |
| `serial` | serial of the camera to open. Empty for the first device |
| `align_to_color` | align depth to color. Ignored by devices without support |

### 2.4 CudaImage

C++: [CudaImageBuffer](API_REFERENCE.md#913-struct-cudaimagebuffer). A view of an image in GPU memory. Python cannot
read the pixels. See [1.4](#14-images-and-gpu-buffers) for how long a view is valid.

| Member | Description |
|---|---|
| `width`, `height`, `stride` | size in pixels, and bytes per row |
| `format` | the [PixelFormat](#22-enums) |
| `device_id` | the CUDA device |
| `empty()` | true when there is no image |

### 2.5 Frame

C++: [Frame](API_REFERENCE.md#9219-struct-frame). The result of `DepthCamera.grab_frame()` and
`CalcDepth.calc_frame()` or `calc_cuda_frame()`. `Frame()` makes an empty frame. All attributes are read-only
except `cuda_color`.

| Attribute | Type | Description |
|---|---|---|
| `color` | `uint8` `(h, w, 3)` BGR, or `None` | color image |
| `color_right` | `uint8` `(h, w, 3)`, or `None` | right image, in modes that deliver a pair with depth |
| `depth` | `uint16` `(h, w)`, or `None` | depth (Z16) |
| `confidence` | `uint8` `(h, w)`, or `None` | per-pixel confidence |
| `disparity` | `float32` `(h, w)`, or `None` | disparity in model output pixels |
| `timestamp_ns`, `seq` | int | frame time and frame number |
| `intrinsics` | `Intrinsics` | camera model of the depth |
| `stereo_capture` | `StereoCaptureMeta` | capture metadata of the stereo pair |
| `pipeline_started_ns`, `pipeline_rectified_ns`, `pipeline_depth_ns` | int | `StereoPipeline` stage times; `0` when no pipeline made the frame |
| `disparity_baseline_m` | float | rectified baseline for converting disparity to meters |
| `depth_compute` | `DepthComputeDevice` | where a host stereo engine computed the depth; `Unknown` for a camera that measures depth itself |
| `cuda_color` | `CudaImage` | color in GPU memory. Can be set: it is how a rectified GPU image is given to `StereoPipeline.copy_color_to_host` |
| `cuda_color_right`, `cuda_depth`, `cuda_disparity` | `CudaImage` | the same images in GPU memory |

#### 2.5.1 class StereoCaptureMeta

C++: [StereoCaptureMeta](API_REFERENCE.md#9218-struct-stereocapturemeta). Per-sensor capture metadata of a stereo
pair, in `Frame.stereo_capture` and `StereoFrame.capture`. All attributes are read-only and have the C++ names:
`valid`, `left_timestamp_ns`, `right_timestamp_ns`, `left_sequence`, `right_sequence`, `pair_delta_ns`,
`isp_config_id`, the stage times (`left_wait_started_ns`, `left_dequeued_ns`, `left_uploaded_ns`,
`left_processed_ns`, `left_downloaded_ns`, and the same for `right_`), `ae_written_ns`, `sensor_gain_left`,
`sensor_gain_right`, `sensor_gain_factor`, and `ae` (an `AeDiagnostics`).

`AeDiagnostics` holds the auto exposure state as of the frame, with the C++ names: `active`, `state`, `metered`,
`committed`, `at_limit`, `exposure_us`, `exposure_min_us`, `exposure_max_us`, `gain_x`, `gain_max_x`,
`write_failures`, `scene_log2`, `target_log2`, `error_stops`, `worst_saturation`, `frames_dropped`.

### 2.6 Calibration Types

These are read-only, except `CameraIntrinsics` and `RectifyCorrection`: they come from a calibration file, an EEPROM, or `select_stereo_rectify_params`. A fixed-size
array member, such as `R`, is a list.

#### 2.6.1 class CameraIntrinsics

C++: [CameraIntrinsics](API_REFERENCE.md#931-struct-cameraintrinsics). The pinhole model of one eye. `CameraIntrinsics()`
makes an empty model. All attributes can be read and written.

| Attribute | Description |
|---|---|
| `width`, `height` | image size |
| `fx`, `fy`, `cx`, `cy` | focal length and principal point (px) |
| `dist` | list of 8 floats: distortion coefficients, of which `num_dist` are used |
| `num_dist` | number of coefficients in use |

#### 2.6.2 Identity and Quality

| Class | C++ | Attributes |
|---|---|---|
| `CalibrationIdentity` | [CalibrationIdentity](API_REFERENCE.md#932-struct-calibrationidentity) | `format_version`, `serial_num`, `stereo_model`, `calibrated_at`, `source` (`CalibrationSource`) |
| `CalibrationQuality` | [CalibrationQuality](API_REFERENCE.md#935-struct-calibrationquality) | `num_views`, `rms_stereo`, `z_min_m`, `z_max_m`, `dist_ratio_z`, `z_log_ks`, `z_band_min`, `z_bands` (list of int), `present`. `-1` means not measured |
| `CalibrationModeQc` | [CalibrationModeQc](API_REFERENCE.md#936-struct-calibrationmodeqc) | `present`, `pass_`, `failed` (list of str), `views`, `rms`, `epipolar_dy`, `epipolar_edge`, `coverage`, `src_lost_pct` (each a list of 2 floats), `depth_error_max_pct`, `pose_diversity_deg`. `-1` means not measured |

#### 2.6.3 class CalibrationMode

C++: [CalibrationMode](API_REFERENCE.md#937-struct-calibrationmode). One output resolution of a calibration.

| Attribute | Description |
|---|---|
| `sensor_mode` | the sensor mode the entry describes |
| `read` | list of four ints: x, y, width, height of the window the sensor delivers |
| `rect_width`, `rect_height` | rectified output size |
| `rect_f`, `rect_cx`, `rect_cy` | rectified frame, both eyes |
| `qc` | `CalibrationModeQc` |

#### 2.6.4 Corrections

| Class | C++ | Attributes |
|---|---|---|
| `RectifyCorrection` | [RectifyCorrection](API_REFERENCE.md#938-struct-rectifycorrection) | `pitch_rad`, `roll_rad`, `vscale` (readable and writable; `RectifyCorrection()` is the identity), and the call `is_identity()` |
| `CalibrationCorrection` | [CalibrationCorrection](API_REFERENCE.md#939-struct-calibrationcorrection) | `present`, `value` (`RectifyCorrection`), `measured_at`, `method`, `samples`, `dy_rms_before`, `dy_rms_after`, `dy_median_before`, `dy_median_after`, `dy_p95_before`, `dy_p95_after` |

#### 2.6.5 class StereoCalibration

C++: [StereoCalibration](API_REFERENCE.md#9310-struct-stereocalibration). A parsed calibration file or EEPROM
document. Made by [load_stereo_calibration_yaml](#51-calibration-files),
[parse_stereo_calibration_yaml](#51-calibration-files), or [GmslEepromStore.load_document](#4-calibration-store).
`StereoCalibration()` makes an empty one.

| Attribute | Description |
|---|---|
| `identity` | `CalibrationIdentity` |
| `distortion_model` | `DistortionModel` |
| `sensor_width`, `sensor_height` | the frame all windows are in |
| `solve_window` | list of 4 ints |
| `left`, `right` | `CameraIntrinsics` |
| `R`, `T` | right eye relative to left: 9 and 3 floats, `T` in meters |
| `baseline_m` | baseline (m) |
| `R1`, `R2` | rectifying rotations, 9 floats each |
| `quality` | `CalibrationQuality` |
| `qc_at`, `qc_tool` | when and by which tool the per-mode QC was taken |
| `modes` | list of `CalibrationMode` |
| `correction` | `CalibrationCorrection` |

#### 2.6.6 class StereoRectifyParams

C++: [StereoRectifyParams](API_REFERENCE.md#9311-struct-stereorectifyparams). The rectification parameters of one
calibration mode, returned by [select_stereo_rectify_params](#51-calibration-files) and taken by
[Rectifier](#52-rectifier). It cannot be constructed in Python.

| Member | Description |
|---|---|
| `left`, `right` | `CameraIntrinsics` of the input window |
| `baseline_m` | baseline (m) |
| `R`, `T`, `R1`, `R2`, `P1`, `P2`, `Q` | lists of 9, 3, 9, 9, 12, 12, and 16 floats |
| `rect_width`, `rect_height` | rectified output size; `0` means the same as the input |
| `distortion_model` | `DistortionModel` |
| `identity`, `quality`, `qc` | `CalibrationIdentity`, `CalibrationQuality`, `CalibrationModeQc` |
| `sensor_mode` | the calibration mode |
| `read` | list of 4 ints: the window the sensor delivers |
| `correction` | the `RectifyCorrection` that `R2` already carries |
| `output_width()`, `output_height()` | rectified output size |

## 3. Cameras

Opening a camera and grabbing frames. Corresponds to cndcam_depthcam.

### 3.1 create_depth_camera

C++: [createDepthCamera](API_REFERENCE.md#211-createdepthcamera).

```python
cndcam.create_depth_camera(backend: str = "cnd100") -> DepthCamera
cndcam.create_depth_camera(model: DeviceModel) -> DepthCamera
cndcam.create_depth_camera(family: DeviceFamily) -> DepthCamera
```

Creates a CND camera object. It does not open the device.

- **backend:** `"cnd100"`, `"cnd110"`, or the legacy name `"cnd_usb"`.
- **model, family:** a product model or family, as in the C++ overloads.
- **Raises:** `Error` (`NotSupported`) for an unknown name or a backend not in the build.

### 3.2 DepthCamera

C++: [IDepthCamera](API_REFERENCE.md#221-class-idepthcamera). A camera that computes color and depth itself.

##### open_device

```python
camera.open_device(params: OpenParams = OpenParams()) -> None
```

C++: `openDevice(params)`. Opens the device and starts streaming.

- **params:** [OpenParams](#233-class-openparams). `params.serial` picks the camera; empty opens the first one.
- **Raises:** `Error` (`DeviceNotFound` when no camera is connected, `DeviceBusy` when another process has it).

##### grab_frame

```python
camera.grab_frame() -> Frame
```

C++: `grabFrame(frame)`. Waits for the next frame.

- **Returns:** the [Frame](#25-frame).
- **Raises:** `Error` (`Timeout` when a frame is dropped).

##### close, is_open, intrinsics

```python
camera.close() -> None
camera.is_open() -> bool
camera.intrinsics() -> Intrinsics
```

C++: `close()`, `isOpen()`, `intrinsics()`.

##### capture_mode

```python
camera.capture_mode() -> CaptureModeInfo | None
```

The capture mode that is running.

- **Returns:** the [CaptureModeInfo](#37-capabilities) of the running mode, or `None` when the backend has no
  selectable modes.

To list the modes or to change the mode, use [as_capture_mode_control()](#37-capabilities). The other capabilities
of the camera, such as exposure and white balance, are asked for with the `as_*()` methods of
[3.7](#37-capabilities).

### 3.3 create_stereo_camera

C++: [createStereoRawSource](API_REFERENCE.md#212-createstereorawsource).

```python
cndcam.create_stereo_camera(backend: str = "cns_gmsl") -> StereoCamera
cndcam.create_stereo_camera(model: DeviceModel) -> StereoCamera
cndcam.create_stereo_camera(family: DeviceFamily) -> StereoCamera
```

Creates a stereo pair source. It does not open the device.

- **backend:** a name accepted by `createStereoRawSource`, such as `"cns_gmsl"`.
- **model, family:** a product model or family, as in the C++ overloads.
- **Raises:** `Error` (`NotSupported`) for an unknown name or a backend not in the build. A Jetson build with the
  GMSL capture has `"cns_gmsl"`.

### 3.4 StereoOpenParams

C++: [StereoOpenParams](API_REFERENCE.md#9213-struct-stereoopenparams). How to open a stereo camera. Start from
`StereoCamera.default_open_params_for()`: `StereoOpenParams()` holds fallback ISP values (in a build with the SW ISP)
and does not load the product's profiles. All attributes can be read and written.

| Attribute | Description |
|---|---|
| `model` | `DeviceModel`: `CNS100` or `CNS101` |
| `width`, `height`, `fps` | size of one image and frame rate |
| `left_serial`, `right_serial` | left and right devices, as device numbers such as `"101"` |
| `swap_lr` | swap left and right |
| `preferred_format` | output [PixelFormat](#22-enums), `BGR8` or `GRAY8` |
| `sensor_mode` | driver mode index. `-1` selects by width, height, and fps |
| `module_profile` | SW ISP module profile path. Empty selects the installed one; the released SW ISP takes no other (`open_device()` raises `Error`, `NotSupported`) |
| `white_balance_calibration` | overrides the module's AWB calibration file |
| `usage_profile` | usage profile over the module profile: one installed with the SW ISP, or one in `/var/lib/nexell_swisp/usage`. Empty selects the module's |
| `isp` | `cndcam.swisp.IspConfig`: AE, AWB, color, tone, lens shading, noise reduction, sharpening. Only in a build with the Nexell SW ISP |

### 3.5 StereoFrame

C++: [StereoFrame](API_REFERENCE.md#9221-struct-stereoframe). One synchronized left and right pair, returned by
`StereoCamera.grab_frame()` and taken by `StereoPipeline.process()`. `StereoFrame()` makes an empty one. Read-only attributes:

| Attribute | Description |
|---|---|
| `left`, `right` | numpy images, or `None` when the camera keeps frames on the GPU (`set_host_frames(False)`) |
| `raw_left`, `raw_right` | `uint16` Bayer images before the ISP, or `None` |
| `cuda_left`, `cuda_right` | the images in GPU memory (`CudaImage`), valid until the next `grab_frame()` |
| `timestamp_ns`, `seq` | frame time and frame number |
| `intrinsics` | `StereoIntrinsics` |
| `capture` | [StereoCaptureMeta](#251-class-stereocapturemeta): capture times, `pair_delta_ns`, stage times, sensor gain, auto exposure state |

### 3.6 StereoCamera

C++: [IStereoRawSource](API_REFERENCE.md#231-class-istereorawsource). A source of synchronized left and right
images.

##### default_open_params_for

```python
camera.default_open_params_for(module_profile: str = "", usage_profile: str = "") -> StereoOpenParams
```

C++: `defaultOpenParamsFor()`. What this camera opens with when you have no preference.

- **module_profile:** empty selects the one installed with the SW ISP. The released SW ISP takes no other.
- **usage_profile:** the usage profile over it: one installed with the SW ISP, or one in `/var/lib/nexell_swisp/usage`. Empty selects the module's.

##### open_device

```python
camera.open_device(params: StereoOpenParams) -> None
```

C++: `openDevice(params)`. Opens both eyes.

- **Raises:** `Error`.

##### grab_frame

```python
camera.grab_frame() -> StereoFrame
```

C++: `grabFrame(pair)`. Waits for the next pair.

- **Raises:** `Error`.

##### close, is_open, intrinsics

```python
camera.close() -> None
camera.is_open() -> bool
camera.intrinsics() -> StereoIntrinsics
```

##### set_host_frames

```python
camera.set_host_frames(on: bool) -> None
```

C++: `setHostFrames(on)` of [IStereoHostFrames](API_REFERENCE.md#2425-class-istereohostframes). `True` (the
default): frames arrive as numpy images and as GPU views. `False`: only the GPU views are filled, which saves a
download per eye.

- **Raises:** `Error` (`NotSupported`) when the camera does not have the capability.

`as_stereo_host_frames().set_host_frames(on)` does the same; this method is the short form.

### 3.7 Capabilities

C++: [capabilities.hpp](API_REFERENCE.md#24-capabilitieshpp). A capability is a feature that a camera may or may
not have, such as exposure control. Each capability has a method that returns it, or `None` when the camera does
not have it.

```python
exposure = camera.as_exposure_control()
if exposure is not None:
    exposure.set_auto_exposure(False)
    exposure.set_exposure(100)
    print(exposure.get_exposure())
```

- The method is `as_` followed by the capability's name in `snake_case`, and the class drops the leading `I`:
  `IExposureControl` is `ExposureControl`, obtained with `as_exposure_control()`. `IStereoStreamInfo` is
  `StereoStreamInfoQuery`, because `StereoStreamInfo` is the struct it returns, and `IDeviceInfo` is `DeviceInfoQuery`,
  because `DeviceInfo` is the struct of the [pipeline API](#38-pipeline-api).
- The capabilities of depth_capabilities.hpp can be asked from a `DepthCamera` and from a `StereoCamera`. The ones
  of stereo_capabilities.hpp can be asked from a `StereoCamera` only. A camera without the capability returns `None`.
- A capability belongs to the camera it came from. Python keeps the camera alive for as long as the capability
  is held.
- A getter returns the value. A call that fails raises `Error` with `StatusCode.BackendError`. A camera can have a
  capability and support only some of its calls.
- A setter without a result returns `None`.
- A range is a tuple `(min, max)`.

##### Entry points

| Python | Class | C++ | On |
|---|---|---|---|
| `as_capture_mode_control()` | `CaptureModeControl` | [ICaptureModeControl](API_REFERENCE.md#2414-class-icapturemodecontrol) | both |
| `as_exposure_control()` | `ExposureControl` | [IExposureControl](API_REFERENCE.md#2415-class-iexposurecontrol) | both |
| `as_sensor_exposure_control()` | `SensorExposureControl` | [ISensorExposureControl](API_REFERENCE.md#2417-class-isensorexposurecontrol) | both |
| `as_white_balance_control()` | `WhiteBalanceControl` | [IWhiteBalanceControl](API_REFERENCE.md#2418-class-iwhitebalancecontrol) | both |
| `as_hardware_post_process_control()` | `HardwarePostProcessControl` | [IHardwarePostProcessControl](API_REFERENCE.md#2419-class-ihardwarepostprocesscontrol) | both |
| `as_sparse_mode_control()` | `SparseModeControl` | [ISparseModeControl](API_REFERENCE.md#24113-sparseparam-sparseparaminfo-isparsemodecontrol) | both |
| `as_chip_rectification()` | `ChipRectification` | [IChipRectification](API_REFERENCE.md#24110-class-ichiprectification) | both |
| `as_device_info()` | `DeviceInfoQuery` | [IDeviceInfo](API_REFERENCE.md#24111-class-ideviceinfo) | both |
| `as_depth_device_control()` | `DepthDeviceControl` | [IDepthDeviceControl](API_REFERENCE.md#24112-class-idepthdevicecontrol) | both |
| `as_stereo_sync_control()` | `StereoSyncControl` | [IStereoSyncControl](API_REFERENCE.md#2421-class-istereosynccontrol) | StereoCamera |
| `as_stereo_sensor_control()` | `StereoSensorControl` | [IStereoSensorControl](API_REFERENCE.md#2422-class-istereosensorcontrol) | StereoCamera |
| `as_stereo_isp_control()` | `StereoIspControl` | [IStereoIspControl](API_REFERENCE.md#24210-class-istereoispcontrol) | StereoCamera, in a build with the Nexell SW ISP |
| `as_stereo_sensor_modes()` | `StereoSensorModes` | [IStereoSensorModes](API_REFERENCE.md#2424-class-istereosensormodes) | StereoCamera |
| `as_stereo_host_frames()` | `StereoHostFrames` | [IStereoHostFrames](API_REFERENCE.md#2425-class-istereohostframes) | StereoCamera |
| `as_stereo_raw_planes()` | `StereoRawPlanes` | [IStereoRawPlanes](API_REFERENCE.md#2426-class-istereorawplanes) | StereoCamera |
| `as_memory_report()` | `MemoryReport` | [IMemoryReport](API_REFERENCE.md#2427-class-imemoryreport) | StereoCamera |
| `as_stereo_stream_info()` | `StereoStreamInfoQuery` | [IStereoStreamInfo](API_REFERENCE.md#2429-class-istereostreaminfo) | StereoCamera |

##### Value types

All attributes are read-only.

| Class | Attributes |
|---|---|
| [ControlRange](API_REFERENCE.md#2411-struct-controlrange) | `min`, `max`, `step`, `def_` (`def` is a Python keyword) |
| [CaptureModeInfo](API_REFERENCE.md#2412-struct-capturemodeinfo) | `id`, `description`, `has_colour`, `has_depth`, `colour_is_pair`, `rectified`, `interleaved`, `needs_lookup_table`, `colour_width`, `colour_height`, `depth_width`, `depth_height`, `fps`, `face` (`CaptureModeInfo.Face`: `kDepthCamera`, `kStereoSource`, `kBoth`) |
| [SensorExposure](API_REFERENCE.md#2416-struct-sensorexposure) | `exposure_ms`, `analog_gain`, `digital_gain` |
| `SparseParam` (enum) | `kLrCheckDiff`, `kSadThreshold`, `kSadRatio`, `kTextureLimit`, `kTexturePositiveGain`, `kTextureNegativeGain`, `kSparseThreshold` |
| `SparseParamInfo` | `id`, `name`, `min`, `max`, `def_` |
| [StereoSensorMode](API_REFERENCE.md#2423-struct-stereosensormode) | `index`, `width`, `height`, `fps` (a list), `read_x`, `read_y` |
| [StereoStreamInfo](API_REFERENCE.md#2428-struct-stereostreaminfo) | `width`, `height`, `pixel_format` |

##### CaptureModeControl

| Python | C++ | Returns |
|---|---|---|
| `list_capture_modes()` | `listCaptureModes(out)` | a list of `CaptureModeInfo` |
| `get_capture_mode()` | `getCaptureMode(id)` | the id of the running mode |
| `set_capture_mode(id)` | `setCaptureMode(id)` | nothing. This stops streaming and starts it again in the new mode. A mode the camera refuses leaves the previous one running and raises `Error` |

`camera.capture_mode()` on a `DepthCamera` returns the `CaptureModeInfo` of the running mode, or `None` when the
camera has no selectable modes. It is `get_capture_mode()` and `list_capture_modes()` joined.

##### ExposureControl

| Python | C++ | Returns |
|---|---|---|
| `get_auto_exposure()` | `getAutoExposure(on)` | `bool` |
| `get_exposure()` | `getExposure(value)` | `int` |
| `get_exposure_range()` | `getExposureRange(range)` | `ControlRange` |
| `set_auto_exposure(on)` | `setAutoExposure(on)` | |
| `set_exposure(value)` | `setExposure(value)` | |
| `exposure_tracks_auto()` | `exposureTracksAuto()` | `bool`. `False`: `get_exposure()` returns only the last value that was set, not what the camera's own loop chose |

##### SensorExposureControl

Setting the gains or the exposure is refused while the camera's own exposure loop runs: turn auto exposure off first.
`index` is the sensor number, `0` to `sensor_count() - 1`.

| Python | C++ | Returns |
|---|---|---|
| `sensor_count()` | `sensorCount()` | `int` |
| `read_sensor_exposure(index)` | `readSensorExposure(index, out)` | `SensorExposure` |
| `get_sensor_gain_range(index)` | `getSensorGainRange(index, min, max)` | `(min, max)`, total gain in multiples of x1 |
| `set_sensor_gain(index, gain)` | `setSensorGain(index, gain)` | |
| `get_analog_gain_range(index)` | `getAnalogGainRange(index, min, max)` | `(min, max)` |
| `set_analog_gain(index, gain)` | `setAnalogGain(index, gain)` | |
| `get_digital_gain_range(index)` | `getDigitalGainRange(index, min, max)` | `(min, max)` |
| `set_digital_gain(index, gain)` | `setDigitalGain(index, gain)` | |
| `get_sensor_exposure_range(index)` | `getSensorExposureRange(index, min_ms, max_ms)` | `(min, max)` in milliseconds |
| `set_sensor_exposure(index, ms)` | `setSensorExposure(index, ms)` | |

##### WhiteBalanceControl

| Python | C++ | Returns |
|---|---|---|
| `get_auto_white_balance()` | `getAutoWhiteBalance(on)` | `bool` |
| `get_white_balance()` | `getWhiteBalance(value)` | `int` |
| `get_white_balance_range()` | `getWhiteBalanceRange(range)` | `ControlRange` |
| `set_auto_white_balance(on)` | `setAutoWhiteBalance(on)` | |
| `set_white_balance(value)` | `setWhiteBalance(value)` | |
| `white_balance_tracks_auto()` | `whiteBalanceTracksAuto()` | `bool` |

##### HardwarePostProcessControl

| Python | C++ | Returns |
|---|---|---|
| `get_hardware_post_process()` | `getHardwarePostProcess(on)` | `bool` |
| `set_hardware_post_process(on)` | `setHardwarePostProcess(on)` | |

##### SparseModeControl

| Python | C++ | Returns |
|---|---|---|
| `list_sparse_params()` | `listSparseParams(out)` | a list of `SparseParamInfo`, in `SparseParam` order |
| `get_sparse_mode()` | `getSparseMode(enabled)` | `bool` |
| `set_sparse_mode(enabled)` | `setSparseMode(enabled)` | |
| `get_sparse_param(id)` | `getSparseParam(id, value)` | `int` |
| `set_sparse_param(id, value)` | `setSparseParam(id, value)` | nothing. Raises for a value outside the parameter's range |
| `reset_sparse_defaults()` | `resetSparseDefaults(values)` | a list of the defaults, in `SparseParam` order |

##### ChipRectification

| Python | C++ | Returns |
|---|---|---|
| `chip_rectify_params()` | `chipRectifyParams(out)` | [StereoRectifyParams](#266-class-stereorectifyparams) |
| `set_chip_right_rotation(R2)` | `setChipRightRotation(R2)` | nothing. `R2` is 9 values, row-major, as a list or a numpy array. Any other count raises `Error` (`InvalidParam`) |

##### DeviceInfoQuery, DepthDeviceControl

| Python | C++ | Returns |
|---|---|---|
| `get_firmware_version()` | `getFirmwareVersion(buf, size)` | `str` |
| `get_serial_number()` | `getSerialNumber(buf, size)` | `str` |
| `get_power_line_frequency()` | `getPowerLineFrequency(value)` | `int` |
| `set_power_line_frequency(value)` | `setPowerLineFrequency(value)` | |

##### StereoSyncControl

| Python | C++ | Returns |
|---|---|---|
| `get_hardware_sync_enabled()` | `getHardwareSyncEnabled(on)` | `bool` |
| `get_frame_offset()` | `getFrameOffset(value)` | `int` |
| `set_hardware_sync_enabled(on)` | `setHardwareSyncEnabled(on)` | |
| `set_frame_offset(value)` | `setFrameOffset(value)` | |

##### StereoSensorControl

The two eyes are separate sensors, so exposure and gain are set per eye. While the source's exposure loop runs it
owns both.

| Python | C++ | Returns |
|---|---|---|
| `get_left_exposure()`, `get_right_exposure()` | `getLeftExposure(value)`, `getRightExposure(value)` | `int` |
| `get_left_gain()`, `get_right_gain()` | `getLeftGain(value)`, `getRightGain(value)` | `int` |
| `get_exposure_range()`, `get_gain_range()` | `getExposureRange(range)`, `getGainRange(range)` | `ControlRange` |
| `set_left_exposure(value)`, `set_right_exposure(value)` | `setLeftExposure(value)`, `setRightExposure(value)` | |
| `set_left_gain(value)`, `set_right_gain(value)` | `setLeftGain(value)`, `setRightGain(value)` | |
| `get_auto_exposure()`, `get_auto_white_balance()` | `getAutoExposure(on)`, `getAutoWhiteBalance(on)` | `bool` |
| `set_auto_exposure(on)`, `set_auto_white_balance(on)` | `setAutoExposure(on)`, `setAutoWhiteBalance(on)` | a request, applied between frames. `get_auto_exposure()` reports `False` afterwards when the source declined |

##### StereoIspControl

Only in a build with the Nexell SW ISP.

| Python | C++ | Returns |
|---|---|---|
| `isp_config()` | `ispConfig()` | the `cndcam.swisp.IspConfig` the ISP applied |
| `set_isp_config(config)` | `setIspConfig(config)` | a `cndcam.swisp.IspApplyResult`. The config applies from the next frame boundary. `config_id` is the value that `StereoCaptureMeta.isp_config_id` carries on the frames it applies to, and `adjusted` lists the fields the source could not take as given |

Read the config, change what you need, and hand it back:

```python
isp = camera.as_stereo_isp_control()
config = isp.isp_config()
config.ae.enabled = False
result = isp.set_isp_config(config)
```

##### StereoSensorModes, StereoHostFrames, StereoRawPlanes, MemoryReport, StereoStreamInfoQuery

| Python | C++ | Returns |
|---|---|---|
| `sensor_modes()` | `sensorModes()` | a list of `StereoSensorMode`, empty when the source has no fixed mode table |
| `current_sensor_mode()` | `currentSensorMode()` | `int`, `-1` when none was requested |
| `set_host_frames(on)`, `host_frames()` | `setHostFrames(on)`, `hostFrames()` | `StereoCamera.set_host_frames(on)` is the same setter without asking for the capability |
| `set_want_raw(on)`, `want_raw()` | `setWantRaw(on)`, `wantRaw()` | takes effect on the next grab. Set it from the thread that grabs |
| `memory_usage()` | `memoryUsage()` | a list of [MemoryItem](#642-class-memoryitem) |
| `stream_info()` | `streamInfo(info)` | `StereoStreamInfo`. Raises while no stream is open |

### 3.8 Pipeline API

C++: [pipeline.hpp](API_REFERENCE.md#210-pipelinehpp), [context.hpp](API_REFERENCE.md#211-contexthpp),
[device.hpp](API_REFERENCE.md#212-devicehpp), [frame.hpp](API_REFERENCE.md#213-framehpp),
[stream_profile.hpp](API_REFERENCE.md#214-stream_profilehpp). The API to list the connected cameras, stream them
as frame sets, react to plug and unplug, and keep streaming across an unplug. It is the other way to use a CND camera
beside [DepthCamera](#32-depthcamera). In this SDK version `Context.query_devices()` lists the CNS eyes too, but
`create_device()` cannot open them; use [StereoCamera](#36-stereocamera) for CNS.

```python
ctx = cndcam.Context()
for info in ctx.query_devices():
    print(info.name, info.serial_number, info.connection_type)

config = cndcam.Config()
config.enable_stream(cndcam.StreamType.Color, 1280, 720, cndcam.StreamFormat.BGR8, 30)
config.enable_stream(cndcam.StreamType.Depth, 1280, 720, cndcam.StreamFormat.Z16, 30)
with cndcam.Pipeline(ctx) as pipe:          # leaving the block calls stop()
    pipe.start(config)
    frames = pipe.wait_for_frames()
    color = frames.get_color_frame().data()     # numpy (720, 1280, 3) uint8
    depth = frames.get_depth_frame()
    print(depth.get_distance(640, 360))         # meters
```

Rules that apply to this API:

- A call returns its value, and raises `Error` when it fails.
- `Pipeline.poll_for_frames()` returns the `FrameSet`, or `None` when no new one has arrived.
- Callbacks (`Sensor.start`, `Sensor.set_error_callback`, `Pipeline.set_reconnect_callback`,
  `Context.set_devices_changed_callback`) run on an SDK thread. An exception raised in a callback is printed as
  "Exception ignored" and does not stop the stream. Passing `None` removes a callback. A status that a callback
  receives is a [Status](#213-class-status).
- `StreamFrame.data()` returns the image as a numpy array (a copy).
- The first frames after a start are known to come late. The first `wait_for_frames()` after `start()` waits up to
  10 s however short `timeout_ms` is, and a sensor's first frame took 4 to 5 s on a CND100.
- Option values can be read after the sensor is opened. Before that, `get_option()` raises `NotSupported`.

##### Context

| Python | C++ | Returns |
|---|---|---|
| `Context()` | `Context()` | |
| `query_devices()` | `queryDevices()` | a list of `DeviceInfo` (USB and GMSL) |
| `create_device(info)` | `createDevice(info)` | `Device` |
| `get_device(index=0)` | `getDevice(index)` | `Device` |
| `get_device_by_serial(serial)` | `getDeviceBySerial(serial)` | `Device`. `serial` can also be the `physical_port` |
| `set_devices_changed_callback(callback)` | `setDevicesChangedCallback(callback)` | `callback(event: DeviceEvent)` |

`DeviceInfo` has the attributes `name`, `serial_number`, `firmware_version`, `connection_type`, `vid`, `pid`, and
`physical_port`. `DeviceEvent` has `type` (`DeviceEvent.Type.Connected` or `Disconnected`) and `device_info`.

##### Device and Sensor

| Python | C++ | Returns |
|---|---|---|
| `Device.get_info()` | `getInfo()` | `DeviceInfo` |
| `Device.get_sensors()` | `getSensors()` | a list of `Sensor` |
| `Device.get_sensor(type)` | `getSensor(type)` | the `Sensor` of that [SensorType](#enums-of-the-pipeline-api), or `None` |
| `Device.hardware_reset()` | `hardwareReset()` | |
| `Sensor.get_type()`, `get_name()` | `getType()`, `getName()` | `SensorType`, `str` |
| `Sensor.get_stream_profiles()` | `getStreamProfiles()` | a list of `StreamProfile` |
| `Sensor.open(profile)` | `open(profile)` | |
| `Sensor.start(callback)` | `start(callback)` | `callback(frame: StreamFrame)` for each frame |
| `Sensor.set_error_callback(callback)` | `setErrorCallback(callback)` | `callback(status: Status)` on a streaming failure |
| `Sensor.get_last_status()` | `getLastStatus()` | `Status`: the latest failure, or Ok once frames flow again |
| `Sensor.stop()`, `close()` | `stop()`, `close()` | |
| `Sensor.is_open()`, `is_streaming()` | `isOpen()`, `isStreaming()` | `bool` |
| `Sensor.supports_option(option)` | `supportsOption(option)` | `bool` |
| `Sensor.get_option(option)` | `getOption(option)` | `float` |
| `Sensor.set_option(option, value)` | `setOption(option, value)` | |
| `Sensor.get_option_range(option)` | `getOptionRange(option)` | `OptionRange` (`min`, `max`, `step`, `def_`) |

`cndcam.create_device_from_camera(info, camera)` is C++ `createDeviceFromCamera()`: it wraps a camera made with
`create_depth_camera()` in a `Device` with a Color and a Depth sensor.

##### Config, Pipeline, PipelineProfile

| Python | C++ | Returns |
|---|---|---|
| `Config.enable_stream(type, width=0, height=0, format=StreamFormat.Any, fps=0)` | `enableStream(...)` | |
| `Config.enable_all_streams()`, `disable_stream(type)` | `enableAllStreams()`, `disableStream(type)` | |
| `Config.enable_device(serial_number)` | `enableDevice(serial_number)` | |
| `Config.enable_auto_reconnect(on=True, retry_interval_ms=1000)` | `enableAutoReconnect(...)` | |
| `Config.requested_profiles()`, `requested_serial()`, `is_all_streams_requested()`, `auto_reconnect()`, `retry_interval_ms()` | the same names | |
| `Pipeline()`, `Pipeline(ctx)` | `Pipeline()`, `Pipeline(ctx)` | |
| `Pipeline.start(config=Config())`, `stop()` | `start(config)`, `stop()` | |
| `Pipeline.is_streaming()` | `isStreaming()` | `bool` |
| `Pipeline.wait_for_frames(timeout_ms=5000)` | `waitForFrames(timeout_ms)` | `FrameSet`. Raises `Error` (`Timeout`) |
| `Pipeline.poll_for_frames()` | `pollForFrames(&frames)` | `FrameSet`, or `None` |
| `Pipeline.set_reconnect_callback(callback)` | `setReconnectCallback(callback)` | `callback(status: Status)`: `Disconnected` when the camera is lost, Ok once streaming resumes. It must not call `stop()` or `start()` |
| `Pipeline.get_active_profile()` | `getActiveProfile()` | `PipelineProfile` |
| `Pipeline.get_device()` | `getDevice()` | `Device` |
| `PipelineProfile.get_device()`, `get_streams()` | `getDevice()`, `getStreams()` | `Device`, a list of `StreamProfile` |

##### Frames

| Python | C++ | Returns |
|---|---|---|
| `StreamFrame.is_valid()`, `bool(frame)` | `isValid()`, `operator bool` | `bool` |
| `StreamFrame.type()`, `format()` | `type()`, `format()` | `StreamType`, `StreamFormat` |
| `StreamFrame.width()`, `height()`, `stride_bytes()`, `size_bytes()` | the same names | `int` |
| `StreamFrame.data()` | `data()`, `buffer()` | numpy array (a copy), or `None` for an empty frame |
| `StreamFrame.frame_number()`, `timestamp_us()`, `profile()` | the same names | `int`, `int`, `StreamProfile` |
| `DepthFrame.get_distance(x, y)` | `getDistance(x, y)` | meters; `0` outside the image or for a non-Z16 frame |
| `VideoFrame.bytes_per_pixel()` | `bytesPerPixel()` | `int` |
| `FrameSet.get_frame(type)` | `getFrame(type)` | `StreamFrame`; an empty one when absent |
| `FrameSet.get_depth_frame()`, `get_color_frame()` | the same names | `DepthFrame`, `VideoFrame` |
| `FrameSet.has_depth()`, `has_color()`, `empty()`, `size()`, `frames()`, `add_frame(frame)` | the same names | |

`DepthFrame(frame)` and `VideoFrame(frame)` make the typed frame from a `StreamFrame`.

##### Enums of the pipeline API

| Enum | Values |
|---|---|
| `StreamType` | `Any`, `Color`, `Depth`, `Left`, `Right`, `Infrared` |
| `StreamFormat` | `Any`, `Z16`, `RGB8`, `BGR8`, `YUYV`, `GRAY8`, `DISP32F` |
| `SensorType` | `Any`, `Color`, `Depth`, `RawStereo` |
| `Option` | `Exposure`, `Gain`, `AutoExposure`, `WhiteBalance`, `AutoWhiteBalance`, `LaserPower`, `DepthUnits`, `VisualPreset`, `EmitterEnabled` |

`StreamProfile` has the attributes `type`, `format`, `width`, `height`, `fps`, and `index`, all writable, and
`matches(other)`. A field of `other` that is `0` or `Any` matches anything.

### 3.9 AlignDecorator

C++: [align_decorator.hpp](API_REFERENCE.md#29-decoratorsalign_decoratorhpp). A `DepthCamera` whose depth is
reprojected into the color camera's frame. It is a `DepthCamera`: open it and grab from it as usual, and its
capabilities are the inner camera's.

```python
params = cndcam.AlignParams()
params.color_intrinsics = color_intrinsics   # cndcam.Intrinsics of the color camera
params.R = [1, 0, 0, 0, 1, 0, 0, 0, 1]       # depth-to-color rotation, row-major
params.t = [0.025, 0.0, 0.0]                 # depth-to-color translation, meters
camera = cndcam.AlignDecorator(cndcam.create_depth_camera("cnd100"), params)
```

Without `params`, or with a `color_intrinsics.width` of 0 or less, frames pass through unchanged.

### 3.10 Library Version

C++: [version.hpp](API_REFERENCE.md#215-versionhpp). The version of the library that was loaded.

| Python | C++ | Example |
|---|---|---|
| `cndcam.library_version()` | `libraryVersion()` | `"0.9.2+18.gff604cd"` |
| `cndcam.library_release_version()` | `libraryReleaseVersion()` | `"0.9.2"` |
| `cndcam.library_commit()`, `library_commit_date()` | `libraryCommit()`, `libraryCommitDate()` | `"ff604cd"`, `"2026-12-02"` |
| `cndcam.library_build_type()` | `libraryBuildType()` | `"Release"` |

## 4. Calibration Store

Reads the calibration stored in a CNS module. Corresponds to cndcam_calibstore. Only reading is in Python. The
class is in the module on Linux and Jetson builds that have cndcam_calibstore.

##### enum CameraSide

C++: [CameraSide](API_REFERENCE.md#321-enum-class-cameraside). Values: `Left`, `Right`.

##### class GmslEepromStore

C++: [GmslEepromStore](API_REFERENCE.md#318-class-gmsleepromstore). The calibration EEPROM of a CNS (GMSL)
module. `GmslEepromStore()` makes a closed store.

```python
store.open_store(side: CameraSide = CameraSide.Left, path: str = "") -> None
store.load_document() -> tuple[str, StereoCalibration]
store.location() -> str
```

- `open_store`: C++ `openStore(side, path)`. Opens the part. A module has one calibration EEPROM, opened with `Left`. `path` names
  a file that stands in for the part. Raises `Error`.
- `load_document`: C++ `loadDocument(text, calibration)`. Returns the stored document as `(text, calibration)`.
  Raises `Error`.
- `location`: where the part was opened, for messages.

## 5. Rectification

Calibration files and stereo rectification. Corresponds to cndcam_rectify. These classes are in the module on Linux
and Jetson builds that have cndcam_rectify.

### 5.1 Calibration Files

##### class CalibrationModeQuery

C++: [CalibrationModeQuery](API_REFERENCE.md#416-struct-calibrationmodequery). Which calibration mode to select.
`CalibrationModeQuery()` matches anything. Attributes: `sensor_mode`, `read_x`, `read_y`, `read_w`, `read_h`,
`out_w`, `out_h`. A field left at `0` (or `-1` for `sensor_mode`) matches any value.

##### load_stereo_calibration_yaml

```python
cndcam.load_stereo_calibration_yaml(path: str) -> StereoCalibration
```

C++: [loadStereoCalibrationYaml](API_REFERENCE.md#411-loadstereocalibrationyaml). Reads a calibration YAML file.

- **Raises:** `Error` (`IoError` when the file cannot be read, `CalibError` when it is not a calibration).

##### parse_stereo_calibration_yaml

```python
cndcam.parse_stereo_calibration_yaml(text: str) -> StereoCalibration
```

C++: [parseStereoCalibrationYaml](API_REFERENCE.md#412-parsestereocalibrationyaml). The same for a document already
in memory, such as the text from [GmslEepromStore.load_document](#4-calibration-store).

- **Raises:** `Error` (`CalibError`).

##### select_stereo_rectify_params

```python
cndcam.select_stereo_rectify_params(calibration: StereoCalibration, query: CalibrationModeQuery) -> StereoRectifyParams
```

C++: [selectStereoRectifyParams](API_REFERENCE.md#4110-selectstereorectifyparams). The rectification parameters of
the one mode that matches `query`. There is no nearest match.

- **Raises:** `Error` (`CalibError`) when no mode, or more than one, matches. The message lists the modes the
  calibration has.

##### describe_calibration_modes

```python
cndcam.describe_calibration_modes(calibration: StereoCalibration) -> str
```

C++: [describeCalibrationModes](API_REFERENCE.md#4112-describecalibrationmodes). The modes of a calibration, as
text for messages.

### 5.2 Rectifier

##### enum RectifyDevice

C++: [RectifyDevice](API_REFERENCE.md#422-enum-class-rectifydevice). Values: `Auto` (the GPU when the build and the
machine have one) and `Cpu` (the reference path).

##### class Rectifier

C++: [Rectifier](API_REFERENCE.md#423-class-rectifier). Stereo rectification of a left and right pair.

```python
cndcam.Rectifier(params: StereoRectifyParams, device: RectifyDevice = RectifyDevice.Auto)
```

| Call | C++ | Description |
|---|---|---|
| `ready() -> bool` | `ready()` | false when the parameters cannot be used |
| `rectify(left, right) -> None` | `rectify()` | rectifies a BGR numpy pair on the host. Read the result with `left_rect()` and `right_rect()` |
| `rectify_cuda(left, right) -> None` | `rectifyCuda()` | rectifies on the GPU. `left` and `right` are a pair of `CudaImage` or a pair of numpy images, which are uploaded first. Read the result with `left_rect_cuda()` and `right_rect_cuda()` |
| `has_cuda_output() -> bool` | `hasCudaOutput()` | whether the last result is on the GPU |
| `left_rect_cuda()`, `right_rect_cuda()` -> `CudaImage` | `leftRectCuda()`, `rightRectCuda()` | the device result, valid until the next `rectify` call |
| `left_rect()`, `right_rect()` -> numpy array | `leftRect()`, `rightRect()` | the host result as a copy |
| `left_rectified_intrinsics()`, `right_rectified_intrinsics()` -> `CameraIntrinsics` | `leftRectifiedIntrinsics()`, `rightRectifiedIntrinsics()` | the rectified camera models |
| `baseline() -> float` | `baseline()` | the baseline (m) |
| `memory_usage() -> list[MemoryItem]` | `memoryUsage()` | the maps and output slots this rectifier holds. Call it after the first frame |

The size of a pair must match the input size of the calibration mode. The three `rectify` calls raise `Error`
when they fail (see [1.3](#13-errors)). `cudaOutputLease()` and `Undistorter` are not in Python.

## 6. Depth Computation

Depth from a rectified left and right pair. Corresponds to cndcam_calcdepth. These classes are in the module on Linux
and Jetson builds that have cndcam_calcdepth.

### 6.1 StereoParams

C++: [StereoParams](API_REFERENCE.md#541-struct-stereoparams). The settings of a depth engine, given to
`CalcDepth.open_engine()`. All attributes have the C++ names and meanings, and can be read and written.
`StereoParams()` holds the C++ defaults. The NSDNet fields (`model_*`) apply to the `"nsdnet"` backend and the SGBM
fields to `"sgbm"`; a backend ignores the other's.

| Group | Attributes |
|---|---|
| Input | `width`, `height`, `fps`, `left_intrinsics`, `right_intrinsics` (`Intrinsics`), `baseline_m` |
| SGBM matcher | `min_disparity`, `num_disparities`, `block_size`, `sgbm_mode`, `downscale`, `uniqueness_ratio`, `speckle_window_size`, `speckle_range`, `disp12_max_diff`, `pre_filter_cap` |
| SGBM on CUDA | `sgbm_cuda_p1`, `sgbm_cuda_p2` (used when [sgbm_cuda_available()](#62-create_calc_depth) is true) |
| Disparity filters | `disp_filter`, `wls_lambda`, `wls_sigma`, `conf_threshold`, `crop` |
| Output | `stage_timing`, `output_width`, `output_height` |
| NSDNet | `model_path`, `model_input_bin`, `model_disparity_output`, `model_cuda_disparity_output`, `model_input_rgb`, `model_letterbox`, `model_mean_std_en`, `model_mean`, `model_std` |

`model_mean` and `model_std` take and return three numbers, one per channel in the model's channel order.

### 6.2 create_calc_depth

C++: [createCalcDepth](API_REFERENCE.md#521-createcalcdepth).

```python
cndcam.create_calc_depth(backend: str = "sgbm") -> CalcDepth
```

- **backend:** `"sgbm"` (CPU, OpenCV) or `"nsdnet"` (GPU, TensorRT; a Jetson build with CUDA).
- **Raises:** `Error` (`NotSupported`) for an unknown name or an engine not in the build.

```python
cndcam.sgbm_cuda_available() -> bool
```

C++: `sgbmCudaAvailable()`. Whether `"sgbm"` computes on CUDA in this build (a CUDA build with a CUDA device). For
information: the engine chooses by itself, and `frame.depth_compute` tells where each frame was computed.

### 6.3 CalcDepth

C++: [ICalcDepth](API_REFERENCE.md#531-class-icalcdepth). A depth engine.

| Call | C++ | Description |
|---|---|---|
| `open_engine(params) -> None` | `openEngine()` | loads the engine and its model. Raises `Error` |
| `close() -> None` | `close()` | releases the engine |
| `is_open() -> bool` | `isOpen()` | whether the engine is prepared |
| `calc_frame(left, right) -> Frame` | `calcFrame()` | depth of a rectified pair given as BGR numpy images `(h, w, 3)`. Raises `Error` |
| `calc_cuda_frame(left, right) -> Frame` | `calcCudaFrame()` | depth of a rectified pair already on the GPU (`Rectifier.left_rect_cuda()`, `right_rect_cuda()`). The depth in the result is on the GPU too: use `frame.cuda_depth` or `StereoPipeline.copy_depth_to_host`. Raises `Error` |
| `supports_cuda_input() -> bool` | `supportsCudaInput()` | whether the engine takes GPU images |
| `device_output_for_host_input() -> bool` | `deviceOutputForHostInput()` | whether `StereoPipeline` moves a host input pair to the GPU for this engine, so the result is on the GPU only |
| `intrinsics() -> Intrinsics` | `intrinsics()` | the camera model of the result, with the size after `output_width` and `output_height` |
| `set_filter_params(params) -> None` | `setFilterParams()` | changes the disparity filters while running, without reopening |
| `preferred_input_format() -> PixelFormat` | `preferredInputFormat()` | the format the engine uses. A hint: every engine accepts BGR8 |
| `memory_usage() -> list[MemoryItem]` | `memoryUsage()` | what the engine has allocated, host and device |

`calc_cuda_frame()` leaves GPU work in flight. Call [cuda_synchronize()](#65-cuda_synchronize) before timing it or
before the camera reuses its buffers. `ICudaInputLease` is not in Python.

### 6.4 StereoPipeline

C++: [StereoPipeline](API_REFERENCE.md#512-class-stereopipeline). Stereo capture, rectification, and software
depth in one object. Its output is the same [Frame](#25-frame) as a hardware depth camera's.

```python
camera = cndcam.create_stereo_camera("cns_gmsl")
camera.open_device(camera.default_open_params_for())

pipeline = cndcam.StereoPipeline()
pipeline.open_with_status(rectify_params, depth_params, "nsdnet")
pipeline.set_source(camera)
while True:
    frame = pipeline.grab_with_status()      # frame.color, frame.depth, ...
```

| Call | C++ | Description |
|---|---|---|
| `StereoPipeline()` | `StereoPipeline()` | makes a closed pipeline |
| `open_with_status(rectify_params, depth_params, depth_backend="sgbm") -> None` | `openWithStatus()` | opens the rectifier and the depth engine. `depth_params` is a [StereoParams](#61-stereoparams). Raises `Error` |
| `close() -> None`, `is_open() -> bool` | `close()`, `isOpen()` | |
| `set_source(camera) -> None`, `source() -> StereoCamera \| None` | `setSource()`, `source()` | the [StereoCamera](#36-stereocamera) that `grab_with_status()` reads |
| `set_reference_view(view)`, `reference_view()` | `setReferenceView()`, `referenceView()` | `StereoPipeline.ReferenceView.Left` or `.Right` |
| `set_skip_rectification(enabled)` | `setSkipRectification()` | feed the source's pixels straight to the depth engine |
| `set_rectify_correction(correction) -> None` | `setRectifyCorrection()` | re-aligns the right eye's rectification while streaming, relative to the parameters given at open. Live only: nothing is written. Raises `Error` |
| `rectify_correction() -> RectifyCorrection` | `rectifyCorrection()` | |
| `rectify_params() -> StereoRectifyParams` | `rectifyParams()` | the parameters as opened, before any runtime correction |
| `grab_with_status() -> Frame` | `grabWithStatus()` | reads the source's next pair, rectifies it, and computes its depth. Raises `Error`: the source's own code (`Timeout`, `Disconnected`, ...), or `InvalidParam` when no source is set |
| `process(stereo) -> Frame` | `process(stereo, out)` | rectifies and computes the depth of a [StereoFrame](#35-stereoframe). Raises `Error` |
| `process(left, right) -> Frame` | `process(left, right, out)` | the same for a BGR numpy pair |
| `rectify_stage(stereo) -> RectifiedFrame`, `rectify_stage(left, right) -> RectifiedFrame` | `rectifyStage()` | the first half of `process()`. Raises `Error` |
| `depth_stage(rectified) -> Frame` | `depthStage()` | the second half. Give it the frame from the `rectify_stage()` call before it, not an older one. Raises `Error` |
| `prefers_cuda_input(width, height) -> bool` | `prefersCudaInput()` | whether a pair of this size would be consumed on the device |
| `preferred_input_format() -> PixelFormat` | `preferredInputFormat()` | |
| `intrinsics() -> Intrinsics`, `baseline() -> float` | `intrinsics()`, `baseline()` | |
| `set_filter_params(params) -> None` | `setFilterParams()` | changes the disparity filters while running |
| `memory_usage() -> list[MemoryItem]` | `memoryUsage()` | the rectifier's buffers, then the depth engine's. Call it after the first frame |
| `StereoPipeline.copy_depth_to_host(frame)`, `StereoPipeline.copy_color_to_host(frame)` | `copyDepthToHost()`, `copyColorToHost()` | static. See below |

`StereoPipeline` works with `with`; leaving the block calls `close()`.

`depth_backend` takes the engine's name, as [create_calc_depth](#62-create_calc_depth) does.

`process()`, `rectify_stage()`, and `depth_stage()` raise `Error` with `InvalidParam` when the pipeline is not
open, an input is empty, or the pair's size differs from the calibration mode's, and with `BackendError` when the
rectifier or the depth engine fails.

The two static helpers copy a GPU result to host memory:

```python
cndcam.StereoPipeline.copy_depth_to_host(frame: Frame) -> numpy.ndarray
cndcam.StereoPipeline.copy_color_to_host(frame: Frame) -> numpy.ndarray
```

- `copy_depth_to_host`: the frame's `Z16` depth, from the host image or the GPU, as a `uint16` array `(h, w)`.
- `copy_color_to_host`: the frame's color image (`cuda_color` or `color`) as a `uint8` array `(h, w, 3)`.
- **Raises:** `Error` (`InvalidParam`) when the frame has no such image.

To show a rectified GPU image, put it in a frame first:

```python
frame = cndcam.Frame()
frame.cuda_color = rectifier.left_rect_cuda()
image = cndcam.StereoPipeline.copy_color_to_host(frame)
```

#### 6.4.1 class RectifiedFrame

C++: [RectifiedFrame](API_REFERENCE.md#511-struct-rectifiedframe). One rectified pair, from `rectify_stage()` to
`depth_stage()`. `RectifiedFrame()` makes an empty one.

| Attribute | Description |
|---|---|
| `empty()` | true when there is no pair |
| `cuda` | which path `rectify_stage()` took. On the device path the host images are `None` |
| `left`, `right` | the rectified images as numpy arrays (copies), or `None` |
| `cuda_left`, `cuda_right` | the rectified images in GPU memory (`CudaImage`) |
| `flipped` | the reference view is the right eye |
| `started_ns`, `rectified_ns` | when `rectify_stage()` entered and finished |

#### 6.4.2 class MemoryItem

C++: [MemoryItem](API_REFERENCE.md#9222-struct-memoryitem). One entry of a memory report. Read-only attributes:
`name`, `bytes` (all `count` buffers together), `count`, `host` (true for host memory).

### 6.5 cuda_synchronize

```python
cndcam.cuda_synchronize() -> None
```

Waits for all GPU work to finish.

- **Raises:** `Error` (`NotSupported` when the module is built without CUDA, `BackendError` when CUDA reports an
  error).

## 7. cndcam.swisp

The Nexell SW ISP: the settings, and the session that turns raw frames into pictures. Both come from the Nexell SW
ISP library, so they exist only in a build that has it (a Jetson); elsewhere `cndcam.swisp` is an empty module.
C++: `nexell::swisp`, and [isp_config.hpp](API_REFERENCE.md#97-isp_confighpp) of the SDK for the settings.

### 7.1 ISP Settings

The attributes have the C++ names and meanings, and can be read and written. Each class has a default
constructor.

| Class | Attributes |
|---|---|
| `AeMetering` (enum) | `Average`, `Center` |
| `CcmMode` (enum) | `Off`, `Sensor` |
| `ToneCurve` (enum) | `Gamma`, `Srgb` |
| `LumaNrMethod` (enum) | `Bilateral`, `Nlm` |
| `SharpenProfile` (enum) | `Off`, `Natural`, `Crisp` |
| `AeRoi` | `x`, `y`, `w`, `h` |
| `AeConfig` | `enabled`, `flicker_hz`, `exposure_max_us`, `exposure_min_us`, `gain_max`, `target`, `ev_stops`, `metering`, `roi`, `speed` |
| `AwbConfig` | `enabled` |
| `CcmConfig` | `mode` |
| `ToneConfig` | `curve`, `gamma`, `contrast`, `lift`, `toe_sigmas` |
| `ShadingConfig` | `strength`, `gain_limit`, `high_gain_limit`, `high_gain_from_x` |
| `NrConfig` | `enabled`, `strength` |
| `LumaNrConfig` | `enabled`, `strength`, `method`, `radius` |
| `ChromaNrConfig` | `enabled`, `strength`, `radius`, `coarse_radius` |
| `SharpenConfig` | `profile`, `strength`, `gain_floor` |
| `IspConfig` | `ae`, `awb`, `ccm`, `tone`, `shading`, `chroma_nr`, `luma_nr`, `sharpen`, `want_raw` |

Start from `StereoCamera.default_open_params_for().isp` or `IspSession.default_config()`, change what you mean to,
and give the whole config back.

##### ISP config files

C++: [isp_config_io.hpp](API_REFERENCE.md#216-isp_config_iohpp). Only in a build with the SW ISP library, which has
the functions.

| Python | C++ | Returns |
|---|---|---|
| `cndcam.read_isp_config(path)` | `readIspConfig(path, config, error)` | `IspConfig`. Raises `Error` (`IoError`) with the reason |
| `cndcam.write_isp_config(path, config)` | `writeIspConfig(path, config, error)` | nothing. Raises `Error` (`IoError`) with the reason |

### 7.2 IspSession

Only on a Jetson (`hasattr(cndcam.swisp, "IspSession")`).

##### Types

| Class | Attributes |
|---|---|
| `PixelFormat` (enum) | `Bgr8`, `Gray8` |
| `BayerPattern` (enum) | `Rggb`, `Grbg`, `Gbrg`, `Bggr`. The color of the top-left pixel (the V4L2 fourcc convention) |
| `Eyes` (enum) | `Mono`, `Stereo` |
| `ProfileParams` | `module_profile`, `usage_profile`, `awb_calibration`, `overrides`. Empty paths take the installed files |
| `SensorState` | `exposure_us`, `gain` (driver units, `100` is x1), `red_balance`, `blue_balance` (`256` is x1): what the sensor was doing when a frame was shot |
| `RawParams` | `eyes`, `width`, `height`, `pattern`, `bits`, `output`, `sensor_mode`, `shading_corner_field`, `profile`, `isp`: how to open a session on raw frames |
| `Frame` | read-only `image` (a pair of `CudaImage`, valid until the next `process()`), `host_image` (a pair of numpy images, or `(None, None)` unless `set_host_output(True)`), `sensor`, `sequence`, `timestamp_ns`, `config_id` |
| `IspApplyResult` | read-only `accepted`, `config_id`, `adjusted` (a list of `(field, reason)` for each value the ISP did not take as given) |

##### class IspSession

```python
cndcam.swisp.IspSession.open_raw(params: RawParams) -> IspSession
```

Opens a session on raw frames you bring yourself. Static. C++: `IspSession::openRaw()`. Raises `Error`.

| Call | Description |
|---|---|
| `IspSession.default_config(profile: ProfileParams = ProfileParams()) -> IspConfig` | static. The module's settings: the defaults with the profile layered over them. Raises `Error` |
| `IspSession.installed_module_profile() -> str` | static. The path of the installed module profile |
| `process(left, right, sensor_left=None, sensor_right=None, timestamp_ns=0) -> Frame` | runs one pair of `uint16` Bayer mosaics, `(height, width)` each, through the ISP, with the sensor state each was shot at. Raises `Error` |
| `width()`, `height()`, `eyes()`, `output()`, `sensor_mode()`, `config()` | the session's settings |
| `set_config(config) -> IspApplyResult` | applies a new config from the next frame boundary |
| `set_host_output(on: bool)`, `host_output() -> bool` | also copy each picture to host memory (`Frame.host_image`) |
| `is_open() -> bool`, `close()` | |

##### Functions

`cndcam.swisp.library_version() -> str` and `library_commit() -> str` return the version and the commit of the
SW ISP library.
