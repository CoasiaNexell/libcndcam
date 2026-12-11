# CNDCAM SDK API Reference

This document lists the public API of the CNDCAM SDK by module: the headers, types, functions, and the rules
for using them. To build and install the SDK, see the [Quick Guide](QUICK_GUIDE.md).

## Contents

- [1. Overview](#1-overview)
  - [1.1 Module Connections](#11-module-connections)
  - [1.2 Headers and Namespaces](#12-headers-and-namespaces)
  - [1.3 Conventions](#13-conventions)
- [2. cndcam_depthcam](#2-cndcam_depthcam)
  - [2.1 factory.hpp](#21-factoryhpp)
  - [2.2 idepth_camera.hpp](#22-idepth_camerahpp)
  - [2.3 istereo_raw_source.hpp](#23-istereo_raw_sourcehpp)
  - [2.4 capabilities.hpp](#24-capabilitieshpp)
    - [2.4.1 depth_capabilities.hpp](#241-depth_capabilitieshpp)
    - [2.4.2 stereo_capabilities.hpp](#242-stereo_capabilitieshpp)
  - [2.5 usb_device_probe.hpp](#25-usb_device_probehpp)
  - [2.6 v4l2_device_probe.hpp](#26-v4l2_device_probehpp)
  - [2.7 gmsl_device_probe.hpp](#27-gmsl_device_probehpp)
  - [2.8 device_calibration.hpp](#28-device_calibrationhpp)
  - [2.9 decorators/align_decorator.hpp](#29-decoratorsalign_decoratorhpp)
  - [2.10 pipeline.hpp](#210-pipelinehpp)
  - [2.11 context.hpp](#211-contexthpp)
  - [2.12 device.hpp](#212-devicehpp)
  - [2.13 frame.hpp](#213-framehpp)
  - [2.14 stream_profile.hpp](#214-stream_profilehpp)
  - [2.15 version.hpp](#215-versionhpp)
  - [2.16 isp_config_io.hpp](#216-isp_config_iohpp)
- [3. cndcam_calibstore](#3-cndcam_calibstore)
  - [3.1 calib_store.hpp](#31-calib_storehpp)
  - [3.2 calib_eeprom.hpp](#32-calib_eepromhpp)
  - [3.3 calib_status.hpp](#33-calib_statushpp)
- [4. cndcam_rectify](#4-cndcam_rectify)
  - [4.1 rectify_params.hpp](#41-rectify_paramshpp)
  - [4.2 rectify.hpp](#42-rectifyhpp)
  - [4.3 rectify_correction.hpp](#43-rectify_correctionhpp)
  - [4.4 recalibration_session.hpp](#44-recalibration_sessionhpp)
  - [4.5 live_rectification.hpp](#45-live_rectificationhpp)
- [5. cndcam_calcdepth](#5-cndcam_calcdepth)
  - [5.1 stereo_pipeline.hpp](#51-stereo_pipelinehpp)
  - [5.2 calc_depth_factory.hpp](#52-calc_depth_factoryhpp)
  - [5.3 icalc_depth.hpp](#53-icalc_depthhpp)
  - [5.4 stereo_params.hpp](#54-stereo_paramshpp)
- [6. cndcam_depthfilter](#6-cndcam_depthfilter)
  - [6.1 disparity_filter.hpp](#61-disparity_filterhpp)
  - [6.2 disparity_filter_cuda.hpp](#62-disparity_filter_cudahpp)
- [7. cndcam_imageviewer](#7-cndcam_imageviewer)
  - [7.1 image_viewer.hpp](#71-image_viewerhpp)
  - [7.2 image_viewer_depthcam_controls.hpp](#72-image_viewer_depthcam_controlshpp)
- [8. cndcam_depthcam_c](#8-cndcam_depthcam_c)
  - [8.1 cndcam_c.h](#81-cndcam_ch)
- [9. cndcam_core](#9-cndcam_core)
  - [9.1 image_buffer.hpp](#91-image_bufferhpp)
  - [9.2 types.hpp](#92-typeshpp)
  - [9.3 stereo_calibration.hpp](#93-stereo_calibrationhpp)
  - [9.4 depth_metrics.hpp](#94-depth_metricshpp)
  - [9.5 Depth Values and Coordinates](#95-depth-values-and-coordinates)
  - [9.6 Memory Ownership](#96-memory-ownership)
  - [9.7 isp_config.hpp](#97-isp_confighpp)
  - [9.8 status.hpp](#98-statushpp)
  - [9.9 logging.hpp](#99-logginghpp)
- [10. Errors and Threads](#10-errors-and-threads)
  - [10.1 Return Values](#101-return-values)
  - [10.2 Threads](#102-threads)
  - [10.3 Platforms](#103-platforms)

## 1. Overview

How the SDK modules connect, where their headers are, and the conventions of this document.

### 1.1 Module Connections

How the application, the SDK modules, the platform, and the hardware connect at run time.

<p align="center">
  <img src="images/api_reference/cc_view.png" alt="Module connections" width="1150">
</p>

Each arrow points from the caller to the module it calls.

<table>
  <tr><th>Layer</th><th>Module</th><th>Role</th></tr>
  <tr><td rowspan="2">Application</td><td>Application</td><td>A program that uses the SDK, such as cndcam-viewer. Opens and controls devices, loads calibration, runs depth processing, and shows results</td></tr>
  <tr><td>C Application</td><td>A C program that uses the camera through cndcam_depthcam_c</td></tr>
  <tr><td rowspan="7">SDK</td><td>cndcam_depthcam_c</td><td>C API wrapper of cndcam_depthcam</td></tr>
  <tr><td>cndcam_depthcam</td><td>Opens devices, selects modes, controls exposure and white balance, and grabs frames. Uses V4L2 and UVC</td></tr>
  <tr><td>cndcam_calibstore</td><td>Reads and writes the calibration stored on the module. Uses cndcam_depthcam for the CND flash, sysfs nvmem for the CNS EEPROM, and cndcam_rectify to parse the calibration. Linux only</td></tr>
  <tr><td>cndcam_rectify</td><td>Lens distortion correction and stereo rectification</td></tr>
  <tr><td>cndcam_calcdepth</td><td>Depth from a stereo pair (SGBM, NSDNet). <a href="#512-class-stereopipeline">StereoPipeline</a> grabs from cndcam_depthcam, rectifies with cndcam_rectify, and computes depth; it applies no post-processing filter</td></tr>
  <tr><td>cndcam_depthfilter</td><td>Depth post-processing in disparity, called by the application (host and CUDA)</td></tr>
  <tr><td>cndcam_imageviewer</td><td>2D and 3D rendering and the control UI. Filters the displayed copy with cndcam_depthfilter, and cndcam_calibstore and cndcam_rectify for the Calibration tab</td></tr>
  <tr><td rowspan="4">Platform</td><td>V4L2 · UVC</td><td>Linux video input: uvcvideo for USB cameras, the Tegra VI driver for GMSL cameras</td></tr>
  <tr><td>sysfs nvmem</td><td>Kernel interface to the calibration EEPROM of a GMSL module</td></tr>
  <tr><td>CUDA · TensorRT</td><td>GPU runtime for NSDNet inference, rectification, the CNS ISP, and viewer processing, depending on the build</td></tr>
  <tr><td>GLFW · OpenGL / GLES</td><td>Window and rendering. The UI uses Dear ImGui</td></tr>
  <tr><td rowspan="2">Hardware</td><td>Camera module</td><td>CND100, CND110 (USB), CNS100, CNS101 (GMSL)</td></tr>
  <tr><td>Display</td><td>Output device</td></tr>
</table>

cndcam_core defines the types every connection shares ([Frame](#9219-struct-frame), [ImageBuffer](#912-struct-imagebuffer), calibration) and does not run, so it
is not in the figure. The figure shows Linux. On Windows, only CND cameras are supported, and there is no
cndcam_calibstore or GMSL path.

### 1.2 Headers and Namespaces

Public headers are under cndcam/ and are included as #include &lt;cndcam/factory.hpp>.

| Namespace | Contents |
|---|---|
| cndcam | Cameras, calibration, rectification, depth computation, and the common types |
| cndcam::depthfilter | Depth filter functions |
| cndcam::viewer | [ImageViewer](#7112-class-imageviewer) and the viewer UI types |

The C API has no namespace and uses the cndcam_ prefix.

The headers of cndcam_core do not expose OpenCV or CUDA types. disparity_filter.hpp and stereo_pipeline.hpp use
cv::Mat (disparity_filter_cuda.hpp cv::cuda::GpuMat), and linking their targets also passes the OpenCV include path.

### 1.3 Conventions

- C++ names are in the cndcam namespace; this document writes them without the cndcam:: prefix.
- Distances are in meters. Z16 depth is converted with depth_scale.
- Return conventions depend on the API: Status, bool, pointers, or negative C error codes. See [10. Errors and Threads](#10-errors-and-threads).

## 2. cndcam_depthcam

Opens CND and CNS cameras, finds devices, and controls camera features.

| Package | Target | Header directory |
|---|---|---|
| cndcam_depthcam | cndcam::depthcam | src/cndcam_depthcam/include/cndcam/ |

Call relationships of this module:

<p align="center"><img src="images/api_reference/api_module_depthcam.png" alt="cndcam_depthcam" width="1965"></p>

Some classes are left out to keep the diagram simple.

- The application finds devices with the probe headers and opens a camera from factory.hpp as an
  [IDepthCamera](#221-class-idepthcamera) (CND) or [IStereoRawSource](#231-class-istereorawsource) (CNS, image
  files).
- The application controls camera features through [capabilities](#24-capabilitieshpp), or receives color and depth
  through a [Pipeline](#2103-class-pipeline).
- cndcam_calcdepth grabs stereo pairs, cndcam_calibstore reads the CND flash, cndcam_imageviewer builds camera
  controls, and cndcam_depthcam_c puts a C API over IDepthCamera.
- It captures frames over V4L2 and reaches the CND chip and its flash through the UVC driver.

### 2.1 factory.hpp

Creates CND cameras, CNS cameras, and image-file inputs. Creating does not open the device.

- The application, cndcam_depthcam_c, and [Context](#2113-class-context) create cameras with these functions.
- It creates the library-internal class for the model, such as CndUsbAdapter or CnsGmslAdapter, and returns it
  as the interface.

| Item | Description |
|---|---|
| [createDepthCamera](#211-createdepthcamera) | Creates a CND camera |
| [createStereoRawSource](#212-createstereorawsource) | Creates a CNS camera or an image-file input |
| [defaultStereoOpenParams](#213-defaultstereoopenparams) | Returns a family's open parameters, before the camera is created |
| [toString](#214-tostring) | Returns the name of a model or family |

---

#### 2.1.1 createDepthCamera

<pre><code>std::shared_ptr&lt;<a href="#221-class-idepthcamera">IDepthCamera</a>&gt; createDepthCamera(<a href="#921-enum-class-devicemodel-devicefamily">DeviceModel</a> model);
std::shared_ptr&lt;<a href="#221-class-idepthcamera">IDepthCamera</a>&gt; createDepthCamera(<a href="#921-enum-class-devicemodel-devicefamily">DeviceFamily</a> family);
std::shared_ptr&lt;<a href="#221-class-idepthcamera">IDepthCamera</a>&gt; createDepthCamera(std::string_view backend);</code></pre>

Creates a library-internal class, CndUsbAdapter, and returns it as the IDepthCamera pointer.

- **model, family:** CND100, CND110, or CND. A family creates its default model.
- **backend:** "cnd100", "cnd110", or "cnd_usb".
- **Returns:** the camera, or nullptr for a CNS model or an unknown name.

---

#### 2.1.2 createStereoRawSource

<pre><code>std::shared_ptr&lt;<a href="#231-class-istereorawsource">IStereoRawSource</a>&gt; createStereoRawSource(<a href="#921-enum-class-devicemodel-devicefamily">DeviceModel</a> model);
std::shared_ptr&lt;<a href="#231-class-istereorawsource">IStereoRawSource</a>&gt; createStereoRawSource(<a href="#921-enum-class-devicemodel-devicefamily">DeviceFamily</a> family);
std::shared_ptr&lt;<a href="#231-class-istereorawsource">IStereoRawSource</a>&gt; createStereoRawSource(std::string_view backend);</code></pre>

Creates a library-internal class such as CnsGmslAdapter and returns it as the IStereoRawSource pointer.

- **model, family:** CNS100, CNS101, or CNS.
- **backend:** "cns100", "cns101", "cnd_usb", "image_pair", or "synthetic". "cnd_usb" gives the left and right
  pair of a CND camera, for depth computed on the host.
  "image_pair" reads saved left and right image files, and "synthetic" generates pairs.
- **Returns:** the camera, or nullptr for a CND model, an unknown name, or a backend not in the build.

---

#### 2.1.3 defaultStereoOpenParams

<pre><code><a href="#9213-struct-stereoopenparams">StereoOpenParams</a> defaultStereoOpenParams(<a href="#921-enum-class-devicemodel-devicefamily">DeviceFamily</a> family);</code></pre>

Returns a family's open parameters with the product's ISP settings, for use before the camera is created. After
createStereoRawSource(), use defaultOpenParams() of that [IStereoRawSource](#231-class-istereorawsource).

- **family:** the product family.
- **Returns:** the open parameters. StereoOpenParams{} for a family with no settings, or in a build without its backend.

---

#### 2.1.4 toString

<pre><code>std::string_view toString(<a href="#921-enum-class-devicemodel-devicefamily">DeviceModel</a> model);
std::string_view toString(<a href="#921-enum-class-devicemodel-devicefamily">DeviceFamily</a> family);</code></pre>

Returns the name of a model or family, such as "cnd110" or "cns".

- **model, family:** the model or family to name.

### 2.2 idepth_camera.hpp

Opens a CND camera and grabs depth frames.

- The application, cndcam_depthcam_c, and [Device](#2127-class-device) open CND cameras and grab frames through it.
- The library-internal CndUsbAdapter implements it.

| Item | Description |
|---|---|
| class [IDepthCamera](#221-class-idepthcamera) | Interface of CND cameras |

The order in which an application takes frames from a CND camera (CND100, CND110) and shows them. Read it top to
bottom: solid arrows are calls, dashed arrows are return values.

<p align="center"><img src="images/api_reference/api_seq_cnd_camera.png" alt="CND camera usage" width="1000"></p>

1. createDepthCamera(model) creates the camera object.
2. open(params) opens the device.
3. [ImageViewer](#7112-class-imageviewer)::init() creates the window.
4. Loop: grab() takes one frame, update() hands it to the viewer, and spinOnce() draws the window. spinOnce()
   returns false when the window is closed, which ends the loop.
5. shutdown() closes the window and close() closes the device.

Make every ImageViewer call from the same
thread.

---

#### 2.2.1 class IDepthCamera

Interface of CND cameras: color and depth computed in the camera. Features that differ by model are
capabilities, looked up with as().

##### lastStatus

<pre><code>virtual <a href="#98-statushpp">Status</a> lastStatus() const;</code></pre>

Returns why the last open() or grab() returned false.

##### openDevice

<pre><code>virtual <a href="#98-statushpp">Status</a> openDevice(const <a href="#9212-struct-openparams">OpenParams</a>&amp; params = {});</code></pre>

Does what open() does, and returns a Status.

- **params:** same as open().

##### grabFrame

<pre><code>virtual <a href="#98-statushpp">Status</a> grabFrame(<a href="#9219-struct-frame">Frame</a>&amp; out);</code></pre>

Does what grab() does, and returns a Status.

- **out:** same as grab().

##### open

<pre><code>virtual bool open(const <a href="#9212-struct-openparams">OpenParams</a>&amp; params = {}) = 0;</code></pre>

Opens the device and starts streaming color and depth.

- **params:** resolution, frame rate, and serial.
- **Returns:** true on success.

##### close

<pre><code>virtual void close() = 0;</code></pre>

Stops streaming and closes the device.

##### isOpen

<pre><code>virtual bool isOpen() const = 0;</code></pre>

Returns whether the device is open.

##### grab

<pre><code>virtual bool grab(<a href="#9219-struct-frame">Frame</a>&amp; out) = 0;</code></pre>

Waits for the next color and depth frame. In L'+D and L'+R'+D modes, color is L' and depth is aligned to
L'. In L'+R'+D, color_right holds R'.

- **out:** the received frame.
- **Returns:** false when no frame arrives.

##### intrinsics

<pre><code>virtual <a href="#9211-struct-intrinsics">Intrinsics</a> intrinsics() const = 0;</code></pre>

Returns the camera model of the depth image.

##### queryCapability

<pre><code>virtual void* queryCapability(std::string_view id) = 0;</code></pre>

Returns the capability interface named id. See [2.4](#24-capabilitieshpp).

- **id:** the capability's kId.

- **Returns:** the interface, or nullptr when the camera does not support it.

##### as

<pre><code>template &lt;class Cap&gt; Cap* as();</code></pre>

Calls queryCapability(Cap::kId) and casts the result. See [2.4](#24-capabilitieshpp).

- **Returns:** the interface, or nullptr when the camera does not support it.

##### Example

```cpp
auto cam = cndcam::createDepthCamera(cndcam::DeviceModel::CND110);
if (!cam || !cam->open()) return 1;

cndcam::Frame f;
while (cam->grab(f)) {
    // f.color, f.depth
}
cam->close();
```

### 2.3 istereo_raw_source.hpp

Opens a CNS camera or an image-file input and grabs stereo pairs.

- The application and the [StereoPipeline](#512-class-stereopipeline) of cndcam_calcdepth grab stereo pairs.
- cndcam_imageviewer builds its camera controls from its capabilities.
- The library-internal CnsGmslAdapter, CndUsbStereoSource, ImagePairStereoSource, and SyntheticStereoSource implement
  it.

| Item | Description |
|---|---|
| class [IStereoRawSource](#231-class-istereorawsource) | Interface of CNS cameras and image-file inputs |

---

#### 2.3.1 class IStereoRawSource

Interface of CNS cameras, the left and right images of a CND camera, and image-file inputs. Delivers synchronized left and right images through the Software ISP. Depth
is computed by [StereoPipeline](#512-class-stereopipeline).

##### lastStatus

<pre><code>virtual <a href="#98-statushpp">Status</a> lastStatus() const;</code></pre>

Returns why the last open() or grab() returned false.

##### openDevice

<pre><code>virtual <a href="#98-statushpp">Status</a> openDevice(const <a href="#9213-struct-stereoopenparams">StereoOpenParams</a>&amp; params);</code></pre>

Does what open() does, and returns a Status.

- **params:** same as open().

##### grabFrame

<pre><code>virtual <a href="#98-statushpp">Status</a> grabFrame(<a href="#9221-struct-stereoframe">StereoFrame</a>&amp; out);</code></pre>

Does what grab() does, and returns a Status.

- **out:** same as grab().

##### open

<pre><code>virtual bool open(const <a href="#9213-struct-stereoopenparams">StereoOpenParams</a>&amp; params) = 0;</code></pre>

Opens the left and right devices and starts streaming.

- **params:** devices, size, frame rate, sensor mode, and ISP settings. Start from defaultOpenParams().
- **Returns:** true on success.

##### close

<pre><code>virtual void close() = 0;</code></pre>

Stops streaming and closes the devices.

##### isOpen

<pre><code>virtual bool isOpen() const = 0;</code></pre>

Returns whether the devices are open.

##### grab

<pre><code>virtual bool grab(<a href="#9221-struct-stereoframe">StereoFrame</a>&amp; out) = 0;</code></pre>

Waits for the next left and right pair. The images are normally not rectified. A CND camera can be set to
deliver a pair the camera has already rectified; do not rectify that pair again ([StereoPipeline](#512-class-stereopipeline)::setSkipRectification()).

- **out:** the received pair.
- **Returns:** false when no pair arrives.

##### intrinsics

<pre><code>virtual <a href="#9220-struct-stereointrinsics">StereoIntrinsics</a> intrinsics() const = 0;</code></pre>

Returns the left and right camera models and the baseline.

##### defaultOpenParams

<pre><code>virtual <a href="#9213-struct-stereoopenparams">StereoOpenParams</a> defaultOpenParams() const;</code></pre>

Returns the camera's open parameters with the product's shipped ISP settings. Start from them
and change the fields you need. StereoOpenParams{} only supplies fallback values and
does not load product profiles. A camera with nothing to tune returns StereoOpenParams{}.

##### queryCapability

<pre><code>virtual void* queryCapability(std::string_view id) = 0;</code></pre>

Returns the capability interface named id. See [2.4](#24-capabilitieshpp).

- **id:** the capability's kId.
- **Returns:** the interface, or nullptr when the camera does not support it.

##### as

<pre><code>template &lt;class Cap&gt; Cap* as();</code></pre>

Calls queryCapability(Cap::kId) and casts the result. See [2.4](#24-capabilitieshpp).

- **Cap:** the capability interface type.
- **Returns:** the interface, or nullptr when the camera does not support it.

##### Example

Several sensor modes can have the same size, so set sensor_mode too.

```cpp
auto src = cndcam::createStereoRawSource(cndcam::DeviceModel::CNS101);
const auto modes = cndcam::queryCnsSensorModes("/dev/video101");
const auto* mode = cndcam::findSensorMode(modes, 1920, 1080, 30);
if (!src) return 1;   // CNS backend not in this build

cndcam::StereoOpenParams p = src->defaultOpenParams();
p.model        = cndcam::DeviceModel::CNS101;
p.left_serial  = "101";
p.right_serial = "100";
p.width        = 1920;
p.height       = 1080;
p.fps          = 30;
p.sensor_mode  = mode ? mode->index : -1;
if (!src->open(p)) return 1;
```

##### defaultOpenParamsFor

```cpp
virtual StereoOpenParams defaultOpenParamsFor(
    const std::string& module_profile,
    const std::string& usage_profile = std::string()) const;
```

Returns open parameters with the requested module and usage profiles. For cameras
with SW ISP profiles, isp contains their merged settings; open() reads the tuning
from the recorded paths. Cameras without profiles only set the paths.

### 2.4 capabilities.hpp

Camera controls that differ by model. This header includes depth_capabilities.hpp and
stereo_capabilities.hpp.

- The application, cndcam_imageviewer, and [Sensor](#2126-class-sensor) control camera features through them.
- The library-internal CndUsbAdapter and CndUsbStereoSource implement them for CND cameras, and CnsGmslAdapter for
  CNS cameras.

Features that differ by model are separate interfaces, called capabilities. Each has a kId string, and
as&lt;Cap>() of [IDepthCamera](#221-class-idepthcamera) or [IStereoRawSource](#231-class-istereorawsource) returns the camera as that interface, or nullptr.

Continues the [2.2.1](#221-class-idepthcamera) example, after open() and before the capture loop: cam.

```cpp
if (auto* ae = cam->as<cndcam::IExposureControl>()) {
    ae->setAutoExposure(false);
    ae->setExposure(100);
}
```

- The camera owns the returned pointer. Use it only while the camera exists.
- Look up after open(). Some capabilities exist only on an open device.
- A getter returns false for an item the device does not support.

#### 2.4.1 depth_capabilities.hpp

Capabilities of CND cameras.

| Item | Description |
|---|---|
| struct [ControlRange](#2411-struct-controlrange) | Range of a control |
| struct [CaptureModeInfo](#2412-struct-capturemodeinfo) | One selectable capture mode |
| enum class [CaptureModeInfo::Face](#2413-enum-class-capturemodeinfoface) | Which interface delivers a mode |
| class [ICaptureModeControl](#2414-class-icapturemodecontrol) | Capture modes |
| class [IExposureControl](#2415-class-iexposurecontrol) | Auto exposure and exposure time |
| struct [SensorExposure](#2416-struct-sensorexposure) | What one sensor is running at |
| class [ISensorExposureControl](#2417-class-isensorexposurecontrol) | Per-sensor exposure time and gain |
| class [IWhiteBalanceControl](#2418-class-iwhitebalancecontrol) | Auto white balance and color temperature |
| class [IHardwarePostProcessControl](#2419-class-ihardwarepostprocesscontrol) | The camera's own depth post-processing |
| class [IChipRectification](#24110-class-ichiprectification) | Rectification the camera chip runs |
| class [IDeviceInfo](#24111-class-ideviceinfo) | Firmware version |
| class [IDepthDeviceControl](#24112-class-idepthdevicecontrol) | Power line frequency |
| [SparseParam, SparseParamInfo, ISparseModeControl](#24113-sparseparam-sparseparaminfo-isparsemodecontrol) | Sparse depth parameters and controls |
| class [IChipCorrectionStore](#24114-class-ichipcorrectionstore) | Persistent chip recalibration |
| class [IDeviceTemperature](#24115-class-idevicetemperature) | Board temperature of the module |

---

##### 2.4.1.1 struct ControlRange

Range of a control.

| Type | Member | Description |
|---|---|---|
| float | min, max | Range |
| float | step | Step |
| float | def | Default |

---

##### 2.4.1.2 struct CaptureModeInfo

One selectable capture mode. The flags describe what the mode produces.

| Type | Member | Description |
|---|---|---|
| int | id | Handle to pass to setCaptureMode() |
| char | description[64] | Name for a list |
| bool | has_colour | Color arrives. False: [Frame](#9219-struct-frame)::color is empty |
| bool | has_depth | Depth arrives |
| bool | colour_is_pair | Both eyes in one frame: [Frame](#9219-struct-frame)::color is the left eye and [Frame](#9219-struct-frame)::color_right the right |
| bool | rectified | Depth registers against the color frame pixel for pixel |
| bool | interleaved | One stream carries color and depth as alternating frames |
| bool | needs_lookup_table | Depth arrives as disparity and needs the camera's disparity-to-distance table |
| int | colour_width, colour_height | Color size. 0 when absent |
| int | depth_width, depth_height | Depth size. 0 when absent. May differ from the color size |
| int | fps | Frame rate |
| [CaptureModeInfo::Face](#2413-enum-class-capturemodeinfoface) | face | Which interface delivers this mode |

---

##### 2.4.1.3 enum class CaptureModeInfo::Face

Which interface delivers a mode.

| Value | Description |
|---|---|
| kDepthCamera | [IDepthCamera](#221-class-idepthcamera) |
| kStereoSource | [IStereoRawSource](#231-class-istereorawsource) |
| kBoth | Both |

---

##### 2.4.1.4 class ICaptureModeControl

Changes what the camera outputs: which images, their size, and the frame rate. listCaptureModes() returns the
modes the camera supports. To change the output, pass the id of one of them to setCaptureMode(). A camera with a
single mode does not provide this capability. A CND camera returns the same
list whether opened as IDepthCamera or as IStereoRawSource ("cnd_usb").

###### listCaptureModes

<pre><code>virtual bool listCaptureModes(std::vector&lt;<a href="#2412-struct-capturemodeinfo">CaptureModeInfo</a>&gt;&amp; out) = 0;</code></pre>

Lists the modes the device can run, in a stable order.

- **out:** receives the modes.
- **Returns:** false when the device offers no choice.

###### getCaptureMode

<pre><code>virtual bool getCaptureMode(int&amp; id) = 0;</code></pre>

Gets the id of the mode the camera is running.

- **id:** [CaptureModeInfo](#2412-struct-capturemodeinfo)::id.
- **Returns:** false when the camera is not open.

###### setCaptureMode

<pre><code>virtual bool setCaptureMode(int id) = 0;</code></pre>

Changes the camera to the mode id. It stops streaming and starts it again in the new mode, so the application does not stop or start streaming itself.

On failure the previous mode is restored when possible.

- **id:** [CaptureModeInfo](#2412-struct-capturemodeinfo)::id.
- **Returns:** false when the mode cannot be set.

---

##### 2.4.1.5 class IExposureControl

Auto exposure and exposure time.

###### getAutoExposure

<pre><code>virtual bool getAutoExposure(bool&amp; on);</code></pre>

Returns whether auto exposure is on.

- **on:** receives true when it is on.
- **Returns:** false when the camera does not support it.

###### setAutoExposure

<pre><code>virtual void setAutoExposure(bool on);</code></pre>

Turns auto exposure on or off.

- **on:** true to turn it on.

###### getExposure

<pre><code>virtual bool getExposure(int&amp; value);</code></pre>

Returns the exposure time.

- **value:** receives the exposure time.
- **Returns:** false when the camera does not support it.

###### setExposure

<pre><code>virtual void setExposure(int value);</code></pre>

Sets the exposure time.

- **value:** the exposure time, within getExposureRange().

###### getExposureRange

<pre><code>virtual bool getExposureRange(<a href="#2411-struct-controlrange">ControlRange</a>&amp; range);</code></pre>

Returns the range of the exposure time.

- **range:** receives the range.
- **Returns:** false when the camera does not support it.

###### exposureTracksAuto

<pre><code>virtual bool exposureTracksAuto();</code></pre>

Whether getExposure() reports the value the camera's loop sets while auto exposure is on. False means it
returns only the last value a caller set. To read what the sensors run at, use
[ISensorExposureControl](#2417-class-isensorexposurecontrol)::readSensorExposure().

---

##### 2.4.1.6 struct SensorExposure

What one image sensor is running at, read from the sensor.

| Type | Member | Description |
|---|---|---|
| double | exposure_ms | Integration time (ms) |
| double | analog_gain | Analog gain (multiple of x1) |
| double | digital_gain | Digital gain (multiple of x1) |

---

##### 2.4.1.7 class ISensorExposureControl

The sensors' own exposure and gain, whoever set them, and gain set on the sensors directly. Set gain with the
camera's exposure loop off: while it runs, it rewrites gain.

###### sensorCount

<pre><code>virtual int sensorCount();</code></pre>

Returns the number of sensors that can be reached, 0 when none can.

###### readSensorExposure

<pre><code>virtual bool readSensorExposure(int index, <a href="#2416-struct-sensorexposure">SensorExposure</a>&amp; out);</code></pre>

Reads the exposure and gain a sensor runs at.

- **index:** sensor, 0 to sensorCount() − 1, in the order the device numbers them.
- **out:** receives the values.

###### getSensorGainRange

<pre><code>virtual bool getSensorGainRange(int index, double&amp; min, double&amp; max);</code></pre>

Returns the range of the total gain, analog times digital, as a multiple of x1.

- **index:** sensor, as in readSensorExposure().
- **min, max:** receive the range of the total gain (multiple of x1).

###### setSensorGain

<pre><code>virtual bool setSensorGain(int index, double gain);</code></pre>

Sets the total gain, analog times digital, as a multiple of x1. The value is clamped to the range and split into analog
up to its ceiling and digital for the rest.

- **index:** sensor, as in readSensorExposure().
- **gain:** total gain, as a multiple of x1.

###### getAnalogGainRange

<pre><code>virtual bool getAnalogGainRange(int index, double&amp; min, double&amp; max);</code></pre>

Returns the range of the analog part of the gain.

- **index:** sensor, as in readSensorExposure().
- **min, max:** receive the range of the analog gain (multiple of x1).

###### setAnalogGain

<pre><code>virtual bool setAnalogGain(int index, double gain);</code></pre>

Sets the analog part of the gain on its own, leaving the digital part where it is.

- **index:** sensor, as in readSensorExposure().
- **gain:** analog gain, as a multiple of x1.
- **Returns:** false while the camera's exposure loop runs.

###### getDigitalGainRange

<pre><code>virtual bool getDigitalGainRange(int index, double&amp; min, double&amp; max);</code></pre>

Returns the range of the digital part of the gain.

- **index:** sensor, as in readSensorExposure().
- **min, max:** receive the range of the digital gain (multiple of x1).

###### setDigitalGain

<pre><code>virtual bool setDigitalGain(int index, double gain);</code></pre>

Sets the digital part of the gain on its own, leaving the analog part where it is.

- **index:** sensor, as in readSensorExposure().
- **gain:** digital gain, as a multiple of x1.
- **Returns:** false while the camera's exposure loop runs.

###### getSensorExposureRange

<pre><code>virtual bool getSensorExposureRange(int index, double&amp; min_ms, double&amp; max_ms);</code></pre>

Returns the range of the integration time (ms): what the sensor can integrate within one frame, so it
changes with the mode.

- **index:** sensor, as in readSensorExposure().
- **min_ms, max_ms:** receive the range (ms).

###### setSensorExposure

<pre><code>virtual bool setSensorExposure(int index, double ms);</code></pre>

Sets the integration time on its own (ms), leaving both gains where they are.

- **index:** sensor, as in readSensorExposure().
- **ms:** integration time (ms).
- **Returns:** false while the camera's exposure loop runs.

---

##### 2.4.1.8 class IWhiteBalanceControl

Auto white balance and color temperature.

###### getAutoWhiteBalance

<pre><code>virtual bool getAutoWhiteBalance(bool&amp; on);</code></pre>

Returns whether auto white balance is on.

- **on:** receives true when it is on.
- **Returns:** false when the camera does not support it.

###### setAutoWhiteBalance

<pre><code>virtual void setAutoWhiteBalance(bool on);</code></pre>

Turns auto white balance on or off.

- **on:** true to turn it on.

###### getWhiteBalance

<pre><code>virtual bool getWhiteBalance(int&amp; kelvin);</code></pre>

Returns the color temperature (K).

- **kelvin:** receives the color temperature (K).
- **Returns:** false when the camera does not support it.

###### setWhiteBalance

<pre><code>virtual void setWhiteBalance(int kelvin);</code></pre>

Sets the color temperature (K).

- **kelvin:** color temperature (K), within getWhiteBalanceRange().

###### getWhiteBalanceRange

<pre><code>virtual bool getWhiteBalanceRange(<a href="#2411-struct-controlrange">ControlRange</a>&amp; range);</code></pre>

Returns the range of the color temperature (K).

- **range:** receives the range.
- **Returns:** false when the camera does not support it.

###### whiteBalanceTracksAuto

<pre><code>virtual bool whiteBalanceTracksAuto();</code></pre>

Whether getWhiteBalance() reports the value the camera's loop sets while auto white balance is on.

---

##### 2.4.1.9 class IHardwarePostProcessControl

The depth post-processing of a camera that computes depth on the chip. A value set through this interface is applied again
whenever the stream restarts.

###### getHardwarePostProcess

<pre><code>virtual bool getHardwarePostProcess(bool&amp; on);</code></pre>

Returns whether post-processing is on.

- **on:** receives true when it is on.
- **Returns:** false when the camera does not support it.

###### setHardwarePostProcess

<pre><code>virtual void setHardwarePostProcess(bool on);</code></pre>

Turns post-processing on or off.

- **on:** true to turn it on.

---

##### 2.4.1.10 class IChipRectification

The rectification a camera that rectifies on the chip runs, for recalibration. A change made through this interface is volatile:
the chip reloads its calibration at every stream start. To write a correction to
the module, use [IChipCorrectionStore](#24114-class-ichipcorrectionstore).

###### chipRectifyParams

<pre><code>virtual bool chipRectifyParams(<a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out);</code></pre>

Returns R1, R2, P1, P2, and the output size of the running mode's calibration.

- **out:** receives R1, R2, P1, P2, and the output size.
- **Returns:** false when the running mode is not rectified on the chip, or when the chip's registers cannot be
  derived from the module's calibration.

###### setChipRightRotation

<pre><code>virtual bool setChipRightRotation(const double R2[9]);</code></pre>

Rectifies the right eye with R2 from now on. The calibration's own R2 restores it.

On failure the chip is left as it was.

- **R2:** the right eye's rectification rotation, row-major 3x3.
- **Returns:** false when it cannot be applied or the registers do not read back as written.

---

##### 2.4.1.11 class IDeviceInfo

What the device says about itself.

###### getFirmwareVersion

<pre><code>virtual bool getFirmwareVersion(char* buf, std::size_t size);</code></pre>

Writes the firmware version string to buf. size includes the terminator.

On failure buf is left untouched.

- **buf:** receives the string.
- **size:** size of buf, including the terminator.
- **Returns:** false when it cannot be read.

###### getSerialNumber

<pre><code>virtual bool getSerialNumber(char* buf, std::size_t size);</code></pre>

Writes the serial number of the open device to buf; for a USB camera, its USB serial. size includes the
terminator.

On failure buf is left untouched.

- **buf:** receives the string.
- **size:** size of buf, including the terminator.
- **Returns:** false when it cannot be read.

---

##### 2.4.1.12 class IDepthDeviceControl

Depth camera options.

###### getPowerLineFrequency

<pre><code>virtual bool getPowerLineFrequency(int&amp; value);</code></pre>

Returns the power line frequency setting, for lights that flicker.

- **value:** receives the setting.
- **Returns:** false when the camera does not support it.

###### setPowerLineFrequency

<pre><code>virtual void setPowerLineFrequency(int value);</code></pre>

Sets the power line frequency, for lights that flicker.

- **value:** the setting.

##### 2.4.1.13 SparseParam, SparseParamInfo, ISparseModeControl

Optional sparse-depth controls, obtained with camera->as&lt;ISparseModeControl>().
The seven SparseParam values are kLrCheckDiff,
kSadThreshold, kSadRatio, kTextureLimit, kTexturePositiveGain, kTextureNegativeGain,
and kSparseThreshold; kSparseParamCount is 7.

SparseParamInfo contains SparseParam id, const char\* name, and int min, max, def.

Values set while sparse mode is off are kept for the next enable.

###### listSparseParams

<pre><code>virtual bool listSparseParams(std::vector&lt;SparseParamInfo&gt;&amp; out) = 0;</code></pre>

Returns every parameter with its name and range, in SparseParam order.

- **out:** receives the parameters.

###### getSparseMode

<pre><code>virtual bool getSparseMode(bool&amp; enabled) = 0;</code></pre>

Returns whether sparse mode is on.

- **enabled:** receives true when it is on.

###### setSparseMode

<pre><code>virtual bool setSparseMode(bool enabled) = 0;</code></pre>

Turns sparse mode on or off.

On failure the mode is left as it was.

- **enabled:** true to turn it on.
- **Returns:** false when the chip does not take it.

###### getSparseParam

<pre><code>virtual bool getSparseParam(SparseParam id, int&amp; value) = 0;</code></pre>

Returns the value of a parameter.

- **id:** the parameter.
- **value:** receives its value.

###### setSparseParam

<pre><code>virtual bool setSparseParam(SparseParam id, int value) = 0;</code></pre>

Sets a parameter.

- **id:** the parameter.
- **value:** the value, within the range listSparseParams() reports.
- **Returns:** false for a value outside the parameter's range, or when the chip does not take it.

###### resetSparseDefaults

<pre><code>virtual bool resetSparseDefaults(std::vector&lt;int&gt;&amp; values);</code></pre>

Factory Reset. While the camera streams: returns the chip's depth-quality block, post-process included, to the
product's defaults, turns post-process back on, and then writes the default of every parameter. While it does not
stream: sets only the stored parameter values to their defaults.

- **values:** receives the default values, in SparseParam order, on success.
- **Returns:**
  - false when the camera does not support it. The chip is then left as it was.
  - false when sparse is on and writing the defaults to the chip fails. The depth-quality and post-process steps have
    already run by then.
  - true otherwise. A failure in the depth-quality block or in turning post-process back on is logged as a warning
    and does not change the return value.

##### 2.4.1.14 class IChipCorrectionStore

Optional persistent saving, separate from the volatile [IChipRectification](#24110-class-ichiprectification).
Obtain it with camera->as&lt;IChipCorrectionStore>().

```cpp
virtual bool writeChipCorrectionToModule(const CalibrationCorrection& c,
                                        const std::string& backup_dir,
                                        std::string* why);
```

Writes the correction c into the module. In the running mode's calibration slot, R2 becomes the correction
applied to R2, and the right image's entry in the rectification table is rebuilt from the new R2. c is measured
against the slot's original calibration, as [RecalibrationStatus](#447-struct-recalibrationstatus)::absolute is.
First saves the slot's two current files (log_f&lt;N>.bin, rectify_f&lt;N>.bin) in backup_dir.
The change persists across stream restarts and hosts. Restoring the original requires
the backup or the vendor calibration tool. Corrections beyond the allowed drift
(3 degrees or 5% scale) are rejected. False means no write or a failed write/rollback;
inspect why, including whether rollback failed.

##### 2.4.1.15 class IDeviceTemperature

The temperature the camera measures on its own board, for watching the module warm up: depth and calibration
drift with heat. Obtain it with camera->as&lt;IDeviceTemperature>() or source->as&lt;IDeviceTemperature>().

A CND camera opened over its XU transport offers it on both faces, [IDepthCamera](#221-class-idepthcamera) and
[IStereoRawSource](#231-class-istereorawsource). Other cameras return nullptr; a CNS camera's board temperature is
[IStereoBoardTemperature](#24211-class-istereoboardtemperature).

###### readTemperature

<pre><code>virtual bool readTemperature(double&amp; celsius);</code></pre>

Reads the temperature now, in degrees Celsius, in 0.125 °C steps. The sensor converts every 100 ms, so reading
more often than that returns the same value.

Works whenever the device is open, before the first grab as well. Each call is one short exchange over the
control channel, so poll it about once a second rather than every frame. Calls may come from different threads,
but not while the device closes or changes mode.

- **celsius:** receives the temperature.
- **Returns:** false when the device is not open or the sensor did not answer.

```cpp
if (auto* t = cam->as<cndcam::IDeviceTemperature>()) {
    double c = 0.0;
    if (t->readTemperature(c)) std::printf("module %.1f C\n", c);
}
```

#### 2.4.2 stereo_capabilities.hpp

Capabilities of CNS cameras and the left and right images of a CND camera.

| Item | Description |
|---|---|
| class [IStereoSyncControl](#2421-class-istereosynccontrol) | Left and right synchronization |
| class [IStereoSensorControl](#2422-class-istereosensorcontrol) | Per-sensor exposure and gain, auto exposure, auto white balance |
| struct [StereoSensorMode](#2423-struct-stereosensormode) | One sensor mode the driver can be set to |
| class [IStereoSensorModes](#2424-class-istereosensormodes) | Sensor modes |
| class [IStereoHostFrames](#2425-class-istereohostframes) | Host copies of the images on or off |
| class [IStereoRawPlanes](#2426-class-istereorawplanes) | Bayer images on or off |
| class [IMemoryReport](#2427-class-imemoryreport) | Memory the camera uses |
| struct [StereoStreamInfo](#2428-struct-stereostreaminfo) | What the stream was opened as |
| class [IStereoStreamInfo](#2429-class-istereostreaminfo) | Stream size and pixel format |
| class [IStereoIspControl](#24210-class-istereoispcontrol) | Read and apply runtime ISP settings |
| class [IStereoBoardTemperature](#24211-class-istereoboardtemperature) | Temperature of the CNS camera board |

---

##### 2.4.2.1 class IStereoSyncControl

Left and right stream synchronization.

###### getHardwareSyncEnabled

<pre><code>virtual bool getHardwareSyncEnabled(bool&amp; on);</code></pre>

Returns whether hardware synchronization is on.

- **on:** receives true when it is on.
- **Returns:** false when the camera does not support it.

###### setHardwareSyncEnabled

<pre><code>virtual void setHardwareSyncEnabled(bool on);</code></pre>

Turns hardware synchronization on or off.

- **on:** true to turn it on.

###### getFrameOffset

<pre><code>virtual bool getFrameOffset(int&amp; offset);</code></pre>

Returns the signed frame offset between the left and right streams.

- **offset:** receives the offset (frames).
- **Returns:** false when the camera does not support it.

###### setFrameOffset

<pre><code>virtual void setFrameOffset(int offset);</code></pre>

Sets the signed frame offset between the left and right streams.

- **offset:** the offset (frames).

---

##### 2.4.2.2 class IStereoSensorControl

Exposure and gain of each sensor, addressed separately. The ranges are shared, in the driver's units.

###### getLeftExposure

<pre><code>virtual bool getLeftExposure(int&amp; v);</code></pre>

Returns the exposure time of the left sensor.

- **v:** receives the exposure, in driver units.
- **Returns:** false when the camera does not support it.

###### setLeftExposure

<pre><code>virtual void setLeftExposure(int v);</code></pre>

Sets the exposure time of the left sensor.

- **v:** exposure, in driver units, within getExposureRange().

###### getRightExposure

<pre><code>virtual bool getRightExposure(int&amp; v);</code></pre>

Returns the exposure time of the right sensor.

- **v:** receives the exposure, in driver units.
- **Returns:** false when the camera does not support it.

###### setRightExposure

<pre><code>virtual void setRightExposure(int v);</code></pre>

Sets the exposure time of the right sensor.

- **v:** exposure, in driver units, within getExposureRange().

###### getLeftGain

<pre><code>virtual bool getLeftGain(int&amp; v);</code></pre>

Returns the gain of the left sensor.

- **v:** receives the gain, in driver units.
- **Returns:** false when the camera does not support it.

###### setLeftGain

<pre><code>virtual void setLeftGain(int v);</code></pre>

Sets the gain of the left sensor.

- **v:** gain, in driver units, within getGainRange().

###### getRightGain

<pre><code>virtual bool getRightGain(int&amp; v);</code></pre>

Returns the gain of the right sensor.

- **v:** receives the gain, in driver units.
- **Returns:** false when the camera does not support it.

###### setRightGain

<pre><code>virtual void setRightGain(int v);</code></pre>

Sets the gain of the right sensor.

- **v:** gain, in driver units, within getGainRange().

###### getExposureRange

<pre><code>virtual bool getExposureRange(<a href="#2411-struct-controlrange">ControlRange</a>&amp; range);</code></pre>

Returns the exposure range, shared by both sensors.

- **range:** receives the range.
- **Returns:** false when the camera does not support it.

###### getGainRange

<pre><code>virtual bool getGainRange(<a href="#2411-struct-controlrange">ControlRange</a>&amp; range);</code></pre>

Returns the gain range, shared by both sensors.

- **range:** receives the range.
- **Returns:** false when the camera does not support it.

###### getAutoExposure

<pre><code>virtual bool getAutoExposure(bool&amp; on);</code></pre>

Returns whether the camera's own exposure loop runs. False when setAutoExposure() was declined.

- **on:** receives true when it is on.
- **Returns:** false when the camera does not support it.

###### setAutoExposure

<pre><code>virtual void setAutoExposure(bool on);</code></pre>

Requests the camera's own exposure loop on or off, applied between frames. While the loop runs it sets
exposure and gain on both sensors, and a manual value is overwritten.

- **on:** true to turn it on.

###### getAutoWhiteBalance

<pre><code>virtual bool getAutoWhiteBalance(bool&amp; on);</code></pre>

Returns whether the camera's own white balance loop runs. False on a camera with no color tuning file.

- **on:** receives true when it is on.

###### setAutoWhiteBalance

<pre><code>virtual void setAutoWhiteBalance(bool on);</code></pre>

Turns the camera's own white balance loop on or off, separate from the exposure loop. Declined by a camera
with no color tuning file.

- **on:** true to turn it on.

---

##### 2.4.2.3 struct StereoSensorMode

One sensor mode the driver can be set to: its size and frame rates.

| Type | Member | Description |
|---|---|---|
| int | index | Value of the driver's sensor_mode control |
| int | width, height | Size of one image |
| std::vector&lt;int&gt; | fps | Frame rates of this mode, ascending |
| int | read_x, read_y | Origin of the sensor read window. -1 when unknown |

---

##### 2.4.2.4 class IStereoSensorModes

Sensor modes. To change the mode, put it in [StereoOpenParams](#9213-struct-stereoopenparams)::sensor_mode and open again.

###### sensorModes

<pre><code>virtual std::vector&lt;<a href="#2423-struct-stereosensormode">StereoSensorMode</a>&gt; sensorModes() const;</code></pre>

Returns the modes. Empty when the camera has no fixed mode table.

###### currentSensorMode

<pre><code>virtual int currentSensorMode() const;</code></pre>

Returns the mode the camera was opened with, or -1 when none was requested.

---

##### 2.4.2.5 class IStereoHostFrames

Whether the camera copies each frame to host memory.

###### setHostFrames

<pre><code>virtual void setHostFrames(bool on) = 0;</code></pre>

Turns the host copies on or off. On by default. Off leaves [StereoFrame](#9221-struct-stereoframe)::left and right empty and
fills only cuda_left and cuda_right.

- **on:** true to copy frames to host memory.

###### hostFrames

<pre><code>virtual bool hostFrames() const = 0;</code></pre>

Returns whether the camera copies each frame to host memory.

---

##### 2.4.2.6 class IStereoRawPlanes

Whether the camera also returns the Bayer images.

###### setWantRaw

<pre><code>virtual void setWantRaw(bool on) = 0;</code></pre>

Turns filling of [StereoFrame](#9221-struct-stereoframe)::raw_left and raw_right on or off. Takes effect on the next grab().

- **on:** true to fill the Bayer images.
- **Thread:** the thread that calls grab().

###### wantRaw

<pre><code>virtual bool wantRaw() const = 0;</code></pre>

Returns whether the camera fills [StereoFrame](#9221-struct-stereoframe)::raw_left and raw_right.

- **Thread:** the thread that calls grab().

---

##### 2.4.2.7 class IMemoryReport

Memory the camera has allocated: its capture buffers and its ISP's, per eye.

###### memoryUsage

<pre><code>virtual std::vector&lt;<a href="#9222-struct-memoryitem">MemoryItem</a>&gt; memoryUsage() const = 0;</code></pre>

Returns the allocations.

- **Call:** once frames are flowing. Buffers are allocated when the stream opens and when a stage is first
  turned on.

---

##### 2.4.2.8 struct StereoStreamInfo

What the stream was opened as, per eye. The driver can settle on something other than what was asked.

| Type | Member | Description |
|---|---|---|
| int | width, height | Size |
| std::string | pixel_format | Format as it reaches the ISP, such as "GRBG 10-bit". The fourcc for a format that is not Bayer |

---

##### 2.4.2.9 class IStereoStreamInfo

###### streamInfo

<pre><code>virtual bool streamInfo(<a href="#2428-struct-stereostreaminfo">StereoStreamInfo</a>&amp; info) const = 0;</code></pre>

Returns the stream size and pixel format.

- **info:** receives the size and format.
- **Returns:** false while no stream is open, or when the capture path does not report the format.

##### 2.4.2.10 class IStereoIspControl

Optional runtime ISP configuration, obtained with source->as&lt;IStereoIspControl>().
Only in a build with the Nexell SW ISP (a Jetson with `libnexell-swisp` installed), where `CNDCAM_WITH_SWISP` in `cndcam/build_config.hpp` is 1. Code that also builds elsewhere puts its uses under `#if CNDCAM_WITH_SWISP`.

The output pixel format is chosen at open and cannot be changed through this API.

###### ispConfig

<pre><code>virtual <a href="#97-isp_confighpp">IspConfig</a> ispConfig() const = 0;</code></pre>

Returns the applied configuration.

###### setIspConfig

<pre><code>virtual <a href="#97-isp_confighpp">IspApplyResult</a> setIspConfig(const <a href="#97-isp_confighpp">IspConfig</a>&amp; config) = 0;</code></pre>

Applies a whole configuration: read it with ispConfig(), change the required fields, and pass it back. Accepted
changes apply to both eyes at a frame boundary.

- **config:** the whole configuration.
- **Returns:** an [IspApplyResult](#97-isp_confighpp).
  - accepted: false when nothing changed.
  - config_id: stamped on StereoCaptureMeta::isp_config_id of every frame this configuration applies to.
  - adjusted: the fields clamped into range, replaced, or with no effect in the current output format.

##### 2.4.2.11 class IStereoBoardTemperature

The temperature the CNS camera board measures, for watching the module warm up, as
[IDeviceTemperature](#24115-class-idevicetemperature) does for a CND module. Obtain it with
source->as&lt;IStereoBoardTemperature>() once the source is open.

A CNS100 or CNS101 on a CS camera board offers it, through the native V4L2 capture and with the camera driver
1.7.4 or later (the `camera_board_temperature` control). An ES board has no temperature sensor, and the OpenCV
fallback cannot reach the control: there, and while the source is closed, it returns nullptr. The sensor sits
on one of the two nodes; the source finds which at open.

###### boardTemperature

<pre><code>virtual <a href="#98-statushpp">Result</a>&lt;double&gt; boardTemperature() = 0;</code></pre>

Reads the temperature from the sensor now, in degrees Celsius, in 0.125 °C steps, from -55 to 125. Each call is
an I2C read on the camera link, so poll it about once a second rather than every frame. Not while the source
closes.

- **Returns:** the temperature, or the reason it could not be read, with the driver's errno as
  Status::systemCode():
  - NotSupported: the board has no sensor (EINVAL), or the source is closed.
  - Disconnected: the camera link is down or the driver is going away (ENODEV).
  - IoError: the sensor did not answer three reads (EIO).
  - BackendError: the sensor read outside -55 to 125 °C (ERANGE).

```cpp
if (auto* t = source->as<cndcam::IStereoBoardTemperature>()) {
    if (auto c = t->boardTemperature()) std::printf("board %.1f C\n", *c);
    else std::printf("board temperature: %s\n", c.message().c_str());
}
```

### 2.5 usb_device_probe.hpp

Lists the USB devices attached to the system.

- The application and [Context](#2113-class-context) list CND cameras with these functions.
- It reads USB devices from sysfs on Linux and through SetupAPI on Windows.

| Item | Description |
|---|---|
| struct [UsbDeviceInfo](#251-struct-usbdeviceinfo) | One attached USB device |
| [describeUsbLinkSpeed](#252-describeusblinkspeed) | Link speed as text |
| [probeUsbDevices](#253-probeusbdevices) | Lists the attached USB devices |
| struct [UsbDeviceCandidate](#254-struct-usbdevicecandidate) | A USB camera this build recognizes |
| [knownUsbDeviceCandidates](#255-knownusbdevicecandidates) | Lists the recognized cameras |
| [findKnownUsbDeviceCandidate](#256-findknownusbdevicecandidate) | Finds a recognized camera by VID and PID |
| [describeKnownUsbDevice](#257-describeknownusbdevice) | Returns the label of a recognized camera |

---

#### 2.5.1 struct UsbDeviceInfo

One USB device attached to the system.

| Type | Member | Description |
|---|---|---|
| uint16_t | vid, pid | USB vendor and product ID |
| std::string | bus_port | Linux: sysfs directory name, such as "2-3". Windows: device instance ID |
| std::string | manufacturer, product, serial | USB string descriptors. Empty when the device has none |
| std::string | link_speed | Negotiated link speed (Mb/s). Empty when unknown |

---

#### 2.5.2 describeUsbLinkSpeed

<pre><code>std::string describeUsbLinkSpeed(const std::string&amp; link_speed);</code></pre>

Turns [UsbDeviceInfo](#251-struct-usbdeviceinfo)::link_speed into text such as "USB 3.2 Gen1 (5000 Mb/s)".

- **link_speed:** [UsbDeviceInfo](#251-struct-usbdeviceinfo)::link_speed.
- **Returns:** the text, or an empty string when the speed is unknown.

---

#### 2.5.3 probeUsbDevices

<pre><code>std::vector&lt;<a href="#251-struct-usbdeviceinfo">UsbDeviceInfo</a>&gt; probeUsbDevices();</code></pre>

Lists the USB devices attached now.

- **Returns:** the devices. Empty on other platforms.

---

#### 2.5.4 struct UsbDeviceCandidate

A USB camera this build recognizes by VID and PID.

| Type | Member | Description |
|---|---|---|
| uint16_t | vid, pid | USB vendor and product ID |
| std::string | label | Name for a list |
| std::string | backend | Name to pass to createDepthCamera() |

---

#### 2.5.5 knownUsbDeviceCandidates

<pre><code>const std::vector&lt;<a href="#254-struct-usbdevicecandidate">UsbDeviceCandidate</a>&gt;&amp; knownUsbDeviceCandidates();</code></pre>

Returns the cameras this build recognizes.

---

#### 2.5.6 findKnownUsbDeviceCandidate

<pre><code>const <a href="#254-struct-usbdevicecandidate">UsbDeviceCandidate</a>* findKnownUsbDeviceCandidate(uint16_t vid, uint16_t pid);</code></pre>

Finds a recognized camera by VID and PID.

- **vid, pid:** USB vendor ID and product ID.
- **Returns:** the candidate, or nullptr when not recognized.
- **Lifetime:** valid for the lifetime of the program.

---

#### 2.5.7 describeKnownUsbDevice

<pre><code>std::string describeKnownUsbDevice(uint16_t vid, uint16_t pid);</code></pre>

Returns the label of a recognized camera.

- **vid, pid:** USB vendor ID and product ID.
- **Returns:** the label, or an empty string when not recognized.

### 2.6 v4l2_device_probe.hpp

Lists the V4L2 capture nodes. Linux only.

- The application and [Context](#2113-class-context) list V4L2 capture nodes with these functions.
- It opens each /dev/video* and queries it over V4L2.

| Item | Description |
|---|---|
| struct [V4l2DeviceInfo](#261-struct-v4l2deviceinfo) | One V4L2 capture node |
| [probeV4l2CaptureDevices](#262-probev4l2capturedevices) | Lists the capture nodes |

---

#### 2.6.1 struct V4l2DeviceInfo

One V4L2 video capture node.

| Type | Member | Description |
|---|---|---|
| int | index | Device number. 101 for /dev/video101 |
| std::string | path | Device path |
| std::string | driver, card | V4L2 driver and card names |

---

#### 2.6.2 probeV4l2CaptureDevices

<pre><code>std::vector&lt;<a href="#261-struct-v4l2deviceinfo">V4l2DeviceInfo</a>&gt; probeV4l2CaptureDevices();</code></pre>

Lists /dev/video\* nodes that support capture and streaming.

- **Returns:** the nodes. Empty on platforms other than Linux.

### 2.7 gmsl_device_probe.hpp

Lists the sensor modes of a CNS node.

- The application picks a sensor mode with these functions before opening a CNS camera.
- It queries the sensor modes on the V4L2 node.

| Item | Description |
|---|---|
| [queryCnsSensorModes](#271-querycnssensormodes) | Lists the sensor modes of a CNS node |
| [findSensorMode](#272-findsensormode) | Finds the mode with a size and frame rate |

---

#### 2.7.1 queryCnsSensorModes

<pre><code>std::vector&lt;<a href="#2423-struct-stereosensormode">StereoSensorMode</a>&gt; queryCnsSensorModes(const std::string&amp; device);</code></pre>

Asks a CNS node's driver for its sensor modes and frame rates.

- **device:** node path, such as "/dev/video101".
- **Returns:** the modes. Empty when the node cannot be queried or on platforms other than Linux.

---

#### 2.7.2 findSensorMode

<pre><code>const <a href="#2423-struct-stereosensormode">StereoSensorMode</a>* findSensorMode(const std::vector&lt;<a href="#2423-struct-stereosensormode">StereoSensorMode</a>&gt;&amp; modes,
                                       int width, int height, int fps);</code></pre>

Finds the mode with this size and frame rate.

- **modes:** the modes, such as from queryCnsSensorModes().
- **width, height:** size of one image.
- **fps:** frame rate.
- **Returns:** the mode, or nullptr when none or more than one matches.

### 2.8 device_calibration.hpp

Reading the stereo calibration stored in the flash of a CND camera. The result is the same
[StereoRectifyParams](#9311-struct-stereorectifyparams) a calibration file or a CNS EEPROM produces. Lengths are in meters.

- The [Esp876FlashStore](#317-class-esp876flashstore) of cndcam_calibstore and the library-internal
  CndUsbStereoSource read the CND calibration with these functions.
- It reads the flash through the camera's USB connection.

| Item | Description |
|---|---|
| [esp876CalibrationAvailable](#281-esp876calibrationavailable) | Whether this build can read the flash |
| [readEsp876Calibration](#282-readesp876calibration) | Reads the calibration |
| [decodeEsp876CalibrationBlock](#283-decodeesp876calibrationblock) | Decodes a calibration block already read |
| [readEsp876RectifiedIntrinsics](#284-readesp876rectifiedintrinsics) | Reads the rectified camera model for a frame size |
| [findEsp876ControlNode](#285-findesp876controlnode) | Finds a camera's control node by serial |
| [listEsp876CalibrationSlots](#286-listesp876calibrationslots) | Lists the calibration slots |
| [readEsp876SlotCalibration](#287-readesp876slotcalibration) | Reads one slot's calibration |
| [readEsp876CalibrationForFrame](#288-readesp876calibrationforframe) | Reads the slot made for a frame size |
| struct [Esp876SlotFiles](#289-struct-esp876slotfiles) | One slot's files as stored |
| [readEsp876SlotFiles](#2810-readesp876slotfiles) | Reads one slot's files |
| [readEsp876FirmwareVersion](#2811-readesp876firmwareversion) | Reads the firmware version |
| [readEsp876Sram](#2812-readesp876sram) | Reads the chip's firmware SRAM |
| [writeEsp876Sram](#2813-writeesp876sram) | Writes the chip's firmware SRAM |
| [scaleIntrinsicsToStream](#2814-scaleintrinsicstostream) | Scales a camera model to a streamed size |

A camera keeps one calibration per output resolution, called a slot. On CND100 and CND110, slot 0 is
1280x960, 1 is 1280x720, and 2 is 640x480. video_path is the camera's control node; empty means the first
camera found.

---

#### 2.8.1 esp876CalibrationAvailable

<pre><code>bool esp876CalibrationAvailable();</code></pre>

Returns whether this build can read the flash. False means every read in this header declines.

---

#### 2.8.2 readEsp876Calibration

<pre><code>bool readEsp876Calibration(const std::string&amp; video_path, <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out);</code></pre>

Reads and decodes the camera's calibration block.

On failure out is left unchanged.

- **video_path:** the camera's control node. Empty for the first camera found.
- **out:** receives the calibration.
- **Returns:** false when the device cannot be reached, the read fails, or the block fails its consistency
  checks.

---

#### 2.8.3 decodeEsp876CalibrationBlock

<pre><code>bool decodeEsp876CalibrationBlock(const std::vector&lt;std::uint8_t&gt;&amp; block, <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out);</code></pre>

Decodes a calibration block already read, such as a saved backup. Decoding and consistency checks are the same as readEsp876Calibration().

On failure out is left unchanged.

- **block:** the calibration block, such as a saved backup.
- **out:** receives the calibration.
- **Returns:** false when the block fails its consistency checks.

---

#### 2.8.4 readEsp876RectifiedIntrinsics

<pre><code>bool readEsp876RectifiedIntrinsics(const std::string&amp; video_path, int frame_width, int frame_height,
                                   <a href="#9211-struct-intrinsics">Intrinsics</a>&amp; out);</code></pre>

Returns the rectified camera model (fx, fy, cx, cy) for a frame_width x frame_height image.
When a slot has that size, its values are returned. Otherwise the first slot's values are converted to that size
the same way as [scaleIntrinsicsToStream](#2814-scaleintrinsicstostream).

- **video_path:** the camera's control node. Empty for the first camera found.
- **frame_width, frame_height:** size of one image. 0 returns the first slot's values unconverted.
- **out:** receives the camera model.
- **Returns:** false when the device cannot be reached, the read fails, or the converted principal point is too far
  from the image center.

---

#### 2.8.5 findEsp876ControlNode

<pre><code>bool findEsp876ControlNode(const std::string&amp; serial, std::string&amp; video_path);</code></pre>

Finds the control node of a camera.

- **serial:** part of the USB serial. Empty for the first camera.
- **video_path:** receives the control node.

---

#### 2.8.6 listEsp876CalibrationSlots

<pre><code>bool listEsp876CalibrationSlots(const std::string&amp; video_path, std::vector&lt;int&gt;&amp; slots);</code></pre>

Returns the slots the camera holds, in order.

- **video_path:** the camera's control node. Empty for the first camera found.
- **slots:** receives the slot numbers.
- **Returns:** false when none can be read.

---

#### 2.8.7 readEsp876SlotCalibration

<pre><code>bool readEsp876SlotCalibration(const std::string&amp; video_path, int slot, <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out);</code></pre>

Reads one slot's calibration, with the same checks as readEsp876Calibration().

- **video_path:** the camera's control node. Empty for the first camera found.
- **slot:** slot number.
- **out:** receives the calibration.

---

#### 2.8.8 readEsp876CalibrationForFrame

<pre><code>bool readEsp876CalibrationForFrame(const std::string&amp; video_path, int width, int height,
                                   <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out, int* slot = nullptr);</code></pre>

Reads the calibration of the slot made for a width x height depth frame.

No nearest slot is used instead.

- **video_path:** the camera's control node. Empty for the first camera found.
- **width, height:** size of the depth frame.
- **out:** receives the calibration.
- **slot:** receives the slot number when not nullptr.
- **Returns:** false when no slot is made for that size.

---

#### 2.8.9 struct Esp876SlotFiles

One slot's files exactly as stored, for a backup. A file the camera does not keep is empty.

| Type | Member | Description |
|---|---|---|
| int | slot | Slot number |
| std::vector&lt;std::uint8_t&gt; | log | Calibration log |
| std::vector&lt;std::uint8_t&gt; | zd | Disparity table |
| std::vector&lt;std::uint8_t&gt; | rectify | Rectify table |
| std::vector&lt;std::uint8_t&gt; | yoffset | Y-offset table |

---

#### 2.8.10 readEsp876SlotFiles

<pre><code>bool readEsp876SlotFiles(const std::string&amp; video_path, int slot, <a href="#289-struct-esp876slotfiles">Esp876SlotFiles</a>&amp; out);</code></pre>

Reads one slot's files.

- **video_path:** the camera's control node. Empty for the first camera found.
- **slot:** slot number.
- **out:** receives the files.
- **Returns:** false when the calibration log cannot be read.

---

#### 2.8.11 readEsp876FirmwareVersion

<pre><code>bool readEsp876FirmwareVersion(const std::string&amp; video_path, std::string&amp; out);</code></pre>

Reads the firmware version string from the camera's flash.

- **video_path:** the camera's control node. Empty for the first camera found.
- **out:** receives the version string.

---

#### 2.8.12 readEsp876Sram

<pre><code>bool readEsp876Sram(const std::string&amp; video_path, std::uint16_t address, std::size_t length,
                    std::vector&lt;std::uint8_t&gt;&amp; out);</code></pre>

Reads the chip's firmware SRAM, for diagnostics.

- **video_path:** the camera's control node. Empty for the first camera found.
- **address:** start address.
- **length:** number of bytes.
- **out:** receives the bytes.

---

#### 2.8.13 writeEsp876Sram

<pre><code>bool writeEsp876Sram(const std::string&amp; video_path, std::uint16_t address,
                     const std::vector&lt;std::uint8_t&gt;&amp; data);</code></pre>

Writes the chip's firmware SRAM, for diagnostics. The write is lost at the next reset, but writing an address
whose meaning is not known can stop the camera until it is re-plugged.

- **video_path:** the camera's control node. Empty for the first camera found.
- **address:** start address.
- **data:** bytes to write.

---

#### 2.8.14 scaleIntrinsicsToStream

<pre><code>bool scaleIntrinsicsToStream(<a href="#9211-struct-intrinsics">Intrinsics</a>&amp; intr, int calib_w, int calib_h, int stream_w, int stream_h);</code></pre>

Brings a camera model from the size it was calibrated at to the size a mode streams. The chip scales uniformly
until the frame is covered and center-crops the rest; this does the same.

On failure intr is left unchanged.

- **intr:** the camera model to convert, in place.
- **calib_w, calib_h:** the size it was calibrated at.
- **stream_w, stream_h:** the size the mode streams.
- **Returns:** false when the result puts the principal point far from the frame center, or for non-positive
  sizes.

### 2.9 decorators/align_decorator.hpp

Aligns the depth of a CND camera to another color camera.

- It wraps an [IDepthCamera](#221-class-idepthcamera) and aligns each depth frame to color with OpenCV.

| Item | Description |
|---|---|
| struct [AlignParams](#291-struct-alignparams) | Target color camera |
| [detail::alignDepthToColor](#292-detailaligndepthtocolor) | Aligns one frame |
| class [AlignDecorator](#293-class-aligndecorator) | An [IDepthCamera](#221-class-idepthcamera) that aligns depth on grab() |

---

#### 2.9.1 struct AlignParams

Target color camera and the depth-to-color transform.

| Type | Member | Description |
|---|---|---|
| [Intrinsics](#9211-struct-intrinsics) | color_intrinsics | Target camera model and size. A width of 0 or less disables alignment |
| double | R[9] | Depth-to-color rotation, row-major 3x3 |
| double | t[3] | Depth-to-color translation (m) |

---

#### 2.9.2 detail::alignDepthToColor

<pre><code>void detail::alignDepthToColor(<a href="#9219-struct-frame">Frame</a>&amp; f, const <a href="#291-struct-alignparams">AlignParams</a>&amp; params);</code></pre>

Reprojects the frame's depth into the color camera, keeping the nearest sample per pixel. [AlignDecorator](#293-class-aligndecorator)::grab() calls it.

- **f:** the frame. Its depth and intrinsics are replaced.
- **params:** the target color camera.

---

#### 2.9.3 class AlignDecorator

An [IDepthCamera](#221-class-idepthcamera) that wraps another and aligns its depth to a color camera. Without [AlignParams](#291-struct-alignparams) it passes
frames through unchanged.

##### AlignDecorator

<pre><code>explicit AlignDecorator(std::shared_ptr&lt;<a href="#221-class-idepthcamera">IDepthCamera</a>&gt; inner, <a href="#291-struct-alignparams">AlignParams</a> params = {});</code></pre>

Wraps a camera.

- **inner:** the camera to wrap.
- **params:** the target color camera. Frames pass through unchanged when it is not set.

##### open

<pre><code>bool open(const <a href="#9212-struct-openparams">OpenParams</a>&amp; p) override;</code></pre>

Calls open() of the wrapped camera.

- **p:** passed to the wrapped camera.

##### close

<pre><code>void close() override;</code></pre>

Calls close() of the wrapped camera.

##### isOpen

<pre><code>bool isOpen() const override;</code></pre>

Returns isOpen() of the wrapped camera.

##### lastStatus

<pre><code><a href="#98-statushpp">Status</a> lastStatus() const override;</code></pre>

Returns lastStatus() of the wrapped camera.

##### grab

<pre><code>bool grab(<a href="#9219-struct-frame">Frame</a>&amp; out) override;</code></pre>

Grabs from the wrapped camera and aligns the depth.

- **out:** receives the aligned frame.

##### intrinsics

<pre><code><a href="#9211-struct-intrinsics">Intrinsics</a> intrinsics() const override;</code></pre>

Returns [AlignParams](#291-struct-alignparams)::color_intrinsics when alignment is set, otherwise the wrapped camera's.

##### queryCapability

<pre><code>void* queryCapability(std::string_view id) override;</code></pre>

Returns the wrapped camera's capabilities.

- **id:** the capability's kId.

---

### 2.10 pipeline.hpp

Opens a CND camera and receives color and depth frames together.

- It finds the device through a [Context](#2113-class-context), starts a [Sensor](#2126-class-sensor) for each
  stream, and pairs the frames into a [FrameSet](#2134-class-frameset).

| Item | Description |
|---|---|
| class [Config](#2101-class-config) | Streams and camera to open |
| class [PipelineProfile](#2102-class-pipelineprofile) | The camera and streams a started Pipeline runs |
| class [Pipeline](#2103-class-pipeline) | Starts and stops streaming and returns FrameSets |

---

#### 2.10.1 class Config

The streams and the camera [Pipeline](#2103-class-pipeline)::start() opens. Header only.

##### enableStream

<pre><code>void enableStream(<a href="#2141-enum-class-streamtype">StreamType</a> type, int width = 0, int height = 0,
                  <a href="#2142-enum-class-streamformat">StreamFormat</a> format = StreamFormat::Any, int fps = 0);</code></pre>

Adds a stream. Without a stream added or enableAllStreams(), start() opens the color and depth streams the
camera has.

- **type:** the stream type.
- **width, height:** size. 0 leaves it to the camera.
- **format:** pixel format. Any leaves it to the camera.
- **fps:** frame rate. 0 leaves it to the camera.

##### disableStream

<pre><code>void disableStream(<a href="#2141-enum-class-streamtype">StreamType</a> type);</code></pre>

Removes the streams of a type.

- **type:** the stream type to remove.

##### enableAllStreams

<pre><code>void enableAllStreams();</code></pre>

Asks for the color and depth streams the camera has, and drops the streams added with enableStream().

##### enableDevice

<pre><code>void enableDevice(std::string serial_number);</code></pre>

Selects the camera to open. Without it, start() opens the first camera of [Context](#2113-class-context)::queryDevices().

- **serial_number:** [DeviceInfo](#2124-struct-deviceinfo)::serial_number or physical_port.

##### enableAutoReconnect

<pre><code>void enableAutoReconnect(bool on = true, unsigned retry_interval_ms = 1000);</code></pre>

Keeps streaming across an unplug. When the camera is lost, the Pipeline releases it, retries start() until the
camera is back, and resumes with the same configuration. Meanwhile waitForFrames() times out instead of returning
Disconnected. stop() ends it.

- **on:** true to turn reconnecting on.
- **retry_interval_ms:** interval between start() retries (ms).

##### requestedProfiles

<pre><code>const std::vector&lt;<a href="#2143-struct-streamprofile">StreamProfile</a>&gt;&amp; requestedProfiles() const;</code></pre>

Returns the streams added with enableStream().

##### requestedSerial

<pre><code>const std::string&amp; requestedSerial() const;</code></pre>

Returns the serial number set with enableDevice().

##### isAllStreamsRequested

<pre><code>bool isAllStreamsRequested() const;</code></pre>

Returns whether enableAllStreams() was called.

##### autoReconnect

<pre><code>bool autoReconnect() const;</code></pre>

Returns whether enableAutoReconnect() turned reconnecting on.

##### retryIntervalMs

<pre><code>unsigned retryIntervalMs() const;</code></pre>

Returns the retry interval set with enableAutoReconnect() (ms).

---

#### 2.10.2 class PipelineProfile

The camera and the streams a started [Pipeline](#2103-class-pipeline) runs. Header only.

| Function | Description |
|---|---|
| std::shared_ptr&lt;[Device](#2127-class-device)&gt; getDevice() const | The camera |
| const std::vector&lt;[StreamProfile](#2143-struct-streamprofile)&gt;&amp; getStreams() const | The open streams |

---

#### 2.10.3 class Pipeline

Finds a camera through [Context](#2113-class-context), opens the streams of a [Config](#2101-class-config), and pairs the color and depth of each
capture into a [FrameSet](#2134-class-frameset).

##### Pipeline

<pre><code>Pipeline();
explicit Pipeline(std::shared_ptr&lt;<a href="#2113-class-context">Context</a>&gt; ctx);</code></pre>

Creates a Pipeline.

- **ctx:** the Context used to find cameras. The first form creates its own.

##### start

<pre><code><a href="#98-statushpp">Status</a> start(const <a href="#2101-class-config">Config</a>&amp; config = {});</code></pre>

Starts streaming.

- **config:** the streams and camera to open.
- **Returns:** Ok on success. On failure, one of these Status values.
  - DeviceBusy: already streaming.
  - DeviceNotFound: no camera is connected, or the camera set with enableDevice() is not found.
  - BackendError: no [Device](#2127-class-device) can be made for the camera found (a CNS camera).
  - NotSupported: the camera has no sensor for a stream added with enableStream(), or no stream can be opened.
  - Any other code: the Status [IDepthCamera](#221-class-idepthcamera)::openDevice() returned while opening the camera.

##### stop

<pre><code><a href="#98-statushpp">Status</a> stop();</code></pre>

Stops streaming.

##### isStreaming

<pre><code>bool isStreaming() const;</code></pre>

Returns whether the Pipeline is streaming.

##### waitForFrames

<pre><code><a href="#98-statushpp">Result</a>&lt;<a href="#2134-class-frameset">FrameSet</a>&gt; waitForFrames(unsigned int timeout_ms = 5000);</code></pre>

Blocks until a FrameSet arrives.

- **timeout_ms:** how long to wait (ms). Until the first FrameSet after start(), the wait is at least 10 s.
- **Returns:**
  - FrameSet: the FrameSet that arrived.
  - Timeout: no FrameSet arrived within the wait.
  - Disconnected: stop() was called during the wait, or the camera was disconnected. With enableAutoReconnect(), a
    disconnection returns Timeout instead.
  - DeviceBusy: another application is using the camera.
  - InvalidParam: not streaming.

##### pollForFrames

<pre><code>bool pollForFrames(<a href="#2134-class-frameset">FrameSet</a>* frames);</code></pre>

Takes a FrameSet that has arrived, without blocking.

- **frames:** receives the FrameSet.
- **Returns:** true when a FrameSet was written to frames.

##### setReconnectCallback

<pre><code>using ReconnectCallback = std::function&lt;void(const <a href="#98-statushpp">Status</a>&amp;)&gt;;
void setReconnectCallback(ReconnectCallback cb);</code></pre>

With [Config](#2101-class-config)::enableAutoReconnect(), called with Disconnected when the camera is lost and with Ok when
streaming resumes.

- **cb:** the callback. nullptr removes it.
- **Thread:** an internal thread. Do not call start() or stop() from it.

##### getActiveProfile

<pre><code><a href="#98-statushpp">Result</a>&lt;<a href="#2102-class-pipelineprofile">PipelineProfile</a>&gt; getActiveProfile() const;</code></pre>

Returns the running camera and streams.

- **Returns:**
  - PipelineProfile: the running camera and streams.
  - InvalidParam: not streaming.

##### getDevice

<pre><code>std::shared_ptr&lt;<a href="#2127-class-device">Device</a>&gt; getDevice() const;</code></pre>

Returns the running camera.

---

### 2.11 context.hpp

Lists the attached cameras, creates a [Device](#2127-class-device), and reports plugging and unplugging.

- [Pipeline](#2103-class-pipeline) finds its device with it.
- It finds devices with [usb_device_probe.hpp](#25-usb_device_probehpp) and
  [v4l2_device_probe.hpp](#26-v4l2_device_probehpp) and creates the library-internal GenericDevice over a camera from
  [factory.hpp](#21-factoryhpp).

| Item | Description |
|---|---|
| struct [DeviceEvent](#2111-struct-deviceevent) | A camera plugged or unplugged |
| [DeviceChangedCallback](#2112-devicechangedcallback) | Receives a DeviceEvent |
| class [Context](#2113-class-context) | Lists cameras and creates Devices |

---

#### 2.11.1 struct DeviceEvent

| Type | Member | Description |
|---|---|---|
| enum class Type | type | Connected or Disconnected |
| [DeviceInfo](#2124-struct-deviceinfo) | device_info | The camera |

---

#### 2.11.2 DeviceChangedCallback

<pre><code>using DeviceChangedCallback = std::function&lt;void(const <a href="#2111-struct-deviceevent">DeviceEvent</a>&amp; event)&gt;;</code></pre>

---

#### 2.11.3 class Context

Lists the connected cameras and creates a Device for one.

##### queryDevices

<pre><code>virtual std::vector&lt;<a href="#2124-struct-deviceinfo">DeviceInfo</a>&gt; queryDevices() const;</code></pre>

Lists the attached CND cameras (USB) and CNS cameras (V4L2 capture nodes).

##### createDevice

<pre><code>virtual <a href="#98-statushpp">Result</a>&lt;std::shared_ptr&lt;<a href="#2127-class-device">Device</a>&gt;&gt; createDevice(const <a href="#2124-struct-deviceinfo">DeviceInfo</a>&amp; info);</code></pre>

Creates a Device for a CND camera. Each call creates a new Device.

- **info:** a camera queryDevices() returned.
- **Returns:**
  - Device: the Device created.
  - BackendError: no Device can be created for the camera, as for a CNS camera.

##### getDevice

<pre><code>virtual <a href="#98-statushpp">Result</a>&lt;std::shared_ptr&lt;<a href="#2127-class-device">Device</a>&gt;&gt; getDevice(size_t index = 0);</code></pre>

Calls createDevice() for the camera at index in the list queryDevices() returns.

- **index:** index into the list queryDevices() returns.
- **Returns:**
  - Device: the Device created.
  - DeviceNotFound: index is past the end of the list.
  - BackendError: no Device can be created for the camera, as for a CNS camera.

##### getDeviceBySerial

<pre><code>virtual <a href="#98-statushpp">Result</a>&lt;std::shared_ptr&lt;<a href="#2127-class-device">Device</a>&gt;&gt; getDeviceBySerial(const std::string&amp; serial);</code></pre>

Calls createDevice() for the camera in the list queryDevices() returns that matches serial.

- **serial:** [DeviceInfo](#2124-struct-deviceinfo)::serial_number or physical_port.
- **Returns:**
  - Device: the Device created.
  - DeviceNotFound: no camera matches serial.
  - BackendError: no Device can be created for the camera, as for a CNS camera.

##### setDevicesChangedCallback

<pre><code>virtual <a href="#98-statushpp">Status</a> setDevicesChangedCallback(<a href="#2112-devicechangedcallback">DeviceChangedCallback</a> callback);</code></pre>

Calls callback for each camera plugged or unplugged. The Context checks the list every 500 ms.

- **callback:** called with each [DeviceEvent](#2111-struct-deviceevent). An empty callback stops it.
- **Thread:** callback runs on an internal thread.

---

### 2.12 device.hpp

A camera as a [Device](#2127-class-device) with a color and a depth [Sensor](#2126-class-sensor), each with its own stream and options.

- [Context](#2113-class-context) creates the device, and [Pipeline](#2103-class-pipeline) starts its sensors.
- The library-internal GenericDevice, DepthCamSensor, and CameraHub share one
  [IDepthCamera](#221-class-idepthcamera).

| Item | Description |
|---|---|
| enum class [Option](#2121-enum-class-option) | Sensor options |
| struct [OptionRange](#2122-struct-optionrange) | Range of an option |
| enum class [SensorType](#2123-enum-class-sensortype) | Kind of sensor |
| struct [DeviceInfo](#2124-struct-deviceinfo) | One camera |
| [toString](#2125-tostring) | Returns the name of an option |
| class [Sensor](#2126-class-sensor) | One stream of a camera |
| class [Device](#2127-class-device) | A camera and its sensors |
| [createDeviceFromCamera](#2128-createdevicefromcamera) | Wraps an IDepthCamera in a Device |

---

#### 2.12.1 enum class Option

| Value | Description |
|---|---|
| Exposure, AutoExposure | Exposure time and auto exposure. Through [IExposureControl](#2415-class-iexposurecontrol) |
| WhiteBalance, AutoWhiteBalance | White balance and auto white balance. Through [IWhiteBalanceControl](#2418-class-iwhitebalancecontrol) |
| Gain, LaserPower, DepthUnits, VisualPreset, EmitterEnabled | Gain, laser power, depth units, visual preset, emitter |

---

#### 2.12.2 struct OptionRange

| Type | Member | Description |
|---|---|---|
| float | min, max, step, def | Minimum, maximum, step, and the camera's own default |

---

#### 2.12.3 enum class SensorType

| Value | Description |
|---|---|
| Any | Any sensor |
| Color, Depth | Color or depth stream |
| RawStereo | Left and right pair |

---

#### 2.12.4 struct DeviceInfo

One camera, as [Context](#2113-class-context)::queryDevices() lists it.

| Type | Member | Description |
|---|---|---|
| std::string | name | Name for a list |
| std::string | serial_number | Serial number |
| std::string | firmware_version | Firmware version |
| std::string | connection_type | Link, such as "USB 3.0" or "GMSL2" |
| uint16_t | vid, pid | USB vendor and product ID |
| std::string | physical_port | Where the camera is attached: the USB port, such as "2-3", or the V4L2 node |

---

#### 2.12.5 toString

<pre><code>std::string_view toString(<a href="#2121-enum-class-option">Option</a> opt);</code></pre>

Returns the name of an option, such as "Exposure".

- **opt:** the option.

---

#### 2.12.6 class Sensor

One stream of a [Device](#2127-class-device). The color and depth sensors share one [IDepthCamera](#221-class-idepthcamera). The first sensor to open() opens the device,
and the last sensor to close() closes it.

##### getType

<pre><code>virtual <a href="#2123-enum-class-sensortype">SensorType</a> getType() const = 0;</code></pre>

Returns the kind of sensor.

##### getName

<pre><code>virtual std::string getName() const = 0;</code></pre>

Returns the sensor's name.

##### getStreamProfiles

<pre><code>virtual std::vector&lt;<a href="#2143-struct-streamprofile">StreamProfile</a>&gt; getStreamProfiles() const = 0;</code></pre>

Returns the profiles the sensor can open, taken from the camera's capture modes.

##### open

<pre><code>virtual <a href="#98-statushpp">Status</a> open(const <a href="#2143-struct-streamprofile">StreamProfile</a>&amp; profile) = 0;</code></pre>

Opens the sensor. If the device is closed, opens it with the size and frame rate of profile.

- **profile:** a profile from getStreamProfiles().
- **Returns:**
  - Ok: the sensor is open.
  - Any other code: the Status [IDepthCamera](#221-class-idepthcamera)::openDevice() returned while opening the device.

##### close

<pre><code>virtual void close() = 0;</code></pre>

Closes the sensor.

##### isOpen

<pre><code>virtual bool isOpen() const = 0;</code></pre>

Returns whether the sensor is open.

##### start

<pre><code>virtual <a href="#98-statushpp">Status</a> start(std::function&lt;void(<a href="#2131-class-streamframe">StreamFrame</a>)&gt; callback) = 0;</code></pre>

Calls callback with each frame until stop().

- **callback:** called with each frame.
- **Returns:** InvalidParam when the sensor is not open.
- **Thread:** callback runs on an internal thread.

##### stop

<pre><code>virtual <a href="#98-statushpp">Status</a> stop() = 0;</code></pre>

Stops calling the start() callback.

##### isStreaming

<pre><code>virtual bool isStreaming() const = 0;</code></pre>

Returns whether the sensor is streaming.

##### setErrorCallback

<pre><code>using ErrorCallback = std::function&lt;void(const <a href="#98-statushpp">Status</a>&amp;)&gt;;
virtual void setErrorCallback(ErrorCallback);</code></pre>

Sets the callback for streaming failures, such as a lost camera or no frames. A failure happens on the
internal thread and is reported to the callback, once per failure.

##### getLastStatus

<pre><code>virtual <a href="#98-statushpp">Status</a> getLastStatus() const;</code></pre>

Returns the latest streaming failure, or Ok after a frame arrived again.

##### supportsOption

<pre><code>virtual bool supportsOption(<a href="#2121-enum-class-option">Option</a> option) const = 0;</code></pre>

Returns whether the camera has the option.

- **option:** the option.

##### getOption

<pre><code>virtual <a href="#98-statushpp">Result</a>&lt;float&gt; getOption(<a href="#2121-enum-class-option">Option</a> option) const = 0;</code></pre>

Reads an option. An on/off option reads 0 or 1.

- **option:** the option.
- **Returns:**
  - float: the option value.
  - NotSupported: the camera does not have the option, or the value cannot be read.

##### setOption

<pre><code>virtual <a href="#98-statushpp">Status</a> setOption(<a href="#2121-enum-class-option">Option</a> option, float value) = 0;</code></pre>

Changes an option.

- **option:** the option.
- **value:** the value. 0 or 1 for an on/off option.
- **Returns:** NotSupported for an option the camera does not have.

##### getOptionRange

<pre><code>virtual <a href="#98-statushpp">Result</a>&lt;<a href="#2122-struct-optionrange">OptionRange</a>&gt; getOptionRange(<a href="#2121-enum-class-option">Option</a> option) const = 0;</code></pre>

Returns the range of an option.

- **option:** the option.
- **Returns:**
  - OptionRange: the range of the option.
  - NotSupported: the camera does not have the option, or the range cannot be read.

---

#### 2.12.7 class Device

A camera and its [Sensor](#2126-class-sensor)s.

| Function | Description |
|---|---|
| virtual [DeviceInfo](#2124-struct-deviceinfo) getInfo() const | The camera |
| virtual std::vector&lt;std::shared_ptr&lt;[Sensor](#2126-class-sensor)&gt;&gt; getSensors() const | The color and depth sensors |
| virtual std::shared_ptr&lt;[Sensor](#2126-class-sensor)&gt; getSensor([SensorType](#2123-enum-class-sensortype) type) const | The sensor of a type, or nullptr |
| virtual [Status](#98-statushpp) hardwareReset() | Closes the camera |

---

#### 2.12.8 createDeviceFromCamera

<pre><code>std::shared_ptr&lt;<a href="#2127-class-device">Device</a>&gt; createDeviceFromCamera(const <a href="#2124-struct-deviceinfo">DeviceInfo</a>&amp; info,
                                               std::shared_ptr&lt;<a href="#221-class-idepthcamera">IDepthCamera</a>&gt; cam);</code></pre>

Wraps a camera already created in a Device with a color and a depth sensor.

- **info:** what the Device reports in getInfo().
- **cam:** the camera to wrap.
- **Returns:** the Device, or nullptr when cam is null.

---

### 2.13 frame.hpp

The frames [Sensor](#2126-class-sensor) and [Pipeline](#2103-class-pipeline) deliver. Header only.

- A [Sensor](#2126-class-sensor) hands out StreamFrames, and [Pipeline](#2103-class-pipeline) returns FrameSets.
- A frame holds its pixels in an [ImageBuffer](#912-struct-imagebuffer).

| Item | Description |
|---|---|
| class [StreamFrame](#2131-class-streamframe) | One frame of one stream |
| class [DepthFrame](#2132-class-depthframe) | A depth frame |
| class [VideoFrame](#2133-class-videoframe) | A color frame |
| class [FrameSet](#2134-class-frameset) | Frames of one capture |

---

#### 2.13.1 class StreamFrame

An image with its profile, frame number, and time. The frame holds the memory its image points into, so it stays
valid while the frame is kept.

| Function | Description |
|---|---|
| bool isValid() const | True when it has an image |
| explicit operator bool() const | True when it has an image |
| [StreamType](#2141-enum-class-streamtype) type() const | Stream type |
| [StreamFormat](#2142-enum-class-streamformat) format() const | Pixel format |
| int width() const | Width |
| int height() const | Height |
| int strideBytes() const | Row stride in bytes |
| size_t sizeBytes() const | Image size in bytes: stride times height |
| const uint8_t* data() const | Pixels |
| uint64_t frameNumber() const | Frame number |
| uint64_t timestampUs() const | Capture time (µs) |
| const [StreamProfile](#2143-struct-streamprofile)&amp; profile() const | The stream profile |
| const [ImageBuffer](#912-struct-imagebuffer)&amp; buffer() const | The image |

---

#### 2.13.2 class DepthFrame

A [StreamFrame](#2131-class-streamframe) of the depth stream.

##### getDistance

<pre><code>float getDistance(int x, int y) const;</code></pre>

Returns the distance at a pixel.

- **x, y:** pixel position.
- **Returns:** the distance (m). 0 outside the image or for a format other than Z16.

---

#### 2.13.3 class VideoFrame

A [StreamFrame](#2131-class-streamframe) of the color stream.

##### bytesPerPixel

<pre><code>int bytesPerPixel() const;</code></pre>

3 for RGB8 and BGR8, 2 for YUYV, 1 for GRAY8.

---

#### 2.13.4 class FrameSet

The frames of one capture, such as color and depth.

| Function | Description |
|---|---|
| void addFrame([StreamFrame](#2131-class-streamframe) frame) | Adds a frame |
| bool empty() const | True when it has no frames |
| size_t size() const | Number of frames |
| [StreamFrame](#2131-class-streamframe) getFrame([StreamType](#2141-enum-class-streamtype) type) const | The frame of a stream, or an invalid frame |
| [DepthFrame](#2132-class-depthframe) getDepthFrame() const | The depth frame |
| [VideoFrame](#2133-class-videoframe) getColorFrame() const | The color frame |
| bool hasDepth() const | Whether it has a depth frame |
| bool hasColor() const | Whether it has a color frame |
| const std::vector&lt;[StreamFrame](#2131-class-streamframe)&gt;&amp; frames() const | All frames |

---

### 2.14 stream_profile.hpp

Describes a stream: its kind, format, size, and frame rate.

- [Sensor](#2126-class-sensor), [Config](#2101-class-config), [PipelineProfile](#2102-class-pipelineprofile), and
  [StreamFrame](#2131-class-streamframe) describe their streams with it.

| Item | Description |
|---|---|
| enum class [StreamType](#2141-enum-class-streamtype) | Kind of stream |
| enum class [StreamFormat](#2142-enum-class-streamformat) | Pixel format |
| struct [StreamProfile](#2143-struct-streamprofile) | One stream configuration |
| [toString](#2144-tostring) | Returns the name of a type or format |

---

#### 2.14.1 enum class StreamType

| Value | Description |
|---|---|
| Any | Any stream |
| Color, Depth | Color or depth |
| Left, Right | Left or right image |
| Infrared | Infrared image |

---

#### 2.14.2 enum class StreamFormat

| Value | Description |
|---|---|
| Any | Any format |
| Z16 | 16-bit depth (mm) |
| RGB8, BGR8 | 24-bit color |
| YUYV | YUV 4:2:2 packed |
| GRAY8 | 8-bit grayscale |
| DISP32F | 32-bit float disparity |

---

#### 2.14.3 struct StreamProfile

| Type | Member | Description |
|---|---|---|
| [StreamType](#2141-enum-class-streamtype) | type | Kind of stream |
| [StreamFormat](#2142-enum-class-streamformat) | format | Pixel format |
| int | width, height | Size |
| int | fps | Frame rate |
| int | index | Index |

| Function | Description |
|---|---|
| bool matches(const StreamProfile&amp; other) const | True when every item other sets is equal. Any and 0 in other match anything |

---

#### 2.14.4 toString

<pre><code>std::string_view toString(<a href="#2141-enum-class-streamtype">StreamType</a> type);
std::string_view toString(<a href="#2142-enum-class-streamformat">StreamFormat</a> format);</code></pre>

Returns the name, such as "Depth" or "Z16".

- **type, format:** the stream type or pixel format.

---

### 2.15 version.hpp

The version of the library loaded at run time, not the one the application was compiled against. Every string is
static and never null.

- The application shows the library version in its About information.

| Function | Description |
|---|---|
| const char* libraryVersion() | Version from git describe, such as "0.9.0" on the release_0.9.0 tag or "0.9.0+25.gc655689" 25 commits after it. ".dirty" is added for uncommitted changes. "unreleased+g&lt;hash&gt;" without a release tag, "unknown" without git history |
| const char* libraryReleaseVersion() | The release alone, such as "0.9.0". Empty without a release tag |
| const char* libraryCommit() | Short commit hash. Empty without git |
| const char* libraryCommitDate() | Commit date (YYYY-MM-DD). Empty without git |
| const char* libraryBuildType() | Build configuration, such as Release or Debug. Empty when none was set |

---

### 2.16 isp_config_io.hpp

Writes an [IspConfig](#97-isp_confighpp) as a YAML file, and reads one from a YAML or JSON file.

- It brings the ISP config file reader and writer of the Nexell SW ISP (libnexell_swisp) into namespace cndcam.
- Only in a build with the Nexell SW ISP (a Jetson with `libnexell-swisp` installed), where `CNDCAM_WITH_SWISP` in `cndcam/build_config.hpp` is 1. Code that also builds elsewhere puts its uses under `#if CNDCAM_WITH_SWISP`.

#### 2.16.1 readIspConfig

<pre><code>bool readIspConfig(const std::string&amp; path, <a href="#97-isp_confighpp">IspConfig</a>&amp; config, std::string&amp; error);</code></pre>

Reads path over config. A key the file leaves out keeps the value config already has, so start from
defaultOpenParams().isp or from the running configuration.

On failure config is left untouched.

- **path:** the YAML or JSON file.
- **config:** the configuration to read into.
- **error:** on failure, receives a message describing the cause, including the file and the key.
- **Returns:** false when the file is missing or cannot be parsed, has no isp_config
  root, has an unknown key, or has a value of the wrong kind.

---

#### 2.16.2 writeIspConfig

<pre><code>bool writeIspConfig(const std::string&amp; path, const <a href="#97-isp_confighpp">IspConfig</a>&amp; config, std::string&amp; error);</code></pre>

Writes every field of config to path.

- **path:** the file to write.
- **config:** the configuration to write.
- **error:** on failure, receives a message describing the cause.
- **Returns:** false on failure.

## 3. cndcam_calibstore

Reads and writes the calibration stored on a camera module. Linux only.

| Package | Target | Header directory |
|---|---|---|
| cndcam_calibstore | cndcam::calibstore | src/cndcam_calibstore/include/cndcam/ |

Call relationships of this module:

<p align="center"><img src="images/api_reference/api_module_calibstore.png" alt="cndcam_calibstore" width="1638"></p>

- The application reads calibration through [ICalibStore](#316-class-icalibstore), from the CND flash with an
  [Esp876FlashStore](#317-class-esp876flashstore) or from the CNS EEPROM with a
  [GmslEepromStore](#318-class-gmsleepromstore).
- cndcam_imageviewer reads the document and stores a correction with GmslEepromStore in its Calibration tab.
- Esp876FlashStore reads the CND flash through cndcam_depthcam.
- GmslEepromStore reaches the EEPROM through [CalibEeprom](#324-class-calibeeprom), and parses the document and
  stores a correction through cndcam_rectify.

### 3.1 calib_store.hpp

Reads and writes the calibration stored in a camera module.

- The application and cndcam_imageviewer read calibration with these classes, and cndcam_imageviewer stores a correction in its
  Calibration tab.
- It reads the CND flash through [device_calibration.hpp](#28-device_calibrationhpp) and the CNS EEPROM through
  [CalibEeprom](#324-class-calibeeprom).
- It parses the document and stores a correction with [rectify_params.hpp](#41-rectify_paramshpp) and
  [rectify_correction.hpp](#43-rectify_correctionhpp) of cndcam_rectify.

| Model | Storage | Read | Write |
|---|---|---|---|
| CND100, CND110 | Flash of the camera chip, one calibration per output resolution | Yes | - |
| CNS100, CNS101 | EEPROM of the camera module, one calibration document | Yes | Yes |

| Item | Description |
|---|---|
| enum class [CalibStorage](#311-enum-class-calibstorage) | Kind of storage |
| [toString](#312-tostring) | Name of a storage kind |
| [calibStorageOf](#313-calibstorageof) | Where a model keeps its calibration |
| struct [CalibModeRequest](#314-struct-calibmoderequest) | The mode a calibration is wanted for |
| struct [CalibFileImage](#315-struct-calibfileimage) | One stored file as it is |
| class [ICalibStore](#316-class-icalibstore) | Interface over the storage kinds |
| class [Esp876FlashStore](#317-class-esp876flashstore) | Flash of a CND camera |
| class [GmslEepromStore](#318-class-gmsleepromstore) | EEPROM of a CNS camera |
| struct [CalibStoreTarget](#319-struct-calibstoretarget) | Which device to open |
| [openCalibStore](#3110-opencalibstore) | Opens the storage of a model |
| [createCalibStore](#3111-createcalibstore) | openCalibStore() with a Status |

---

#### 3.1.1 enum class CalibStorage

Kind of storage.

| Value | Description |
|---|---|
| Esp876Flash | Flash of a CND camera |
| GmslEeprom | EEPROM of a CNS camera |

---

#### 3.1.2 toString

<pre><code>const char* toString(<a href="#311-enum-class-calibstorage">CalibStorage</a> storage);</code></pre>

Returns the name of a storage kind.

- **storage:** the storage kind.

---

#### 3.1.3 calibStorageOf

<pre><code><a href="#311-enum-class-calibstorage">CalibStorage</a> calibStorageOf(<a href="#921-enum-class-devicemodel-devicefamily">DeviceModel</a> model);</code></pre>

Returns where a model keeps its calibration.

- **model:** the camera model.

---

#### 3.1.4 struct CalibModeRequest

The mode a calibration is wanted for.

| Type | Member | Description |
|---|---|---|
| int | width, height | Rectified size of one image |
| int | sensor_mode | CNS only: the driver's sensor_mode. Needed when several modes share a size. -1 when not known |

---

#### 3.1.5 struct CalibFileImage

One file as the storage holds it.

| Type | Member | Description |
|---|---|---|
| std::string | name | File name, such as "slot0_log.bin" or "eeprom_left.bin" |
| std::vector&lt;std::uint8_t&gt; | bytes | Contents |

---

#### 3.1.6 class ICalibStore

Interface over the storage kinds: the calibration for a mode, and the stored bytes for a backup.

##### storage

<pre><code>virtual <a href="#311-enum-class-calibstorage">CalibStorage</a> storage() const = 0;</code></pre>

Returns the kind of storage.

##### location

<pre><code>virtual std::string location() const = 0;</code></pre>

Returns the node or file being read, for messages.

##### serial

<pre><code>virtual std::string serial() const = 0;</code></pre>

Returns the module serial as the module states it, or an empty string.

##### rectifyParamsFor

<pre><code>virtual bool rectifyParamsFor(const <a href="#314-struct-calibmoderequest">CalibModeRequest</a>&amp; mode, <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out,
                              std::string&amp; error) = 0;</code></pre>

Returns the rectification parameters for one mode. There is no nearest match.

- **mode:** the mode the camera opens.
- **out:** receives the rectification parameters.
- **error:** on failure, receives a message describing the cause.
- **Returns:** false when the module holds none made for this mode.

##### readFiles

<pre><code>virtual bool readFiles(std::vector&lt;<a href="#315-struct-calibfileimage">CalibFileImage</a>&gt;&amp; out, std::string&amp; error) = 0;</code></pre>

Returns every calibration file the storage holds, unchanged. Take this backup before anything is written.

- **out:** receives the files.
- **error:** on failure, receives a message describing the cause.

##### loadRectifyParams

<pre><code><a href="#98-statushpp">Status</a> loadRectifyParams(const <a href="#314-struct-calibmoderequest">CalibModeRequest</a>&amp; mode, <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out);</code></pre>

Does what rectifyParamsFor() does, and returns a Status.

- **mode, out:** same as rectifyParamsFor().

##### loadFiles

<pre><code><a href="#98-statushpp">Status</a> loadFiles(std::vector&lt;<a href="#315-struct-calibfileimage">CalibFileImage</a>&gt;&amp; out);</code></pre>

Does what readFiles() does, and returns a Status.

- **out:** same as readFiles().

---

#### 3.1.7 class Esp876FlashStore

The flash of a CND camera: one calibration slot per output resolution, each a separate solve. Read only.
Implements [ICalibStore](#316-class-icalibstore).

##### available

<pre><code>static bool available();</code></pre>

Returns false when this build cannot read the flash. open() then fails too.

##### open

<pre><code>bool open(const std::string&amp; video_path, std::string&amp; error,
          const std::string&amp; serial = std::string());</code></pre>

Opens a camera.

- **video_path:** the camera's control node. Empty: the first camera, or the first whose USB serial contains
  serial.
- **error:** on failure, receives a message describing the cause.
- **serial:** part of the USB serial, used when video_path is empty.

##### slots

<pre><code>const std::vector&lt;int&gt;&amp; slots() const;</code></pre>

Returns the slots the camera holds, in order, one per output resolution.

##### readSlot

<pre><code>bool readSlot(int slot, <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out, std::string&amp; error);</code></pre>

Reads one slot's calibration.

- **slot:** slot number, from slots().
- **out:** receives the calibration.
- **error:** on failure, receives a message describing the cause.

##### readSlotFiles

<pre><code>bool readSlotFiles(int slot, <a href="#289-struct-esp876slotfiles">Esp876SlotFiles</a>&amp; out, std::string&amp; error);</code></pre>

Reads one slot's files as stored.

- **slot:** slot number, from slots().
- **out:** receives the files.
- **error:** on failure, receives a message describing the cause.

##### openStore

<pre><code><a href="#98-statushpp">Status</a> openStore(const std::string&amp; video_path, const std::string&amp; serial = std::string());</code></pre>

Does what open() does, and returns a Status.

- **video_path, serial:** same as open().

##### loadSlot

<pre><code><a href="#98-statushpp">Status</a> loadSlot(int slot, <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out);</code></pre>

Does what readSlot() does, and returns a Status.

- **slot, out:** same as readSlot().

##### loadSlotFiles

<pre><code><a href="#98-statushpp">Status</a> loadSlotFiles(int slot, <a href="#289-struct-esp876slotfiles">Esp876SlotFiles</a>&amp; out);</code></pre>

Does what readSlotFiles() does, and returns a Status.

- **slot, out:** same as readSlotFiles().

##### rectifyParamsFor

Finds the slot by size. [CalibModeRequest](#314-struct-calibmoderequest)::sensor_mode is not used. Other members are as in [ICalibStore](#316-class-icalibstore).

---

#### 3.1.8 class GmslEepromStore

The EEPROM of a CNS camera: one calibration document stored verbatim. Read and written. Implements
[ICalibStore](#316-class-icalibstore).

##### open

<pre><code>bool open(<a href="#321-enum-class-cameraside">CameraSide</a> side, std::string&amp; error, const std::string&amp; path = std::string());</code></pre>

Opens the EEPROM of one side.

- **side:** the side holding the calibration. A module has one calibration EEPROM, opened with Left.
- **error:** on failure, receives a message describing the cause.
- **path:** a file read in place of the EEPROM. Empty: the EEPROM itself.

##### part

<pre><code><a href="#324-class-calibeeprom">CalibEeprom</a>&amp; part();
const <a href="#324-class-calibeeprom">CalibEeprom</a>&amp; part() const;</code></pre>

Returns the EEPROM access used for header info, erase, and raw bytes.

##### readDocument

<pre><code>bool readDocument(std::string&amp; text, <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; calibration, std::string&amp; error);</code></pre>

Returns the stored document as text and parsed.

- **text:** receives the document text.
- **calibration:** receives the parsed calibration.
- **error:** on failure, receives a message describing the cause.

##### writeDocument

<pre><code>bool writeDocument(const std::string&amp; text, const std::string&amp; serial, std::string&amp; error);</code></pre>

Stores a calibration document. Text that does not parse as a calibration is refused.

- **text:** the calibration document.
- **serial:** goes into the container header.
- **error:** on failure, receives a message describing the cause.

##### replaceDocument

<pre><code>bool replaceDocument(const std::string&amp; text, const std::string&amp; serial,
                     const std::string&amp; backup_path, std::string&amp; error);</code></pre>

writeDocument() over a stored document, keeping the old one in backup_path first.

- **text:** the calibration document.
- **serial:** goes into the container header.
- **backup_path:** file that receives the old document.
- **error:** on failure, receives a message describing the cause.

##### storeCorrection

<pre><code>bool storeCorrection(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; absolute, <a href="#435-enum-class-correctionstorage">CorrectionStorage</a> how,
                     const <a href="#939-struct-calibrationcorrection">CalibrationCorrection</a>&amp; meta, const std::string&amp; backup_path,
                     std::string&amp; error, const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>* measured_on = nullptr);</code></pre>

Stores a recalibration result into the stored document: storeRectifyCorrection() on what is stored, then
replaceDocument().

- **absolute:** the correction relative to the solve as measured, as [RecalibrationStatus](#447-struct-recalibrationstatus)::absolute.
- **how:** a correction block, or folded into R2.
- **meta:** provenance of the correction.
- **backup_path:** file that receives the old document.
- **error:** on failure, receives a message describing the cause.
- **measured_on:** the rectification the correction was measured against. The document is refused unless one
  of its modes is that rectification.

##### openStore

<pre><code><a href="#98-statushpp">Status</a> openStore(<a href="#321-enum-class-cameraside">CameraSide</a> side, const std::string&amp; path = std::string());</code></pre>

Does what open() does, and returns a Status.

- **side, path:** same as open().

##### loadDocument

<pre><code><a href="#98-statushpp">Status</a> loadDocument(std::string&amp; text, <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; calibration);</code></pre>

Does what readDocument() does, and returns a Status.

- **text, calibration:** same as readDocument().

##### saveDocument

<pre><code><a href="#98-statushpp">Status</a> saveDocument(const std::string&amp; text, const std::string&amp; serial);</code></pre>

Does what writeDocument() does, and returns a Status.

- **text, serial:** same as writeDocument().

##### replaceStoredDocument

<pre><code><a href="#98-statushpp">Status</a> replaceStoredDocument(const std::string&amp; text, const std::string&amp; serial,
                             const std::string&amp; backup_path);</code></pre>

Does what replaceDocument() does, and returns a Status.

- **text, serial, backup_path:** same as replaceDocument().

##### saveCorrection

<pre><code><a href="#98-statushpp">Status</a> saveCorrection(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; absolute, <a href="#435-enum-class-correctionstorage">CorrectionStorage</a> how,
                      const <a href="#939-struct-calibrationcorrection">CalibrationCorrection</a>&amp; meta, const std::string&amp; backup_path,
                      const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>* measured_on = nullptr);</code></pre>

Does what storeCorrection() does, and returns a Status.

- **absolute, how, meta, backup_path, measured_on:** same as storeCorrection().

##### rectifyParamsFor

<pre><code>bool rectifyParamsFor(const <a href="#314-struct-calibmoderequest">CalibModeRequest</a>&amp; mode, <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out,
                      std::string&amp; error) override;</code></pre>

As in [ICalibStore](#316-class-icalibstore).

- **mode, out, error:** as in [ICalibStore](#316-class-icalibstore).

##### readFiles

<pre><code>bool readFiles(std::vector&lt;<a href="#315-struct-calibfileimage">CalibFileImage</a>&gt;&amp; out, std::string&amp; error) override;</code></pre>

As in [ICalibStore](#316-class-icalibstore). Returns the header page and the stored payload as one image.

- **out, error:** as in [ICalibStore](#316-class-icalibstore).

##### storage

<pre><code><a href="#311-enum-class-calibstorage">CalibStorage</a> storage() const override;</code></pre>

As in [ICalibStore](#316-class-icalibstore).

##### location

<pre><code>std::string location() const override;</code></pre>

As in [ICalibStore](#316-class-icalibstore).

##### serial

<pre><code>std::string serial() const override;</code></pre>

As in [ICalibStore](#316-class-icalibstore).

---

#### 3.1.9 struct CalibStoreTarget

Which device openCalibStore() opens. Only the fields of the model's storage are read.

| Type | Member | Description |
|---|---|---|
| std::string | video_path | CND: the control node. Empty for the first |
| std::string | serial | CND: picks one of several cameras |
| [CameraSide](#321-enum-class-cameraside) | side | CNS: the side holding the calibration. Left by default |
| std::string | eeprom_path | CNS: a file read in place of the EEPROM |

---

#### 3.1.10 openCalibStore

<pre><code>std::unique_ptr&lt;<a href="#316-class-icalibstore">ICalibStore</a>&gt; openCalibStore(<a href="#921-enum-class-devicemodel-devicefamily">DeviceModel</a> model, const <a href="#319-struct-calibstoretarget">CalibStoreTarget</a>&amp; target,
                                            std::string&amp; error);</code></pre>

Opens the storage the model keeps its calibration in. It creates Esp876FlashStore for a CND model or
GmslEepromStore for a CNS model and returns it as the ICalibStore pointer.

- **model:** the camera model.
- **target:** which device to open. {} opens the first one.
- **error:** on failure, receives a message describing the cause.
- **Returns:** the store, or nullptr on failure.

##### Example

Continues the [2.3.1](#231-class-istereorawsource) example: mode.

```cpp
std::string error;
auto store = cndcam::openCalibStore(cndcam::DeviceModel::CNS101, {}, error);
cndcam::StereoRectifyParams rp;
if (!store || !store->rectifyParamsFor({1920, 1080, mode ? mode->index : -1}, rp, error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
}
```

---

#### 3.1.11 createCalibStore

<pre><code><a href="#98-statushpp">Status</a> createCalibStore(<a href="#921-enum-class-devicemodel-devicefamily">DeviceModel</a> model, const <a href="#319-struct-calibstoretarget">CalibStoreTarget</a>&amp; target,
                        std::unique_ptr&lt;<a href="#316-class-icalibstore">ICalibStore</a>&gt;&amp; out);</code></pre>

Does what openCalibStore() does, and returns a Status.

- **model, target:** same as openCalibStore().
- **out:** receives the store. Null on failure.

### 3.2 calib_eeprom.hpp

The calibration document in the EEPROM of a CNS camera module. Stores and returns the document text unchanged;
reading it as a calibration is in [4.1](#41-rectify_paramshpp).

- [GmslEepromStore](#318-class-gmsleepromstore) reads and writes the document through it, and the application reads
  the serial of each CNS module with it.
- It reaches the EEPROM over sysfs nvmem or debugfs of the s5k3lu sensor driver.

| Item | Description |
|---|---|
| enum class [CameraSide](#321-enum-class-cameraside) | Left or right module |
| [toString](#322-tostring) | Name of a side |
| struct [CalibEepromInfo](#323-struct-calibeeprominfo) | What the EEPROM header says |
| class [CalibEeprom](#324-class-calibeeprom) | Access to the EEPROM |

---

#### 3.2.1 enum class CameraSide

| Value | Description |
|---|---|
| Left | Left module |
| Right | Right module |

---

#### 3.2.2 toString

<pre><code>const char* toString(<a href="#321-enum-class-cameraside">CameraSide</a> side);</code></pre>

Returns the name of a side.

- **side:** the module side.

---

#### 3.2.3 struct CalibEepromInfo

What the EEPROM header says.

| Type | Member | Description |
|---|---|---|
| bool | valid | False when the EEPROM is blank or its contents cannot be trusted |
| std::string | reason | Why valid is false |
| std::uint16_t | version | Container version |
| bool | compressed | Payload is compressed |
| std::uint32_t | length | Payload bytes as stored |
| std::uint32_t | ulen | Text length once uncompressed |
| std::uint32_t | crc | CRC32 of the payload |
| std::uint8_t | side | 0: left, 1: right |
| std::string | serial | Module serial |

---

#### 3.2.4 class CalibEeprom

Access to the EEPROM: finding it, and the container that makes the stored bytes trustworthy.

| Constant | Value | Description |
|---|---|---|
| kUsableBytes | 8192 | Usable bytes. Every access stays within it |
| kPageBytes | 64 | Page size |
| kHeaderSize | 64 | Container header size |
| kPayloadMax | 8128 | Largest payload |
| kSerialLen | 24 | Serial field length |

##### open

<pre><code>bool open(<a href="#321-enum-class-cameraside">CameraSide</a> side, std::string&amp; error);
bool open(<a href="#321-enum-class-cameraside">CameraSide</a> side, const std::string&amp; path, std::string&amp; error);</code></pre>

Finds the EEPROM of one side and checks it can be opened.

- **side:** the module to open.
- **error:** on failure, receives a message describing the cause.
- **path:** a file of kUsableBytes read in place of the EEPROM. Empty: the EEPROM itself. The file is never created.
- **Returns:** false when there is none.

##### isOpen

<pre><code>bool isOpen() const;</code></pre>

Returns whether the EEPROM is open.

##### side

<pre><code><a href="#321-enum-class-cameraside">CameraSide</a> side() const;</code></pre>

Returns the side opened.

##### path

<pre><code>const std::string&amp; path() const;</code></pre>

Returns the node or file in use.

##### viaNvmem

<pre><code>bool viaNvmem() const;</code></pre>

Returns whether the EEPROM is reached through nvmem.

##### write

<pre><code>bool write(const std::string&amp; text, const std::string&amp; serial, std::string&amp; error);</code></pre>

Stores text. A write that fails part way leaves no valid header.

- **text:** the text to store.
- **serial:** goes into the container header.
- **error:** on failure, receives a message describing the cause.

##### replace

<pre><code>bool replace(const std::string&amp; text, const std::string&amp; serial, const std::string&amp; backup_path,
             std::string&amp; error);</code></pre>

write() over what is stored, keeping the stored text in backup_path first. The EEPROM is not touched if the
backup fails.

Use write() for a blank EEPROM.

- **text:** the text to store.
- **serial:** goes into the container header.
- **backup_path:** file that receives the stored text.
- **error:** on failure, receives a message describing the cause.
- **Returns:** false for an EEPROM holding nothing valid.

##### read

<pre><code>bool read(std::string&amp; text, std::string&amp; error) const;</code></pre>

Returns the stored text.

- **text:** receives the stored text.
- **error:** on failure, receives a message describing the cause.
- **Returns:** false when the EEPROM is blank, the header is wrong, or the CRC does not match.

##### info

<pre><code>bool info(<a href="#323-struct-calibeeprominfo">CalibEepromInfo</a>&amp; out) const;</code></pre>

Reads the header only.

- **out:** receives the header. A blank EEPROM is reported here, not as a failure.

##### erase

<pre><code>bool erase(std::string&amp; error);</code></pre>

Fills the usable area with 0xFF and verifies it.

- **error:** on failure, receives a message describing the cause.

##### readHeaderBytes

<pre><code>bool readHeaderBytes(std::uint8_t* dst, std::string&amp; error) const;</code></pre>

Returns the header bytes as stored, without interpretation or a CRC check.

- **dst:** receives kHeaderSize bytes.
- **error:** on failure, receives a message describing the cause.

##### readPayloadBytes

<pre><code>bool readPayloadBytes(std::uint8_t* dst, std::size_t len, std::string&amp; error) const;</code></pre>

Returns the payload bytes as stored, without interpretation or a CRC check.

- **dst:** receives the bytes.
- **len:** number of bytes, up to kPayloadMax.
- **error:** on failure, receives a message describing the cause.

##### openEeprom

<pre><code><a href="#98-statushpp">Status</a> openEeprom(<a href="#321-enum-class-cameraside">CameraSide</a> side, const std::string&amp; path = std::string());</code></pre>

Does what open() does, and returns a Status.

- **side, path:** same as open().

##### writeText

<pre><code><a href="#98-statushpp">Status</a> writeText(const std::string&amp; text, const std::string&amp; serial);</code></pre>

Does what write() does, and returns a Status.

- **text, serial:** same as write().

##### replaceText

<pre><code><a href="#98-statushpp">Status</a> replaceText(const std::string&amp; text, const std::string&amp; serial, const std::string&amp; backup_path);</code></pre>

Does what replace() does, and returns a Status.

- **text, serial, backup_path:** same as replace().

##### readText

<pre><code><a href="#98-statushpp">Status</a> readText(std::string&amp; text) const;</code></pre>

Does what read() does, and returns a Status.

- **text:** same as read().

##### eraseEeprom

<pre><code><a href="#98-statushpp">Status</a> eraseEeprom();</code></pre>

Does what erase() does, and returns a Status.

### 3.3 calib_status.hpp

How the Status forms of calib_store.hpp and calib_eeprom.hpp choose their [StatusCode](#98-statushpp). Both headers
include it. Its functions are in cndcam::detail; an application does not call them.

The code comes from the reason text of the bool form, checked in this order without regard to case:

| Reason contains | StatusCode |
|---|---|
| "permission denied" | PermissionDenied |
| "busy" | DeviceBusy |
| "no such file", "no such device" | DeviceNotFound |
| "layout module" | NotSupported |
| "not open" (the whole message), "no eeprom open" | InvalidParam |
| "crc", "magic", "blank", "not a calibration" | CalibError |
| anything else | The call's own code: DeviceNotFound for opening, CalibError for reading calibration, IoError for writing, erasing, and loadFiles() |

A failure that gave no reason still fails, with the message "failed (no reason given)".

## 4. cndcam_rectify

Lens distortion correction, stereo rectification, calibration files, and recalibration.

| Package | Target | Header directory |
|---|---|---|
| cndcam_rectify | cndcam::rectify | src/cndcam_rectify/include/cndcam/ |

Call relationships of this module:

<p align="center"><img src="images/api_reference/api_module_rectify.png" alt="cndcam_rectify" width="2173"></p>

- The application loads a calibration with rectify_params.hpp, rectifies stereo pairs with a
  [Rectifier](#423-class-rectifier) or undistorts images with an [Undistorter](#421-class-undistorter), and applies a
  correction.
- cndcam_calcdepth rectifies stereo pairs with Rectifier and publishes its rectification as a
  [LiveRectification](#451-class-liverectification).
- cndcam_imageviewer finds that LiveRectification and measures a correction with a
  [RecalibrationSession](#449-class-recalibrationsession), which runs a [Recalibrator](#4310-class-recalibrator).
- cndcam_calibstore parses the calibration document and stores corrections in it.

### 4.1 rectify_params.hpp

Reading and writing calibration files, and selecting the mode a camera opens. The file format is defined in
[CALIBRATION_FORMAT.md](CALIBRATION_FORMAT.md).

- The application loads a calibration and selects a mode with these functions.
- cndcam_imageviewer and the [GmslEepromStore](#318-class-gmsleepromstore) of cndcam_calibstore load and save
  calibrations with these functions.
- It applies a stored correction with [rectify_correction.hpp](#43-rectify_correctionhpp) when it builds a mode.

| Item | Description |
|---|---|
| [loadStereoCalibrationYaml](#411-loadstereocalibrationyaml) | Reads a calibration file |
| [parseStereoCalibrationYaml](#412-parsestereocalibrationyaml) | Reads a calibration document in memory |
| [saveStereoCalibrationYaml](#413-savestereocalibrationyaml) | Writes a calibration file |
| [emitStereoCalibrationYaml](#414-emitstereocalibrationyaml) | Writes a calibration document to a string |
| [validateStereoCalibration](#415-validatestereocalibration) | Checks a calibration against the format's rules |
| struct [CalibrationModeQuery](#416-struct-calibrationmodequery) | Which mode to open |
| [kNoCalibrationMode](#417-knocalibrationmode-kambiguouscalibrationmode), [kAmbiguousCalibrationMode](#417-knocalibrationmode-kambiguouscalibrationmode) | Results of findCalibrationMode() |
| [findCalibrationMode](#418-findcalibrationmode) | Finds the mode matching a query |
| [expandCalibrationMode](#419-expandcalibrationmode) | Expands a mode into rectification parameters |
| [selectStereoRectifyParams](#4110-selectstereorectifyparams) | Finds and expands the matching mode |
| [findCalibrationModeOf](#4111-findcalibrationmodeof) | Finds the mode that expands to given parameters |
| [describeCalibrationModes](#4112-describecalibrationmodes) | The modes as text |
| [toString](#4113-tostring) | Name of a distortion model |
| [parseDistortionModel](#4114-parsedistortionmodel) | Distortion model from its name |

Where the rectification parameters of one mode come from:

<p align="center"><img src="images/api_reference/api_flow_calibration.png" alt="Calibration selection" width="1000"></p>

- [StereoCalibration](#9310-struct-stereocalibration): a whole calibration file. It holds one solve in full-sensor
  coordinates and a mode (sensor mode, crop window, rectified size) for each resolution the camera opens.
- [StereoRectifyParams](#9311-struct-stereorectifyparams): one mode expanded for rectification. The solve is moved to
  the crop window and the stored correction is applied, giving K, R1, R2, P1, P2, and Q for that mode.

Read from left to right. Each arrow is labeled with the function that makes the conversion.

1. Read a YAML file on the host with [loadStereoCalibrationYaml()](#411-loadstereocalibrationyaml) to get a
   StereoCalibration, then expand the mode the camera opened with [selectStereoRectifyParams()](#4110-selectstereorectifyparams).
2. Read the document in a CNS camera module's EEPROM with [GmslEepromStore](#318-class-gmsleepromstore)::readDocument()
   to get a StereoCalibration. The rest is the same as 1.
3. Get one mode directly with [ICalibStore](#316-class-icalibstore)::rectifyParamsFor(). A CND camera stores a slot per
   resolution, so it uses only this way.

---

#### 4.1.1 loadStereoCalibrationYaml

<pre><code>bool loadStereoCalibrationYaml(const std::string&amp; path, <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; out,
                               std::string* why = nullptr);</code></pre>

Reads a calibration file.

On failure out is left unchanged.

- **path:** the calibration file.
- **out:** receives the calibration.
- **why:** the reason on failure. nullptr discards it.
- **Returns:** false when the document breaks the format.

---

#### 4.1.2 parseStereoCalibrationYaml

<pre><code>bool parseStereoCalibrationYaml(const std::string&amp; text, <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; out,
                                std::string* why = nullptr);</code></pre>

Reads a calibration document held in memory, such as the text read from an EEPROM.

- **text:** the calibration document.
- **out:** receives the calibration.
- **why:** the reason on failure. nullptr discards it.
- **Returns:** false when the document breaks the format.

---

#### 4.1.3 saveStereoCalibrationYaml

<pre><code>bool saveStereoCalibrationYaml(const std::string&amp; path, const <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; cal,
                               std::string* why = nullptr);</code></pre>

Writes a calibration file. A calibration that would not load back is refused.

- **path:** the file to write.
- **cal:** the calibration.
- **why:** the reason on failure. nullptr discards it.

---

#### 4.1.4 emitStereoCalibrationYaml

<pre><code>std::string emitStereoCalibrationYaml(const <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; cal, std::string* why = nullptr);</code></pre>

Writes a calibration document to a string.

- **cal:** the calibration.
- **why:** the reason on failure. nullptr discards it.
- **Returns:** the text, or an empty string when the calibration would not load back.

---

#### 4.1.5 validateStereoCalibration

<pre><code>bool validateStereoCalibration(const <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; cal, std::string* why = nullptr);</code></pre>

Checks a calibration in memory against the format's rules.

- **cal:** the calibration.
- **why:** the reason on failure. nullptr discards it.
- **Returns:** false when it breaks a rule.

---

#### 4.1.6 struct CalibrationModeQuery

Which mode to open. A field left at -1 or 0 matches anything.

| Type | Member | Description |
|---|---|---|
| int | sensor_mode | Driver sensor_mode. -1: any |
| int | read_x, read_y | Origin of the sensor read window. -1: any |
| int | read_w, read_h | Size of the sensor read window. 0: any |
| int | out_w, out_h | Rectified size. 0: any |

---

#### 4.1.7 kNoCalibrationMode, kAmbiguousCalibrationMode

<pre><code>constexpr int kNoCalibrationMode = -1;
constexpr int kAmbiguousCalibrationMode = -2;</code></pre>

Results of findCalibrationMode() when no mode or more than one mode matches.

---

#### 4.1.8 findCalibrationMode

<pre><code>int findCalibrationMode(const <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; cal, const <a href="#416-struct-calibrationmodequery">CalibrationModeQuery</a>&amp; query);</code></pre>

Finds the one mode matching query. There is no nearest match.

- **cal:** the calibration.
- **query:** the mode the camera opens.
- **Returns:**
  - mode index: exactly one mode matches query.
  - [kNoCalibrationMode](#417-knocalibrationmode-kambiguouscalibrationmode): no mode matches.
  - [kAmbiguousCalibrationMode](#417-knocalibrationmode-kambiguouscalibrationmode): two or more modes match.

---

#### 4.1.9 expandCalibrationMode

<pre><code>bool expandCalibrationMode(const <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; cal, std::size_t index, <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out);</code></pre>

Expands a mode into rectification parameters: K moved by the read window, and P1, P2, Q built from the
mode's rectified frame.

- **cal:** the calibration.
- **index:** mode index, such as from findCalibrationMode().
- **out:** receives the rectification parameters.

---

#### 4.1.10 selectStereoRectifyParams

<pre><code>bool selectStereoRectifyParams(const <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; cal, const <a href="#416-struct-calibrationmodequery">CalibrationModeQuery</a>&amp; query,
                               <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; out, std::string* why = nullptr);</code></pre>

findCalibrationMode() and expandCalibrationMode() together.

- **cal:** the calibration.
- **query:** the mode the camera opens.
- **out:** receives the rectification parameters.
- **why:** on failure, the reason and the modes the file holds.

##### Example

Continues the [2.3.1](#231-class-istereorawsource) example: mode.

```cpp
cndcam::StereoCalibration cal;
cndcam::StereoRectifyParams rp;
std::string why;
cndcam::CalibrationModeQuery q;
q.sensor_mode = mode ? mode->index : -1;
q.out_w = 1920;
q.out_h = 1080;
if (!cndcam::loadStereoCalibrationYaml("calib.yaml", cal, &why) ||
    !cndcam::selectStereoRectifyParams(cal, q, rp, &why)) {
    std::fprintf(stderr, "%s\n", why.c_str());
    return 1;
}
```

---

#### 4.1.11 findCalibrationModeOf

<pre><code>int findCalibrationModeOf(const <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; cal, const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; params);</code></pre>

Finds the mode of cal that expands to params: the same window, rectified frame, and rectification,
correction included. Used to check a document is the one a stream is rectified with before writing over it.

- **cal:** the calibration.
- **params:** rectification parameters, such as those a stream runs with.
- **Returns:**
  - mode index: the mode that expands to params.
  - [kNoCalibrationMode](#417-knocalibrationmode-kambiguouscalibrationmode): no such mode.

---

#### 4.1.12 describeCalibrationModes

<pre><code>std::string describeCalibrationModes(const <a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; cal);</code></pre>

Returns the modes as text for messages, such as "1920x1440 [mode 2, read 40,30 1920x1440, qc pass]; ...".

- **cal:** the calibration.

---

#### 4.1.13 toString

<pre><code>const char* toString(<a href="#927-enum-class-distortionmodel">DistortionModel</a> model);</code></pre>

Returns the name of a distortion model as the file writes it.

- **model:** the distortion model.

---

#### 4.1.14 parseDistortionModel

<pre><code>bool parseDistortionModel(const std::string&amp; name, <a href="#927-enum-class-distortionmodel">DistortionModel</a>&amp; out);</code></pre>

Returns the distortion model of a name.

- **name:** the name, as toString() returns it.
- **out:** receives the model.
- **Returns:** false for an unknown name.

### 4.2 rectify.hpp

Corrects lens distortion and rectifies stereo pairs.

- The application, the [StereoPipeline](#512-class-stereopipeline) of cndcam_calcdepth, and
  [Recalibrator](#4310-class-recalibrator) rectify stereo pairs with a [Rectifier](#423-class-rectifier).
- It remaps with OpenCV, on the CPU or with CUDA.

| Item | Description |
|---|---|
| class [Undistorter](#421-class-undistorter) | Lens distortion correction of one camera |
| enum class [RectifyDevice](#422-enum-class-rectifydevice) | Where [Rectifier](#423-class-rectifier) does its work |
| class [Rectifier](#423-class-rectifier) | Stereo rectification |

---

#### 4.2.1 class Undistorter

Lens distortion correction of one camera.

##### Undistorter

<pre><code>explicit Undistorter(const <a href="#931-struct-cameraintrinsics">CameraIntrinsics</a>&amp; intrinsics);</code></pre>

Builds the correction maps.

- **intrinsics:** model and distortion coefficients of the camera to correct.

##### ready

<pre><code>bool ready() const;</code></pre>

Returns whether the correction maps are ready.

- **Returns:** false when the camera model cannot be used.

##### undistort

<pre><code>bool undistort(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; input);</code></pre>

Corrects one image. Get the result with output().

- **input:** the image to correct. Its size must match intrinsics.
- **Returns:** false when not ready, the input is empty, or the size differs.

##### output

<pre><code><a href="#912-struct-imagebuffer">ImageBuffer</a> output() const;</code></pre>

Returns the corrected image.

- **Lifetime:** the result belongs to the Undistorter and is overwritten by the next undistort().

---

#### 4.2.2 enum class RectifyDevice

Where [Rectifier](#423-class-rectifier)::rectify() does its work.

| Value | Description |
|---|---|
| Auto | The GPU when the build and the machine have one |
| Cpu | The reference path, with the same bytes on every platform |

---

#### 4.2.3 class Rectifier

Stereo rectification of a left and right pair.

##### Rectifier

<pre><code>explicit Rectifier(const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; params);
Rectifier(const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; params, <a href="#422-enum-class-rectifydevice">RectifyDevice</a> device);</code></pre>

Builds the rectification maps for one calibration mode.

- **params:** one calibration mode.
- **device:** where rectification runs. Auto for the first form.

##### ready

<pre><code>bool ready() const;</code></pre>

Returns whether the rectification maps are ready.

- **Returns:** false when the parameters cannot be used.

##### rectify

<pre><code>bool rectify(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; left, const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; right);</code></pre>

Rectifies a pair from host memory. Get the result with leftRect() and rightRect().

- **left, right:** the pair. Their size must match the input size of params.
- **Returns:** false when not ready, an input is empty, or the size differs.

##### rectifyCuda

<pre><code>bool rectifyCuda(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; left, const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; right);
bool rectifyCuda(const <a href="#913-struct-cudaimagebuffer">CudaImageBuffer</a>&amp; left, const <a href="#913-struct-cudaimagebuffer">CudaImageBuffer</a>&amp; right);</code></pre>

Rectifies on the GPU, from host or device input. Get the result with leftRectCuda() and rightRectCuda().

- **left, right:** the pair. Their size must match the input size of params.

- **Returns:** false when the build has no CUDA, the input is empty, or its size does not match the calibration.

##### leftRect

<pre><code><a href="#912-struct-imagebuffer">ImageBuffer</a> leftRect() const;</code></pre>

Returns the left host result.

- **Lifetime:** the pixels belong to the Rectifier. They stay valid after the next rectify() call and are
  overwritten by the call after that.

##### rightRect

<pre><code><a href="#912-struct-imagebuffer">ImageBuffer</a> rightRect() const;</code></pre>

Returns the right host result.

- **Lifetime:** the pixels belong to the Rectifier. They stay valid after the next rectify() call and are
  overwritten by the call after that.

##### hasCudaOutput

<pre><code>bool hasCudaOutput() const;</code></pre>

Returns whether the last result is on the GPU.

##### leftRectCuda

<pre><code><a href="#913-struct-cudaimagebuffer">CudaImageBuffer</a> leftRectCuda() const;</code></pre>

Returns the left device result.

##### rightRectCuda

<pre><code><a href="#913-struct-cudaimagebuffer">CudaImageBuffer</a> rightRectCuda() const;</code></pre>

Returns the right device result.

##### cudaOutputLease

<pre><code>std::shared_ptr&lt;void&gt; cudaOutputLease() const;</code></pre>

Keeps the current device pair unchanged and alive while the returned object is held.

- **Lifetime:** while the object is held, also after the Rectifier is destroyed. Holding every output slot makes
  rectifyCuda() return false.

##### leftRectifiedIntrinsics

<pre><code><a href="#931-struct-cameraintrinsics">CameraIntrinsics</a> leftRectifiedIntrinsics() const;</code></pre>

Returns the rectified left camera model.

##### rightRectifiedIntrinsics

<pre><code><a href="#931-struct-cameraintrinsics">CameraIntrinsics</a> rightRectifiedIntrinsics() const;</code></pre>

Returns the rectified right camera model.

##### baseline

<pre><code>double baseline() const;</code></pre>

Returns the baseline (m).

##### memoryUsage

<pre><code>std::vector&lt;<a href="#9222-struct-memoryitem">MemoryItem</a>&gt; memoryUsage() const;</code></pre>

Returns the maps and output slots this rectifier holds, host and device.

- **Call:** after the first frame, which allocates the output slots.

### 4.3 rectify_correction.hpp

Recalibration: measuring how far a calibrated camera's right eye has moved, and aligning its rectification to
match. It measures pitch, roll, and vertical scale from ordinary frames of a textured scene, without a target.
A turn about the vertical axis (yaw) cannot be measured this way.

- The application and the [StereoPipeline](#512-class-stereopipeline) of cndcam_calcdepth apply a correction with these functions.
- cndcam_imageviewer measures a correction with [Recalibrator](#4310-class-recalibrator).
- cndcam_imageviewer and the [GmslEepromStore](#318-class-gmsleepromstore) of cndcam_calibstore store it with these functions.

A correction is used in one of three ways:
- **Live only:** [StereoPipeline](#512-class-stereopipeline)::setRectifyCorrection(). Nothing is written.
- **Correction block:** stored beside the solve (format_version 2). Removing the block restores the solve.
- **Folded into R2:** written into the solve (format_version 1). Readers of version 1 apply it too, and the
  original R2 is gone.

| Item | Description |
|---|---|
| [rectifyCorrectionMatrix](#431-rectifycorrectionmatrix) | The matrix a correction applies |
| [applyRectifyCorrection](#432-applyrectifycorrection) | Applies a correction to rectification parameters |
| [composeRectifyCorrections](#433-composerectifycorrections) | Combines two corrections |
| [rectifyCorrectionWithinLimits](#434-rectifycorrectionwithinlimits) | Whether a correction is small enough |
| enum class [CorrectionStorage](#435-enum-class-correctionstorage) | How a correction is stored |
| [storeRectifyCorrection](#436-storerectifycorrection) | Stores a correction in a calibration |
| [clearRectifyCorrection](#437-clearrectifycorrection) | Removes a correction block |
| struct [RecalibrationOptions](#438-struct-recalibrationoptions) | Settings of the measurement |
| struct [RecalibrationEstimate](#439-struct-recalibrationestimate) | Result of a measurement |
| class [Recalibrator](#4310-class-recalibrator) | Measures a correction from rectified pairs |

---

#### 4.3.1 rectifyCorrectionMatrix

<pre><code>void rectifyCorrectionMatrix(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; correction, double M[9]);</code></pre>

Returns the row-major 3x3 matrix M a correction applies as R2' = M × R2.

- **correction:** the correction.
- **M:** receives the matrix.

---

#### 4.3.2 applyRectifyCorrection

<pre><code><a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a> applyRectifyCorrection(const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; params,
                                           const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; correction);</code></pre>

Returns params with correction applied on top of what it already carries.

- **params:** the rectification parameters.
- **correction:** the correction to add.

---

#### 4.3.3 composeRectifyCorrections

<pre><code><a href="#938-struct-rectifycorrection">RectifyCorrection</a> composeRectifyCorrections(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; first,
                                            const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; then);</code></pre>

Returns first followed by then, exact to first order.

- **first:** the correction applied first.
- **then:** the correction applied after it.

---

#### 4.3.4 rectifyCorrectionWithinLimits

<pre><code>bool rectifyCorrectionWithinLimits(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; correction);</code></pre>

Returns true when the correction is within mechanical drift: 3 degrees of pitch or roll and 5 % of vertical
scale. Anything larger needs a calibration with a target.

- **correction:** the correction to check.

---

#### 4.3.5 enum class CorrectionStorage

How storeRectifyCorrection() stores a correction.

| Value | Description |
|---|---|
| Block | Keeps the solve and adds a correction block (format_version 2) |
| FoldIntoSolve | Writes R2 := M × R2 into the solve, without a block (format_version 1) |

---

#### 4.3.6 storeRectifyCorrection

<pre><code>bool storeRectifyCorrection(<a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; cal, const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; absolute,
                            <a href="#435-enum-class-correctionstorage">CorrectionStorage</a> how, const <a href="#939-struct-calibrationcorrection">CalibrationCorrection</a>&amp; meta = {},
                            std::string* why = nullptr);</code></pre>

Stores a correction in a calibration.

On failure cal is left unchanged.

- **cal:** the calibration to change.
- **absolute:** the whole correction relative to the solve as measured ([RecalibrationEstimate](#439-struct-recalibrationestimate)::absolute).
- **how:** Block or FoldIntoSolve. FoldIntoSolve also folds an existing block into R2, and the original R2 is not kept.
- **meta:** the block's provenance fields. Its value member is ignored.
- **why:** the reason on failure. nullptr discards it.
- **Returns:** false when the change is not within rectifyCorrectionWithinLimits() or the result would not
  validate.

---

#### 4.3.7 clearRectifyCorrection

<pre><code>void clearRectifyCorrection(<a href="#9310-struct-stereocalibration">StereoCalibration</a>&amp; cal);</code></pre>

Removes a correction block, restoring the solve as measured. A folded correction cannot be removed.

- **cal:** the calibration to change.

---

#### 4.3.8 struct RecalibrationOptions

Settings of the measurement.

| Type | Member | Description |
|---|---|---|
| int | max_points | Features taken from each left image |
| int | max_disparity | Largest disparity searched (px). 0: a quarter of the width |
| int | search_rows | Rows searched either way (px): the largest drift it can find |
| double | min_score | Normalized cross-correlation a match must reach |
| int | min_samples | Matches needed before it answers |
| bool | fit_roll, fit_vscale | Fit roll and vertical scale |
| double | min_spread | Fraction of the image the matches must span to fit roll (across) and vertical scale (down) |
| double | min_term_px | A fitted roll or vertical scale smaller than this at the image edge (px) is dropped |

---

#### 4.3.9 struct RecalibrationEstimate

Result of a measurement. Row error is in pixels.

| Type | Member | Description |
|---|---|---|
| bool | ok | Whether a correction was found |
| std::string | reason | Why not, when ok is false |
| [RectifyCorrection](#938-struct-rectifycorrection) | delta | On top of the correction the frames were rectified with |
| [RectifyCorrection](#938-struct-rectifycorrection) | total | [Recalibrator](#4310-class-recalibrator)::correction() and delta together |
| [RectifyCorrection](#938-struct-rectifycorrection) | absolute | total and what the base parameters carried: what to store |
| bool | fitted_roll, fitted_vscale | Whether roll and vertical scale were fitted |
| bool | small_roll, small_vscale | Fitted, then dropped as under min_term_px |
| int | samples, inliers | Matches collected, and kept by the fit |
| double | dy_median_before | Signed row error median, as the frames were |
| double | dy_abs_median_before, dy_abs_p95_before, dy_rms_before | Row error as the frames were |
| double | dy_abs_median_after, dy_abs_p95_after, dy_rms_after | Row error the fit leaves |
| int | edge_inliers | Kept matches in the outer tenth of the width on either side |
| double | dy_abs_edge_p95_before, dy_abs_edge_p95_after | Row error p95 in that edge band. -1 when no match fell there |

---

#### 4.3.10 class Recalibrator

Collects row mismatches from rectified pairs and fits a correction. Frames are rectified with the base
parameters plus correction(). A session: add a few pairs, estimate(), setCorrection(estimate.total), add a few
more and estimate() again to confirm. CPU only.

##### Recalibrator

<pre><code>explicit Recalibrator(const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; base,
                      const <a href="#438-struct-recalibrationoptions">RecalibrationOptions</a>&amp; options = <a href="#438-struct-recalibrationoptions">RecalibrationOptions</a>{});</code></pre>

Creates a recalibrator for one calibration mode.

- **base:** the calibration mode the frames come from.
- **options:** measurement settings.

##### ready

<pre><code>bool ready() const;</code></pre>

Returns false when the parameters cannot be used.

##### setCorrection

<pre><code>void setCorrection(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; correction);</code></pre>

Sets the correction frames are rectified with on top of the base parameters. Clears the samples.

- **correction:** relative to the base parameters.

##### correction

<pre><code><a href="#938-struct-rectifycorrection">RectifyCorrection</a> correction() const;</code></pre>

Returns the correction frames are rectified with on top of the base parameters.

##### addRawPair

<pre><code>bool addRawPair(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; left, const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; right);</code></pre>

Adds a pair and rectifies it.

- **left, right:** the pair before rectification.
- **Returns:** false when it is not the size the base parameters describe or gives no usable match.

##### addRectifiedPair

<pre><code>bool addRectifiedPair(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; left_rect, const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; right_rect);</code></pre>

Adds a pair that is already rectified, as [StereoPipeline](#512-class-stereopipeline)::rectifyStage() produces on its host path.

- **left_rect, right_rect:** the pair, already rectified with the base parameters plus correction().
- **Returns:** false when not ready, the size differs, or the pair gives no usable match.

##### sampleCount

<pre><code>int sampleCount() const;</code></pre>

Returns the number of matches collected so far.

##### clearSamples

<pre><code>void clearSamples();</code></pre>

Discards the matches collected so far.

##### estimate

<pre><code><a href="#439-struct-recalibrationestimate">RecalibrationEstimate</a> estimate() const;</code></pre>

Fits a correction to the samples.

### 4.4 recalibration_session.hpp

Recalibration from start to finish, for an application that shows a live stream: measure, apply and measure again,
and keep the correction when the row error went down. Measuring runs on a thread of its own; every call to this class
comes from one thread.

- cndcam_imageviewer runs it in its Calibration tab.
- It runs a [Recalibrator](#4310-class-recalibrator) on a thread of its own and applies the live correction with its Apply
  callback (the viewer applies it through [LiveRectification](#451-class-liverectification)).

The order of calls in a recalibration, read top to bottom. Solid arrows are calls, dashed arrows are return
values.

<p align="center"><img src="images/api_reference/api_seq_recalibration.png" alt="Recalibration sequence" width="970"></p>

1. The application constructs a RecalibrationSession and gives it a callback that applies a correction to the
   pipeline, in this figure [StereoPipeline](#512-class-stereopipeline)::setRectifyCorrection().
2. start() begins measuring. The state becomes Measuring.
3. Every frame, the application rectifies a pair with rectifyStage(), passes it to addRectifiedPair() with the
   correction it was rectified with, and calls step().
4. Once step() has enough pairs, or timeout_s has passed, it estimates a correction and applies it through the
   callback. The state becomes Checking, and the same loop measures again with the correction applied.
5. When the row error went down, the state becomes Found, and status().absolute holds the correction relative to the
   original solve.
   setApplied() turns it off and on to compare.

- Code that does not own the pipeline, such as the Calibration tab of [ImageViewer](#7112-class-imageviewer), takes the pairs and applies
  the correction through [LiveRectification](#451-class-liverectification) (4.5).
- Storing the result is up to the application, for example [GmslEepromStore](#318-class-gmsleepromstore)::storeCorrection() (3.1.8).

| Item | Description |
|---|---|
| struct [RowErrorGate](#441-struct-rowerrorgate) | Row error limits |
| struct [RowErrorVerdict](#442-struct-rowerrorverdict) | Row error against the limits |
| [judgeRowError](#443-judgerowerror) | Judges a measurement against the limits |
| [describeRowErrorVerdict](#444-describerowerrorverdict) | A verdict as text |
| struct [RecalibrationSessionOptions](#445-struct-recalibrationsessionoptions) | Settings of a session |
| enum class [RecalibrationState](#446-enum-class-recalibrationstate) | State of a session |
| struct [RecalibrationStatus](#447-struct-recalibrationstatus) | Status of a session |
| [describeRectifyCorrection](#448-describerectifycorrection) | A correction as text |
| class [RecalibrationSession](#449-class-recalibrationsession) | Runs a recalibration |

---

#### 4.4.1 struct RowErrorGate

Row error limits (px). 0 or less: the item is reported, not judged. A pass on scene matches is indicative.

| Type | Member | Description |
|---|---|---|
| double | median_max | Largest row error median |
| double | p95_max | Largest row error p95 |
| double | edge_p95_max | Largest row error p95 at the image edges |

---

#### 4.4.2 struct RowErrorVerdict

| Type | Member | Description |
|---|---|---|
| bool | measured | Whether there was a measurement |
| bool | pass | True when every check passed |
| std::vector&lt;std::string&gt; | failed | Items over their limit: epipolar_dy_median, epipolar_dy_p95, epipolar_edge_p95 |

---

#### 4.4.3 judgeRowError

<pre><code><a href="#442-struct-rowerrorverdict">RowErrorVerdict</a> judgeRowError(const <a href="#439-struct-recalibrationestimate">RecalibrationEstimate</a>&amp; e, const <a href="#441-struct-rowerrorgate">RowErrorGate</a>&amp; gate);</code></pre>

Judges the row error before the fit against the limits. An edge band with no match is not judged.

- **e:** the measurement. Its *_before figures are judged.
- **gate:** the limits.

---

#### 4.4.4 describeRowErrorVerdict

<pre><code>std::string describeRowErrorVerdict(const <a href="#442-struct-rowerrorverdict">RowErrorVerdict</a>&amp; v, const <a href="#439-struct-recalibrationestimate">RecalibrationEstimate</a>&amp; e,
                                    const <a href="#441-struct-rowerrorgate">RowErrorGate</a>&amp; gate);</code></pre>

Returns a verdict as text, such as "PASS (scene, indicative)" or "FAIL: p95 0.62 > 0.50 px ...".

- **v:** the verdict.
- **e:** the measurement it was made from.
- **gate:** the limits it was judged against.

---

#### 4.4.5 struct RecalibrationSessionOptions

| Type | Member | Description |
|---|---|---|
| int | frames | Pairs each of the two measurements takes |
| int | interval | Use one pair out of every interval offered |
| double | timeout_s | A measurement still short of pairs after this answers with what it has |
| [RecalibrationOptions](#438-struct-recalibrationoptions) | estimator | Settings of the measurement |
| [RowErrorGate](#441-struct-rowerrorgate) | gate | Limits status().gate is judged by |

---

#### 4.4.6 enum class RecalibrationState

State of a session, in [RecalibrationStatus](#447-struct-recalibrationstatus)::state.

<p align="center"><img src="images/api_reference/api_flow_recalibration.png" alt="Recalibration states" width="1000"></p>

The session changes the state. start() and cancel() are the application's; the other changes happen inside step().
On failure, the session applies again the correction that was applied when start() was called.

| Value | Description | Moves on when |
|---|---|---|
| Idle | Nothing found, or the last session failed with nothing kept | start(): Measuring |
| Measuring | Collecting rectified pairs and measuring the row error. Keep calling addRectifiedPair() and step() | Enough pairs, or timeout_s passed: the pairs collected are evaluated<br>Evaluated: the candidate is applied, Checking<br>cancel(), a failed evaluation, or the candidate cannot be applied: Found when an earlier run kept a correction, Idle otherwise |
| Checking | The candidate is applied and being measured. Keep calling addRectifiedPair() and step() | Enough pairs, or timeout_s passed: the pairs collected are evaluated<br>Row error went down: Found<br>cancel(), a failed evaluation, or no improvement: Found when an earlier run kept a correction, Idle otherwise |
| Found | A correction was kept. setApplied() and provenance() work on it | start(): Measuring |

---

#### 4.4.7 struct RecalibrationStatus

| Type | Member | Description |
|---|---|---|
| [RecalibrationState](#446-enum-class-recalibrationstate) | state | State |
| float | progress | Progress of the measurement under way, 0 to 1 |
| bool | applied | Found, and the correction is applied now |
| std::string | text | Last message |
| int | kind | 0: under way, 1: kept, -1: failed |
| [RectifyCorrection](#938-struct-rectifycorrection) | found | The session's correction, relative to the base parameters |
| [RectifyCorrection](#938-struct-rectifycorrection) | absolute | With what the base parameters carry: what to store |
| [RecalibrationEstimate](#439-struct-recalibrationestimate) | first | The measurement |
| [RecalibrationEstimate](#439-struct-recalibrationestimate) | check | The measurement with the correction applied |
| [RowErrorVerdict](#442-struct-rowerrorverdict) | gate | check against the options' limits. It does not decide what is kept |

---

#### 4.4.8 describeRectifyCorrection

<pre><code>std::string describeRectifyCorrection(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; correction, double f);</code></pre>

Returns a correction as text, such as "pitch +0.512 px (+0.0234 deg)  roll ...".

- **correction:** the correction.
- **f:** focal length (px) for pitch in pixels.

---

#### 4.4.9 class RecalibrationSession

Runs a recalibration. A callback applies the correction to whatever rectifies the stream.

##### Apply

<pre><code>using Apply = std::function&lt;bool(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; live)&gt;;</code></pre>

Rebuilds rectification with live on top of the base parameters. Returning false makes the session fail,
and the correction that was applied when start() was called is applied again.

##### RecalibrationSession

<pre><code>RecalibrationSession(const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; base, <a href="#apply">Apply</a> apply,
                     const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; live = <a href="#938-struct-rectifycorrection">RectifyCorrection</a>{},
                     const <a href="#445-struct-recalibrationsessionoptions">RecalibrationSessionOptions</a>&amp; options = <a href="#445-struct-recalibrationsessionoptions">RecalibrationSessionOptions</a>{});</code></pre>

Creates a session.

- **base:** what frames are rectified with before any live correction. Its correction is the part already
  stored.
- **apply:** applies a live correction to the pipeline.
- **live:** the live correction applied when the session is made.
- **options:** session settings.

##### start

<pre><code>bool start();</code></pre>

Begins measuring.

On failure the reason is in status().text.

- **Returns:** false while one is under way.

##### cancel

<pre><code>void cancel();</code></pre>

Abandons a measurement and goes back to what was applied before it. A correction kept earlier
stays.

##### addRectifiedPair

<pre><code>void addRectifiedPair(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; left, const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; right,
                      const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; made_with);</code></pre>

Hands over a rectified pair.

- **left, right:** the rectified pair. It is copied.
- **made_with:** the correction the pair was rectified with, relative to the base parameters. A pair made with another correction than the one being measured is not used.

##### step

<pre><code>void step();</code></pre>

Advances the session.

- **Call:** once per frame.
- **Thread:** the drawing thread.

##### setApplied

<pre><code>bool setApplied(bool on);</code></pre>

In Found, switches the correction off or on, to compare.

- **on:** true to apply the correction found, false for the base parameters alone.
- **Returns:** false when not in Found, or when the Apply callback fails.

##### live

<pre><code><a href="#938-struct-rectifycorrection">RectifyCorrection</a> live() const;</code></pre>

Returns what should be applied now, relative to the base parameters.

##### status

<pre><code><a href="#447-struct-recalibrationstatus">RecalibrationStatus</a> status() const;</code></pre>

Returns the session status.

##### provenance

<pre><code><a href="#939-struct-calibrationcorrection">CalibrationCorrection</a> provenance(const std::string&amp; method) const;</code></pre>

Returns the provenance fields of a correction block for what was found: when, how, and the row error before and
after.

- **method:** goes into the method field.

### 4.5 live_rectification.hpp

A running rectification, reachable from outside the code that runs it. A [StereoPipeline](#512-class-stereopipeline) publishes one when it
opens and withdraws it when it closes. Other code in the same process finds it with currentLiveRectification()
and can read the parameters, set a live correction, and ask for copies of rectified pairs. Calls may come from
any thread.

- [StereoPipeline](#512-class-stereopipeline) of cndcam_calcdepth and the application's CND session publish one.
- cndcam_imageviewer finds it and sets a correction through the Hooks its publisher passes in.

| Item | Description |
|---|---|
| class [LiveRectification](#451-class-liverectification) | A running rectification |
| [publishLiveRectification](#452-publishliverectification) | Makes one the current one |
| [currentLiveRectification](#453-currentliverectification) | Returns the current one |

How a running pipeline and the Calibration tab of cndcam_imageviewer meet through it, read top to bottom. Solid arrows are
calls, dashed arrows are return values. The pipeline calls it from its own thread, the Calibration tab from another.

<p align="center"><img src="images/api_reference/api_seq_live_rectification.png" alt="LiveRectification sequence" width="1020"></p>

1. StereoPipeline::open() constructs a LiveRectification and publishes it with publishLiveRectification().
2. The Calibration tab gets it with currentLiveRectification() and asks for copies with requestFrames().
3. Every frame, the pipeline asks wantsFrame() and, when a copy is due, hands the rectified pair over with offer().
   The Calibration tab takes the newest pair with takeFrame().
4. When the Calibration tab calls setCorrection(), the hook applies the correction to the pipeline through
   setRectifyCorrection().
5. StereoPipeline::close() calls detach(). attached() then returns false, and the Calibration tab stops using it.

---

#### 4.5.1 class LiveRectification

A running rectification. Functions marked Pipeline side are called by the pipeline that runs it; those marked
Consumer side are called by other code in the same process, such as the Calibration tab.

##### Hooks

<pre><code>struct Hooks {
    std::function&lt;bool(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; correction)&gt; set_correction;
    std::function&lt;<a href="#938-struct-rectifycorrection">RectifyCorrection</a>()&gt; correction;
    std::function&lt;bool(const <a href="#939-struct-calibrationcorrection">CalibrationCorrection</a>&amp; absolute, const std::string&amp; backup_dir,
                       std::string&amp; note)&gt; write_to_source;
};</code></pre>

How the pipeline applies and reports the live correction. write_to_source is optional, for a camera whose own
calibration can be rewritten, such as a CND camera through [IChipCorrectionStore](#24114-class-ichipcorrectionstore).

##### Pair

A rectified pair, owned.

| Type | Member | Description |
|---|---|---|
| std::vector&lt;std::uint8_t&gt; | left, right | Pixels |
| int | width, height, stride | Size and bytes per row |
| [PixelFormat](#911-enum-class-pixelformat) | format | Pixel format |
| [RectifyCorrection](#938-struct-rectifycorrection) | made_with | Correction it was rectified with, on top of the base parameters |
| std::uint64_t | sequence | Counts up, one per pair offered |

| Function | Description |
|---|---|
| [ImageBuffer](#912-struct-imagebuffer) leftView() const | View of the left pixels |
| [ImageBuffer](#912-struct-imagebuffer) rightView() const | View of the right pixels |

##### LiveRectification

<pre><code>LiveRectification(const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; base, <a href="#hooks">Hooks</a> hooks);</code></pre>

Created by the pipeline.

- **base:** the parameters the pipeline was opened with.
- **hooks:** the pipeline's callbacks.

##### detach

<pre><code>void detach();</code></pre>

Pipeline side: the pipeline is closing. Every call fails or returns nothing afterwards.

##### wantsFrame

<pre><code>bool wantsFrame() const;</code></pre>

Pipeline side: returns whether a copy of the pair just rectified is wanted.

##### offer

<pre><code>void offer(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; left, const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; right, const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; made_with);</code></pre>

Pipeline side: hands over a copy of the pair just rectified.

- **left, right:** the pair just rectified.
- **made_with:** the correction it was rectified with, relative to the base parameters.

##### attached

<pre><code>bool attached() const;</code></pre>

Consumer side: false after detach().

##### baseParams

<pre><code>const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; baseParams() const;</code></pre>

Consumer side: returns the parameters the pipeline was opened with.

##### correction

<pre><code><a href="#938-struct-rectifycorrection">RectifyCorrection</a> correction() const;</code></pre>

Consumer side: returns the live correction.

##### setCorrection

<pre><code>bool setCorrection(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; correction);</code></pre>

Consumer side: sets the live correction.

- **correction:** relative to the base parameters.
- **Returns:** false after detach(), or when the pipeline does not take it.

##### canWriteToSource

<pre><code>bool canWriteToSource() const;</code></pre>

Consumer side: returns whether the camera's own calibration can be rewritten through
Hooks::write_to_source.

##### writeToSource

<pre><code>bool writeToSource(const <a href="#939-struct-calibrationcorrection">CalibrationCorrection</a>&amp; absolute, const std::string&amp; backup_dir, std::string&amp; note);</code></pre>

Consumer side: rewrites the camera's own calibration through Hooks::write_to_source. Persistent.

- **absolute:** the correction to write, relative to the original calibration.
- **backup_dir:** directory that receives the current calibration first.
- **note:** receives where it went, or why nothing was written.

##### requestFrames

<pre><code>void requestFrames(double per_second);</code></pre>

Consumer side: asks for copies of the rectified pairs.

- **per_second:** most copies per second. 0 stops them.

##### takeFrame

<pre><code>bool takeFrame(<a href="#pair">Pair</a>&amp; out);</code></pre>

Consumer side: takes the newest pair offered since the last one.

- **out:** receives the pair. Passing the same Pair each time reuses its memory.
- **Returns:** false when there is no newer pair.

---

#### 4.5.2 publishLiveRectification

<pre><code>void publishLiveRectification(const std::shared_ptr&lt;<a href="#451-class-liverectification">LiveRectification</a>&gt;&amp; link);</code></pre>

Makes an object the current one.

- **link:** the object to make current. It is held weakly.

---

#### 4.5.3 currentLiveRectification

<pre><code>std::shared_ptr&lt;<a href="#451-class-liverectification">LiveRectification</a>&gt; currentLiveRectification();</code></pre>

Returns the last one published that is still attached, or nullptr.

## 5. cndcam_calcdepth

Stereo depth computation.

| Package | Target | Header directory |
|---|---|---|
| cndcam_calcdepth | cndcam::calcdepth | src/cndcam_calcdepth/include/cndcam/ |

Call relationships of this module:

<p align="center"><img src="images/api_reference/api_module_calcdepth.png" alt="cndcam_calcdepth" width="1760"></p>

- The application computes depth from a camera with [StereoPipeline](#512-class-stereopipeline), creates engines with
  calc_depth_factory.hpp.
- StereoPipeline grabs stereo pairs from an IStereoRawSource of cndcam_depthcam, rectifies them with cndcam_rectify,
  and hands them to its engine, an [ICalcDepth](#531-class-icalcdepth).
- calc_depth_factory.hpp creates a library-internal SGBM or NSDNet engine. Engines publish depth (and disparity)
  unfiltered; filter it with [cndcam_depthfilter](#6-cndcam_depthfilter).

### 5.1 stereo_pipeline.hpp

Rectification and depth computation in one object, with the same [Frame](#9219-struct-frame) output as a CND camera.

- The application opens it, runs its rectify and depth stages, and copies color and depth to host memory.
- It grabs pairs from an [IStereoRawSource](#231-class-istereorawsource), rectifies them with a
  [Rectifier](#423-class-rectifier), and computes depth with an [ICalcDepth](#531-class-icalcdepth).
- It publishes its rectification for cndcam_imageviewer as a [LiveRectification](#451-class-liverectification).

| Item | Description |
|---|---|
| struct [RectifiedFrame](#511-struct-rectifiedframe) | One rectified pair between the two stages of process() |
| class [StereoPipeline](#512-class-stereopipeline) | Rectification and depth computation |

The order in which an application computes depth on the host from a CNS camera (CNS100, CNS101), read top to
bottom. Solid arrows are calls, dashed arrows are results returned through output arguments or getters.

<p align="center"><img src="images/api_reference/api_seq_cns_stereo.png" alt="CNS stereo processing" width="1150"></p>

1. The application creates the camera with createStereoRawSource() and the engine with createCalcDepth(), and
   opens the camera with open().
2. StereoPipeline::open() takes the calibration of the sensor mode the camera opened, the engine settings, and
   the engine. Inside, it constructs a Rectifier and opens the engine.
3. setSource() gives the pipeline the camera.
4. Loop: each StereoPipeline::grab() takes a pair from the camera, rectifies it with the Rectifier, computes depth
   with the engine, and returns a [Frame](#9219-struct-frame).
5. close() closes the pipeline, then the camera.

The calls shown are the left-reference path.
The CUDA calls are taken only when the build and the input support them. On the device path the engine is called
with calcCudaWithLease() when it implements [ICudaInputLease](#532-class-icudainputlease), and with calcCuda()
otherwise.

---

#### 5.1.1 struct RectifiedFrame

The result of rectifyStage(): one rectified pair, which depthStage() takes. It also holds the working space
rectifyStage() used, so that the two can run on separate threads.

| Type | Member | Description |
|---|---|---|
| bool | cuda | The path rectifyStage() took. depthStage() follows the same one |
| [ImageBuffer](#912-struct-imagebuffer) | left, right | Rectified pair on the host |
| [CudaImageBuffer](#913-struct-cudaimagebuffer) | cuda_left, cuda_right | Rectified pair on the device |
| std::shared_ptr&lt;void&gt; | cuda_lease | Keeps the device pair from being recycled while in use |
| cv::Mat | input_left, input_right | Owned copy of the input when rectification is skipped |
| bool | flipped | Set when the reference view is the right eye |
| uint64_t | started_ns, rectified_ns | When rectifyStage() began and finished |
| cv::Mat | flip_left, flip_right | Working space for the right-eye reference path |

| Function | Description |
|---|---|
| bool empty() const | True when it holds no pair |

---

#### 5.1.2 class StereoPipeline

Composes capture, rectification, and depth computation, with the same [Frame](#9219-struct-frame) output as a CND camera.

##### lastStatus

<pre><code><a href="#98-statushpp">Status</a> lastStatus() const;</code></pre>

Returns why the last open() or grab() returned false.

##### openWithStatus

<pre><code><a href="#98-statushpp">Status</a> openWithStatus(const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; rectify_params,
                      const <a href="#541-struct-stereoparams">StereoParams</a>&amp; depth_params,
                      std::unique_ptr&lt;<a href="#531-class-icalcdepth">ICalcDepth</a>&gt; depth_engine = {});</code></pre>

Does what open() does, and returns a Status.

- **rectify_params, depth_params, depth_engine:** same as open().

##### grabWithStatus

<pre><code><a href="#98-statushpp">Status</a> grabWithStatus(<a href="#9219-struct-frame">Frame</a>&amp; out);</code></pre>

Does what grab() does, and returns a Status.

- **out:** same as grab().

##### ReferenceView

<pre><code>enum class ReferenceView { Left, Right };</code></pre>

The image depth is computed for.

##### StereoPipeline

<pre><code>StereoPipeline();</code></pre>

Creates a closed pipeline. Not copyable.

##### open

<pre><code>bool open(const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; rectify_params, const <a href="#541-struct-stereoparams">StereoParams</a>&amp; depth_params,
          std::unique_ptr&lt;<a href="#531-class-icalcdepth">ICalcDepth</a>&gt; depth_engine = {});</code></pre>

Prepares the rectifier and the depth engine.

- **rectify_params:** the calibration mode.
- **depth_params:** engine settings. The rectified size and camera model come from these settings, not from
  rectify_params. See the example below.
- **depth_engine:** from createCalcDepth(). Empty: SGBM.
- **Returns:** true on success.

##### close

<pre><code>void close();</code></pre>

Releases the rectifier and the depth engine.

##### isOpen

<pre><code>bool isOpen() const;</code></pre>

Returns whether the rectifier and the depth engine are ready.

##### setSource

<pre><code>void setSource(std::shared_ptr&lt;<a href="#231-class-istereorawsource">IStereoRawSource</a>&gt; source);</code></pre>

Sets the camera grab() takes pairs from.

- **source:** an open camera.
- **Call:** after opening the camera.

##### source

<pre><code>std::shared_ptr&lt;<a href="#231-class-istereorawsource">IStereoRawSource</a>&gt; source() const;</code></pre>

Returns the camera grab() takes pairs from.

##### setReferenceView

<pre><code>void setReferenceView(<a href="#referenceview">ReferenceView</a> view);</code></pre>

Chooses the image depth is computed for.

- **view:** Left or Right. Left by default.
- **Call:** before open().

##### referenceView

<pre><code><a href="#referenceview">ReferenceView</a> referenceView() const;</code></pre>

Returns the image depth is computed for.

##### setSkipRectification

<pre><code>void setSkipRectification(bool enabled);</code></pre>

Passes the input to the engine without rectifying, for images already rectified.

- **enabled:** true to skip rectification.

##### setRectifyCorrection

<pre><code>bool setRectifyCorrection(const <a href="#938-struct-rectifycorrection">RectifyCorrection</a>&amp; correction);</code></pre>

Re-aligns the right eye's rectification by the correction while streaming. The maps are rebuilt on the caller's
thread and the rectify stage takes them up at its next frame. Nothing is written to the calibration storage; close()
or the next open() drops it.

- **correction:** relative to the parameters open() was given. Identity restores them.
- **Thread:** any thread.

##### rectifyCorrection

<pre><code><a href="#938-struct-rectifycorrection">RectifyCorrection</a> rectifyCorrection() const;</code></pre>

Returns the correction applied while streaming, relative to the parameters open() was given.

- **Thread:** any thread.

##### rectifyParams

<pre><code>const <a href="#9311-struct-stereorectifyparams">StereoRectifyParams</a>&amp; rectifyParams() const;</code></pre>

Returns the parameters as open() was given them, before any correction.

##### grab

<pre><code>bool grab(<a href="#9219-struct-frame">Frame</a>&amp; out);</code></pre>

Takes a pair from the camera, rectifies it, and computes depth.

- **out:** receives the frame.
- **Returns:** false when the camera fails or depth cannot be computed.

##### process

<pre><code>bool process(const <a href="#9221-struct-stereoframe">StereoFrame</a>&amp; stereo, <a href="#9219-struct-frame">Frame</a>&amp; out);
bool process(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; left, const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; right, <a href="#9219-struct-frame">Frame</a>&amp; out);</code></pre>

Processes one pair without a camera, such as saved images.

- **stereo:** the pair.
- **out:** receives the frame.
- **left, right:** the pair. The size must be the input size of rectify_params, and is not scaled.
- **Returns:** false on failure.

##### rectifyStage

<pre><code>bool rectifyStage(const <a href="#9221-struct-stereoframe">StereoFrame</a>&amp; stereo, <a href="#511-struct-rectifiedframe">RectifiedFrame</a>&amp; out);
bool rectifyStage(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; left, const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; right, <a href="#511-struct-rectifiedframe">RectifiedFrame</a>&amp; out);</code></pre>

Rectifies a pair into a [RectifiedFrame](#511-struct-rectifiedframe). process() is rectifyStage() and depthStage() in a
row; calling them separately lets them run on separate threads.

- **stereo, left, right:** the pair, as in process().
- **out:** receives the rectified pair.
- **Returns:** false on failure.

##### depthStage

<pre><code>bool depthStage(const <a href="#511-struct-rectifiedframe">RectifiedFrame</a>&amp; in, <a href="#9219-struct-frame">Frame</a>&amp; out);</code></pre>

Computes depth from a [RectifiedFrame](#511-struct-rectifiedframe) into a [Frame](#9219-struct-frame). process() is rectifyStage() and
depthStage() in a row; calling them separately lets them run on separate threads.

- **in:** the result of the rectifyStage() call just before it. A result is good until the next rectifyStage() call.
- **out:** receives the frame.
- **Returns:** false on failure.

##### prefersCudaInput

<pre><code>bool prefersCudaInput(int width, int height) const;</code></pre>

Returns whether a pair of this size would be processed on the device, never reading the host images.

- **width, height:** size of one image.

##### preferredInputFormat

<pre><code><a href="#911-enum-class-pixelformat">PixelFormat</a> preferredInputFormat() const;</code></pre>

Returns the input format the depth engine uses. BGR8 before open().

##### intrinsics

<pre><code><a href="#9211-struct-intrinsics">Intrinsics</a> intrinsics() const;</code></pre>

Returns the output camera model.

##### baseline

<pre><code>double baseline() const;</code></pre>

Returns the baseline (m).

##### setFilterParams

<pre><code>void setFilterParams(const <a href="#541-struct-stereoparams">StereoParams</a>&amp; params);</code></pre>

Changes the disparity filters without reopening.

- **params:** the filter fields are taken from it, as in [ICalcDepth](#531-class-icalcdepth)::setFilterParams().
- **Thread:** any thread.

##### memoryUsage

<pre><code>std::vector&lt;<a href="#9222-struct-memoryitem">MemoryItem</a>&gt; memoryUsage() const;</code></pre>

Returns the rectifier's buffers, then the depth engine's.

- **Call:** after the first frame, which finishes the allocation.

##### copyDepthToHost

<pre><code>static bool copyDepthToHost(const <a href="#9219-struct-frame">Frame</a>&amp; frame, cv::Mat&amp; out);</code></pre>

Copies depth (Z16, before any filter) to host memory, also from device memory. The device copy
waits for the GPU; use it for a one-off save.

- **frame:** the frame.
- **out:** receives the copy.
- **Returns:** false when the frame has no depth, or has it only on the device in a build without CUDA.

##### copyColorToHost

<pre><code>static bool copyColorToHost(const <a href="#9219-struct-frame">Frame</a>&amp; frame, cv::Mat&amp; out);</code></pre>

Copies color (BGR8) to host memory, also from device memory. The device copy waits for the GPU;
use it for a one-off save.

- **frame:** the frame.
- **out:** receives the copy.
- **Returns:** false when the frame has no color, or has it only on the device in a build without CUDA.

##### Output Frame

| Member | Contents |
|---|---|
| color | Rectified reference image |
| depth | Depth (Z16). SGBM: after WLS when it is on. No post-processing filter |
| disparity, disparity_baseline_m | Engine disparity (SGBM: on the depth grid in output pixels; NSDNet: model output grid) and the baseline |
| pipeline_started_ns, pipeline_rectified_ns, pipeline_depth_ns | Stage times |

##### Example

Continues the [2.3.1](#231-class-istereorawsource) example (src) and the [3.1.10](#3110-opencalibstore) or [4.1.10](#4110-selectstereorectifyparams) example (rp).

```cpp
cndcam::StereoParams dp;
dp.width  = rp.outputWidth();
dp.height = rp.outputHeight();
dp.baseline_m = rp.baseline_m;
dp.left_intrinsics.width  = dp.width;
dp.left_intrinsics.height = dp.height;
dp.left_intrinsics.fx = rp.P1[0];
dp.left_intrinsics.fy = rp.P1[5];
dp.left_intrinsics.cx = rp.P1[2];
dp.left_intrinsics.cy = rp.P1[6];

cndcam::StereoPipeline pipeline;
if (!pipeline.open(rp, dp, cndcam::createCalcDepth("sgbm"))) return 1;
pipeline.setSource(src);

cndcam::Frame f;
while (pipeline.grab(f)) {
    // f.color: rectified reference image, f.depth: depth
}
```

### 5.2 calc_depth_factory.hpp

Creates a depth engine.

- The application and [StereoPipeline](#512-class-stereopipeline) create depth engines with these functions.
- It creates the library-internal SgbmStereoBackend or NsdnetStereoBackend for the engine name.

| Item | Description |
|---|---|
| [createCalcDepth](#521-createcalcdepth) | Creates a depth engine |
| [sgbmCudaAvailable](#522-sgbmcudaavailable) | Whether the "sgbm" engine computes on CUDA |

---

#### 5.2.1 createCalcDepth

<pre><code>std::unique_ptr&lt;<a href="#531-class-icalcdepth">ICalcDepth</a>&gt; createCalcDepth(std::string_view backend = "sgbm");</code></pre>

Creates a library-internal engine, SgbmStereoBackend or NsdnetStereoBackend, and returns it as the ICalcDepth
pointer.

- **backend:** "sgbm" (OpenCV; on CUDA where [sgbmCudaAvailable](#522-sgbmcudaavailable)() is true) or "nsdnet"
  (GPU, TensorRT). "ai" and "external" are other names for "nsdnet".
- **Returns:** the engine, or nullptr for an unknown name or an engine not in the build.

---

#### 5.2.2 sgbmCudaAvailable

<pre><code>bool sgbmCudaAvailable();</code></pre>

Returns whether the "sgbm" engine computes on CUDA here: the build has the CUDA path (CNDCAM_WITH_CUDA and the
OpenCV cudastereo module) and a CUDA device is present. For information only; the engine chooses by itself, and
[Frame](#9219-struct-frame)::depth_compute says where each frame was computed.

On CUDA the matcher is cv::cuda::StereoSGM, not the CPU StereoSGBM. How it reads
[StereoParams](#541-struct-stereoparams):

| StereoParams | On CUDA |
|---|---|
| num_disparities | Rounded up to 64, 128, or 256 (96 becomes 128). The crop width follows it |
| sgbm_mode | "hh", "sgbm", "default": 8 paths. The others: 4 paths. 8 paths fall back to 4, with a warning, where the matching size (after downscale) × disparities × 8 exceeds INT_MAX, for example 1920x1440 at 128 disparities |
| sgbm_cuda_p1, sgbm_cuda_p2 | P1 and P2. The CPU's P1 and P2 (8 and 32 × block_size²) do not apply |
| uniqueness_ratio, disp12_max_diff, min_disparity, downscale, crop | As on the CPU |
| block_size, pre_filter_cap, speckle_window_size, speckle_range | Not used |
| disp_filter, wls_lambda, wls_sigma, conf_threshold | Not used. Use [disparity_filter_cuda.hpp](#62-disparity_filter_cudahpp) instead |

The confidence image is a validity mask (255 or 0).

### 5.3 icalc_depth.hpp

Computes depth from a rectified stereo pair.

- The application and [StereoPipeline](#512-class-stereopipeline) compute depth with an engine.
- The library-internal SgbmStereoBackend (OpenCV StereoSGBM, or cv::cuda::StereoSGM on CUDA) and NsdnetStereoBackend
  (TensorRT, CUDA) implement it.

| Item | Description |
|---|---|
| class [ICalcDepth](#531-class-icalcdepth) | Interface of depth engines |
| class [ICudaInputLease](#532-class-icudainputlease) | Engine interface that takes a lease on its device input |

---

#### 5.3.1 class ICalcDepth

Interface of depth engines: depth from a rectified left and right pair. Used directly for images already
rectified.

##### lastStatus

<pre><code>virtual <a href="#98-statushpp">Status</a> lastStatus() const;</code></pre>

Returns why the last open(), calc(), or calcCuda() returned false.

##### openEngine

<pre><code>virtual <a href="#98-statushpp">Status</a> openEngine(const <a href="#541-struct-stereoparams">StereoParams</a>&amp; params = {});</code></pre>

Does what open() does, and returns a Status.

- **params:** same as open().

##### calcFrame

<pre><code>virtual <a href="#98-statushpp">Status</a> calcFrame(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; left, const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; right, <a href="#9219-struct-frame">Frame</a>&amp; out);</code></pre>

Does what calc() does, and returns a Status.

- **left, right, out:** same as calc().

##### calcCudaFrame

<pre><code>virtual <a href="#98-statushpp">Status</a> calcCudaFrame(const <a href="#913-struct-cudaimagebuffer">CudaImageBuffer</a>&amp; left, const <a href="#913-struct-cudaimagebuffer">CudaImageBuffer</a>&amp; right,
                             <a href="#9219-struct-frame">Frame</a>&amp; out);</code></pre>

Does what calcCuda() does, and returns a Status.

- **left, right, out:** same as calcCuda().

##### open

<pre><code>virtual bool open(const <a href="#541-struct-stereoparams">StereoParams</a>&amp; params = {}) = 0;</code></pre>

Prepares the engine.

- **params:** engine settings.

##### close

<pre><code>virtual void close() = 0;</code></pre>

Releases the engine.

##### isOpen

<pre><code>virtual bool isOpen() const = 0;</code></pre>

Returns whether the engine is prepared.

##### calc

<pre><code>virtual bool calc(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; left, const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; right, <a href="#9219-struct-frame">Frame</a>&amp; out) = 0;</code></pre>

Computes depth from a rectified pair.

- **left, right:** the rectified pair.
- **out:** receives color (the left image) and depth.
- **Returns:** false for an empty input.

##### preferredInputFormat

<pre><code>virtual <a href="#911-enum-class-pixelformat">PixelFormat</a> preferredInputFormat() const;</code></pre>

Returns the format the engine uses. A hint: every engine accepts BGR8.

##### supportsCudaInput

<pre><code>virtual bool supportsCudaInput() const;</code></pre>

Returns whether the engine takes device images.

##### deviceOutputForHostInput

<pre><code>virtual bool deviceOutputForHostInput() const;</code></pre>

Returns whether [StereoPipeline](#512-class-stereopipeline) may move a host input pair to the device (CUDA
rectification) and pass it to calcCuda(), so that the [Frame](#9219-struct-frame) has device output only.

- **Returns:** true by default (NSDNet). The SGBM engine returns false: host input stays on calc() and gives host
  output. A pair the source already captured in device memory takes the device path either way.

##### calcCuda

<pre><code>virtual bool calcCuda(const <a href="#913-struct-cudaimagebuffer">CudaImageBuffer</a>&amp; left, const <a href="#913-struct-cudaimagebuffer">CudaImageBuffer</a>&amp; right, <a href="#9219-struct-frame">Frame</a>&amp; out);</code></pre>

Computes depth from device images.

- **left, right:** the rectified pair, in device memory.
- **out:** receives the frame.

##### intrinsics

<pre><code>virtual <a href="#9211-struct-intrinsics">Intrinsics</a> intrinsics() const = 0;</code></pre>

Returns the output camera model.

##### setFilterParams

<pre><code>virtual void setFilterParams(const <a href="#541-struct-stereoparams">StereoParams</a>&amp; params);</code></pre>

Changes the disparity filters without reopening.

- **params:** these fields are taken from it: disp_filter, the WLS fields, and conf_threshold. Fields that need the matcher rebuilt, such as num_disparities and downscale, are not changed.
- **Thread:** any thread.

##### memoryUsage

<pre><code>virtual std::vector&lt;<a href="#9222-struct-memoryitem">MemoryItem</a>&gt; memoryUsage() const;</code></pre>

Returns what the engine has allocated for itself, host and device.

---

#### 5.3.2 class ICudaInputLease

Optional engine interface that takes a lease on its device input. The lease keeps both images from being freed,
overwritten, or recycled until it is released.

##### calcCudaWithLease

<pre><code>virtual bool calcCudaWithLease(const <a href="#913-struct-cudaimagebuffer">CudaImageBuffer</a>&amp; left, const <a href="#913-struct-cudaimagebuffer">CudaImageBuffer</a>&amp; right,
                               const std::shared_ptr&lt;void&gt;&amp; lease, <a href="#9219-struct-frame">Frame</a>&amp; out) = 0;</code></pre>

calcCuda() with a lease on the input.

- **left, right, out:** same as calcCuda().
- **lease:** keeps the two images from being freed, overwritten, or reused until it is released.

### 5.4 stereo_params.hpp

- The application fills it, and [ICalcDepth](#531-class-icalcdepth) engines and
  [StereoPipeline](#512-class-stereopipeline) take it when they open.

| Item | Description |
|---|---|
| struct [StereoParams](#541-struct-stereoparams) | Settings of a depth engine |

---

#### 5.4.1 struct StereoParams

Settings of a depth engine.

| Type | Member | Engine | Description |
|---|---|---|---|
| int | width, height | Both | Rectified size |
| int | fps | Both | Frame rate |
| [Intrinsics](#9211-struct-intrinsics) | left_intrinsics, right_intrinsics | Both | Rectified camera models |
| double | baseline_m | Both | Rectified baseline (m). depth = fx × baseline / disparity |
| int | min_disparity | SGBM | First disparity searched |
| int | num_disparities | SGBM | Disparity range, a multiple of 16. Increase for nearer objects or a longer baseline |
| int | block_size | SGBM | Matching block size, odd, 3 to 11 |
| std::string | sgbm_mode | SGBM | "default", "sgbm", "hh", "3way", "hh4". On CUDA, 8 or 4 paths ([5.2.2](#522-sgbmcudaavailable)) |
| int | sgbm_cuda_p1, sgbm_cuda_p2 | SGBM (CUDA) | P1 and P2 of the CUDA matcher. Default 10 and 120. Used only where [sgbmCudaAvailable](#522-sgbmcudaavailable)() is true |
| double | downscale | SGBM | Processing scale, 0 to 1. 0.5 matches at half resolution and restores depth to full size |
| int | uniqueness_ratio | SGBM | Best/second-best match margin (%). Higher removes ambiguous matches |
| int | speckle_window_size | SGBM | Speckle region size (px). 0 disables it |
| int | speckle_range | SGBM | Disparity variation allowed within a speckle region |
| int | disp12_max_diff | SGBM | Left-right consistency tolerance. -1 disables it |
| int | pre_filter_cap | SGBM | Clamp of the horizontal Sobel prefilter |
| std::string | disp_filter | SGBM | "none" or "wls" |
| double | wls_lambda | SGBM | WLS smoothing strength |
| double | wls_sigma | SGBM | WLS color edge sensitivity |
| double | conf_threshold | SGBM | WLS confidence below this becomes invalid, 0 to 1. 0 disables it |
| bool | crop | SGBM | Crop the invalid left band from color and depth, adjusting cx |
| bool | stage_timing | NSDNet | Print per-stage times every 60 frames |
| std::string | model_path | NSDNet | TensorRT engine file. Required |
| std::string | model_input_bin | NSDNet | Raw input tensor reused for every inference instead of the image pair |
| bool | model_disparity_output | NSDNet | Return the float disparity in [Frame](#9219-struct-frame)::disparity |
| bool | model_cuda_disparity_output | NSDNet | From calcCuda(), publish the disparity in Frame::cuda_disparity (device memory) instead of downloading it. Default false |
| bool | model_input_rgb | NSDNet | Feed RGB (true) or BGR (false) |
| bool | model_letterbox | NSDNet | Letterbox (true) or stretch (false) to the model input size |
| bool | model_mean_std_en | NSDNet | Normalize with mean and std after scaling by 1/255 |
| double | model_mean[3], model_std[3] | NSDNet | Per-channel mean and std, in model channel order |
| int | output_width, output_height | NSDNet | Result size. 0: the input size |

## 6. cndcam_depthfilter

Depth post-processing that the application calls itself. No producer in the SDK filters its output: cndcam_depthcam
and cndcam_calcdepth publish depth (and host stereo also disparity) as computed. Every filter works on disparity in
pixels, where matching error is about the same at every distance.

| Package | Target | Header directory |
|---|---|---|
| cndcam_depthfilter | cndcam::depthfilter | src/cndcam_depthfilter/include/cndcam/ |

Call relationships of this module:

<p align="center"><img src="images/api_reference/api_module_depthfilter.png" alt="cndcam_depthfilter" width="950"></p>

- The application and the [ImageViewer](#7112-class-imageviewer) of cndcam_imageviewer call these
  functions on a [Frame](#9219-struct-frame)'s depth.
- [TemporalFilter](#6110-class-temporalfilter) keeps its history across frames; keep one per stream.
- It uses cndcam_core for [Status](#98-statushpp).

### 6.1 disparity_filter.hpp

Namespace cndcam::depthfilter. A disparity map is a cv::Mat of type CV_32FC1 in pixels; 0 is an invalid pixel, and an
input value that is 0 or less or not finite is treated as invalid and comes out as 0.

| Item | Description |
|---|---|
| struct [DispScale](#611-struct-dispscale) | f × B, for converting between depth and disparity |
| [toDisparity](#612-todisparity), [toDepth](#613-todepth) | Z16 depth ↔ disparity |
| [edgePreserving](#614-edgepreserving) | Edge-preserving smoothing |
| [holeFill](#615-holefill) | Fills short holes along rows, then columns |
| [threshold](#616-threshold) | Removes depth outside a range |
| [decimate](#617-decimate) | Scales down by picking pixels |
| [subsample](#618-subsample), [applySubsampled](#619-applysubsampled) | Filters at reduced resolution |
| class [TemporalFilter](#6110-class-temporalfilter) | Reduces frame-to-frame jitter |

A cv::Mat that wraps an [ImageBuffer](#912-struct-imagebuffer) points into the frame's memory; the functions below write
their results to new or caller-owned maps. f is a frame from the [2.2.1](#221-class-idepthcamera) example:

```cpp
namespace df = cndcam::depthfilter;
const df::DispScale scale = df::DispScale::fromCalibration(f.intrinsics.fx, f.disparity_baseline_m);
const cv::Mat z(f.depth.height, f.depth.width, CV_16UC1,
                const_cast<uint8_t*>(f.depth.data), f.depth.stride);
cv::Mat d, filtered;
if (df::toDisparity(z, f.intrinsics.depth_scale, scale, d)) {
    temporal.process(d);          // df::TemporalFilter temporal; kept across frames
    df::toDepth(d, scale, f.intrinsics.depth_scale, filtered);
}
```

---

#### 6.1.1 struct DispScale

f × B: the rectified focal length in pixels times the baseline in millimetres. Z [mm] = fb_px_mm / d [px].

| Type | Member | Description |
|---|---|---|
| double | fb_px_mm | f × B (px·mm). 0 means unknown |

| Function | Description |
|---|---|
| bool valid() const | Whether fb_px_mm is positive |
| static DispScale fromCalibration(double fx_px, double baseline_m) | From a focal length (px, at the disparity's resolution) and a baseline (m). For a [Frame](#9219-struct-frame): intrinsics.fx and disparity_baseline_m |

---

#### 6.1.2 toDisparity

<pre><code>Status toDisparity(const cv::Mat&amp; depth, double depth_scale, const <a href="#611-struct-dispscale">DispScale</a>&amp; scale, cv::Mat&amp; disparity);</code></pre>

Converts Z16 depth to disparity. 0 stays 0.

- **depth:** Z16 depth (CV_16UC1).
- **depth_scale:** the size of one depth unit (m).
- **scale:** f × B.
- **disparity:** receives the disparity (CV_32FC1), the size of depth.
- **Returns:**
  - Ok: converted.
  - InvalidParam: depth is empty or not CV_16UC1, depth_scale is 0 or less, or scale is not valid().

---

#### 6.1.3 toDepth

<pre><code>Status toDepth(const cv::Mat&amp; disparity, const <a href="#611-struct-dispscale">DispScale</a>&amp; scale, double depth_scale, cv::Mat&amp; depth);</code></pre>

Converts disparity back to Z16 depth, rounded to the nearest unit. A disparity that is 0 or less, not a number, or
whose depth does not fit in 16 bits becomes 0.

- **disparity:** the disparity (CV_32FC1, px).
- **scale:** f × B.
- **depth_scale:** the size of one depth unit (m).
- **depth:** receives Z16 depth (CV_16UC1), the size of disparity.
- **Returns:**
  - Ok: converted.
  - InvalidParam: disparity is empty or not CV_32FC1, depth_scale is 0 or less, or scale is not valid().

---

#### 6.1.4 edgePreserving

<pre><code>Status edgePreserving(cv::Mat&amp; disparity, const EdgePreservingParams&amp; params = {});</code></pre>

Anisotropic diffusion over the 4 neighbours: each step moves a pixel towards each valid neighbour n by
λ · exp(−(n − d)² / σ²) · (n − d). All pixels of a step read the previous step's values. Holes are not filled.

- **disparity:** the disparity (CV_32FC1, px), filtered in place.
- **params:** the settings below.
- **Returns:**
  - Ok: filtered.
  - InvalidParam: disparity is empty or not CV_32FC1, or a setting is out of its range.

| Type | Member (EdgePreservingParams) | Default | Description |
|---|---|---|---|
| int | iterations | 1 | Steps, 1 to 10 |
| float | sigma_px | 3.84 | Edge scale (px), more than 0 |
| float | lambda | 0.1 | Step size, more than 0 and at most 0.25 |

---

#### 6.1.5 holeFill

<pre><code>Status holeFill(cv::Mat&amp; disparity, const HoleFillParams&amp; params = {});</code></pre>

Fills runs of invalid pixels along rows, then along columns over what the rows left. A run is filled when it has a
valid pixel at both ends of its line and is at most max_width long: with a ramp between the two ends when they differ by
at most max_diff_px, otherwise with the smaller disparity of the two (the farther surface). Runs touching the image
border along their line are not filled.

- **disparity:** the disparity (CV_32FC1, px), filled in place.
- **params:** the settings below.
- **Returns:**
  - Ok: filled.
  - InvalidParam: disparity is empty or not CV_32FC1, max_diff_px is less than 0, or max_width is less than 0.

| Type | Member (HoleFillParams) | Default | Description |
|---|---|---|---|
| float | max_diff_px | 1.0 | Ends this close (px) are joined by a ramp; further apart, the farther end is used. 0 or more |
| int | max_width | 16 | Longest run filled (px). 0: any length |

---

#### 6.1.6 threshold

<pre><code>Status threshold(cv::Mat&amp; disparity, const <a href="#611-struct-dispscale">DispScale</a>&amp; scale, double min_m, double max_m);</code></pre>

Sets pixels whose depth is outside [min_m, max_m] to 0.

- **disparity:** the disparity (CV_32FC1, px), changed in place.
- **scale:** f × B.
- **min_m:** the nearest depth kept (m). 0: no limit.
- **max_m:** the farthest depth kept (m). 0: no limit.
- **Returns:**
  - Ok: done.
  - InvalidParam: disparity is empty or not CV_32FC1, scale is not valid(), a limit is negative, or both limits
    are set and max_m is less than min_m.

---

#### 6.1.7 decimate

<pre><code>Status decimate(const cv::Mat&amp; disparity, int factor, cv::Mat&amp; out);</code></pre>

Picks pixel (x·factor + factor/2, y·factor + factor/2) for output pixel (x, y). The output size is width/factor and
height/factor, each rounded down to a multiple of 4. Invalid pixels stay invalid; noise is not reduced.

- **disparity:** the disparity (CV_32FC1, px).
- **factor:** 1 to 8. 1 copies.
- **out:** receives the smaller map.
- **Returns:**
  - Ok: done.
  - InvalidParam: disparity is empty or not CV_32FC1, factor is outside 1 to 8, or the output would have no
    pixels.

---

#### 6.1.8 subsample

<pre><code>Status subsample(const cv::Mat&amp; disparity, int factor, cv::Mat&amp; small);</code></pre>

One pixel per factor × factor block: the median of the block's valid pixels, 0 when it has none. The output is
ceil(width/factor) × ceil(height/factor).

- **disparity:** the disparity (CV_32FC1, px).
- **factor:** 2 to 8.
- **small:** receives the small map.
- **Returns:**
  - Ok: done.
  - InvalidParam: disparity is empty or not CV_32FC1, or factor is outside 2 to 8.

---

#### 6.1.9 applySubsampled

<pre><code>Status applySubsampled(cv::Mat&amp; disparity, const cv::Mat&amp; small, int factor, const ApplySubsampledParams&amp; params = {});</code></pre>

Merges a small map made by subsample() (and then filtered) back into disparity, upsampled bilinearly over its valid
pixels. A pixel takes the merged value only when it is within threshold_px of it.

- **disparity:** the full-size disparity (CV_32FC1, px) the small map was made from, changed in place.
- **small:** the small map.
- **factor:** the factor given to subsample(), 2 to 8.
- **params:** the settings below.
- **Returns:**
  - Ok: merged.
  - InvalidParam: either map is empty or not CV_32FC1, factor is outside 2 to 8, small is not the size
    subsample() gives for disparity and factor, or threshold_px is 0 or less.

| Type | Member (ApplySubsampledParams) | Default | Description |
|---|---|---|---|
| float | threshold_px | 8.0 | More than 0 |
| bool | fill_holes | false | Also fill invalid pixels where the small map has a value |

---

#### 6.1.10 class TemporalFilter

Keeps one frame of history per pixel. One object serves one stream. Movable, not copyable.

| Type | Member (TemporalParams) | Default | Description |
|---|---|---|---|
| float | alpha | 0.4 | Weight of the new frame, more than 0 and at most 1. 1: no smoothing |
| float | reset_threshold_px | 2.0 | A change of this much or more restarts the pixel from the new value (px). More than 0 |
| int | hole_persist_frames | 1 | Frames a pixel that drops out keeps its last value, 0 to 8 |

##### TemporalFilter

<pre><code>explicit TemporalFilter(const TemporalParams&amp; params = {});</code></pre>

- **params:** the settings. Out of range, process() returns InvalidParam until setParams() succeeds.

##### process

<pre><code>Status process(cv::Mat&amp; disparity);</code></pre>

Filters a frame in place against the history, then keeps it as the history. Per pixel:

- Valid and within reset_threshold_px of the previous output: alpha × new + (1 − alpha) × previous.
- Valid otherwise: the new value.
- Invalid: the previous output for up to hole_persist_frames frames, then 0.

A frame of another size starts the history over.

- **disparity:** the frame's disparity (CV_32FC1, px).
- **Returns:**
  - Ok: filtered.
  - InvalidParam: disparity is empty or not CV_32FC1, or the settings are out of range.

##### reset

<pre><code>void reset();</code></pre>

Forgets the history. The next frame passes through unchanged.

##### setParams

<pre><code>Status setParams(const TemporalParams&amp; params);</code></pre>

Changes the settings from the next frame. The history is kept.

- **params:** the settings.
- **Returns:**
  - Ok: changed.
  - InvalidParam: a setting is out of its range. The settings in use stay.

##### params

<pre><code>TemporalParams params() const;</code></pre>

Returns the settings given last.

### 6.2 disparity_filter_cuda.hpp

Namespace cndcam::depthfilter::cuda. The functions of [6.1](#61-disparity_filterhpp) on cv::cuda::GpuMat, with the
same names, types and results. Integer results (validity, hole runs, picks, depth units) match the host exactly; float
values within a few float ulps.

- Work is queued on stream, and nothing is synchronised: read results after the stream has completed.
- Scratch memory comes from the library's own stream-ordered pool; the device's default pool is left alone.
- A library built with CNDCAM_WITH_CUDA=OFF still has these functions. They return NotSupported, and available()
  returns false.

A function below that returns a Status returns one of these:

- Ok: done.
- InvalidParam: as the function of the same name in 6.1.
- BackendError: a CUDA call failed. Status::systemCode() is the cudaError_t.
- NotSupported: the library was built without CUDA.

| Item | Description |
|---|---|
| [available](#621-available) | Whether the device filters can run |
| [toDisparity](#622-todisparity), [toDepth](#623-todepth) | Z16 depth ↔ disparity |
| [edgePreserving](#624-edgepreserving) | Edge-preserving smoothing |
| [holeFill](#625-holefill) | Fills short holes along rows, then columns |
| [threshold](#626-threshold) | Removes depth outside a range |
| [decimate](#627-decimate) | Scales down by picking pixels |
| [subsample](#628-subsample), [applySubsampled](#629-applysubsampled) | Filters at reduced resolution |
| class [TemporalFilter](#6210-class-temporalfilter) | Reduces frame-to-frame jitter |

---

#### 6.2.1 available

<pre><code>bool available();</code></pre>

Returns whether the device filters can run.

- **Returns:** false when the library was built without CUDA or no CUDA device is present.

---

#### 6.2.2 toDisparity

<pre><code>Status toDisparity(const cv::cuda::GpuMat&amp; depth, double depth_scale, const <a href="#611-struct-dispscale">DispScale</a>&amp; scale,
                   cv::cuda::GpuMat&amp; disparity, cv::cuda::Stream&amp; stream = cv::cuda::Stream::Null());</code></pre>

[toDisparity()](#612-todisparity) on device memory.

- **depth, depth_scale, scale, disparity:** as in 6.1.2.
- **stream:** the stream the work is queued on.

---

#### 6.2.3 toDepth

<pre><code>Status toDepth(const cv::cuda::GpuMat&amp; disparity, const <a href="#611-struct-dispscale">DispScale</a>&amp; scale, double depth_scale,
               cv::cuda::GpuMat&amp; depth, cv::cuda::Stream&amp; stream = cv::cuda::Stream::Null());</code></pre>

[toDepth()](#613-todepth) on device memory.

- **disparity, scale, depth_scale, depth:** as in 6.1.3.
- **stream:** the stream the work is queued on.

---

#### 6.2.4 edgePreserving

<pre><code>Status edgePreserving(cv::cuda::GpuMat&amp; disparity, const EdgePreservingParams&amp; params = {},
                      cv::cuda::Stream&amp; stream = cv::cuda::Stream::Null());</code></pre>

[edgePreserving()](#614-edgepreserving) on device memory.

- **disparity, params:** as in 6.1.4.
- **stream:** the stream the work is queued on.

---

#### 6.2.5 holeFill

<pre><code>Status holeFill(cv::cuda::GpuMat&amp; disparity, const HoleFillParams&amp; params = {},
                cv::cuda::Stream&amp; stream = cv::cuda::Stream::Null());</code></pre>

[holeFill()](#615-holefill) on device memory.

- **disparity, params:** as in 6.1.5.
- **stream:** the stream the work is queued on.

---

#### 6.2.6 threshold

<pre><code>Status threshold(cv::cuda::GpuMat&amp; disparity, const <a href="#611-struct-dispscale">DispScale</a>&amp; scale, double min_m, double max_m,
                 cv::cuda::Stream&amp; stream = cv::cuda::Stream::Null());</code></pre>

[threshold()](#616-threshold) on device memory.

- **disparity, scale, min_m, max_m:** as in 6.1.6.
- **stream:** the stream the work is queued on.

---

#### 6.2.7 decimate

<pre><code>Status decimate(const cv::cuda::GpuMat&amp; disparity, int factor, cv::cuda::GpuMat&amp; out,
                cv::cuda::Stream&amp; stream = cv::cuda::Stream::Null());</code></pre>

[decimate()](#617-decimate) on device memory.

- **disparity, factor, out:** as in 6.1.7.
- **stream:** the stream the work is queued on.

---

#### 6.2.8 subsample

<pre><code>Status subsample(const cv::cuda::GpuMat&amp; disparity, int factor, cv::cuda::GpuMat&amp; small,
                 cv::cuda::Stream&amp; stream = cv::cuda::Stream::Null());</code></pre>

[subsample()](#618-subsample) on device memory.

- **disparity, factor, small:** as in 6.1.8.
- **stream:** the stream the work is queued on.

---

#### 6.2.9 applySubsampled

<pre><code>Status applySubsampled(cv::cuda::GpuMat&amp; disparity, const cv::cuda::GpuMat&amp; small, int factor,
                       const ApplySubsampledParams&amp; params = {},
                       cv::cuda::Stream&amp; stream = cv::cuda::Stream::Null());</code></pre>

[applySubsampled()](#619-applysubsampled) on device memory.

- **disparity, small, factor, params:** as in 6.1.9.
- **stream:** the stream the work is queued on.

---

#### 6.2.10 class TemporalFilter

[TemporalFilter](#6110-class-temporalfilter) with its history in device memory. Movable, not copyable.

##### TemporalFilter

<pre><code>explicit TemporalFilter(const TemporalParams&amp; params = {});</code></pre>

- **params:** as in 6.1.10.

##### process

<pre><code>Status process(cv::cuda::GpuMat&amp; disparity, cv::cuda::Stream&amp; stream = cv::cuda::Stream::Null());</code></pre>

process() of 6.1.10 on device memory.

- **disparity:** as in 6.1.10.
- **stream:** the stream the work is queued on.

##### reset

<pre><code>void reset();</code></pre>

Forgets the history. The next frame passes through unchanged.

##### setParams

<pre><code>Status setParams(const TemporalParams&amp; params);</code></pre>

As in 6.1.10.

- **params:** the settings.

##### params

<pre><code>TemporalParams params() const;</code></pre>

Returns the settings given last.

## 7. cndcam_imageviewer

Shows color, depth, and a 3D point cloud in a window drawn with GLFW, OpenGL, and Dear ImGui.

| Package | Target | Header directory |
|---|---|---|
| cndcam_imageviewer | cndcam::imageviewer | src/cndcam_imageviewer/include/cndcam/ |

Call relationships of this module:

<p align="center"><img src="images/api_reference/api_module_imageviewer.png" alt="cndcam_imageviewer" width="1900"></p>

- The application shows frames with [ImageViewer](#7112-class-imageviewer) and hands it camera controls as
  [HardwareControls](#713-struct-hardwarecontrols), built from the capabilities of a cndcam_depthcam camera.
- Its Calibration tab measures a correction with cndcam_rectify, and reads the calibration and stores the correction
  with cndcam_calibstore.
- It filters the displayed depth with cndcam_depthfilter and draws with GLFW and OpenGL or GLES.

### 7.1 image_viewer.hpp

Shows camera images and depth in a window. Namespace cndcam::viewer. init(), update(), spinOnce(), and
shutdown() run on one thread, the main thread.

- The application creates a viewer window with this class, runs its loop, and passes each frame to it.
- [image_viewer_depthcam_controls.hpp](#72-image_viewer_depthcam_controlshpp) fills its
  [HardwareControls](#713-struct-hardwarecontrols) from a camera.
- Its Calibration tab works with cndcam_rectify and cndcam_calibstore, and it filters depth with cndcam_depthfilter.

| Item | Description |
|---|---|
| struct [ViewerOptions](#711-struct-vieweroptions) | Window settings |
| struct [HardwareControlRange](#712-struct-hardwarecontrolrange) | Range of a camera control |
| struct [HardwareControls](#713-struct-hardwarecontrols) | Camera controls shown in the Controls panel |
| struct [DeviceEntry](#714-struct-deviceentry) | One row of a device list |
| struct [DeviceSelector](#715-struct-deviceselector) | A selectable device list |
| struct [OptionControl](#716-struct-optioncontrol) | A drop-down |
| struct [ActionControl](#717-struct-actioncontrol) | A button |
| struct [TextControl](#718-struct-textcontrol) | A text field |
| struct [InfoRow](#719-struct-inforow) | One entry of the Log strip |
| struct [InfoSection](#7110-struct-infosection) | One line of the Log strip |
| struct [SessionBar](#7111-struct-sessionbar) | Session buttons and the view tab bar |
| class [ImageViewer](#7112-class-imageviewer) | The viewer window |
| struct [AboutInfo](#7113-struct-aboutinfo) | About panel content |
| struct [SparseModeControls](#7114-struct-sparsemodecontrols) | Sparse mode controls and callbacks |

---

#### 7.1.1 struct ViewerOptions

| Type | Member | Description |
|---|---|---|
| std::string | title | Window title |
| int | width, height | Window size |
| bool | show_color, show_depth | Color and depth panels |
| bool | show_3d | 3D point cloud panel |
| bool | show_sparse | Sparse view button. Controls come from SparseModeControls; an empty slider list displays an unsupported notice |
| double | depth_max_m | Upper limit of the depth colormap (m) |
| double | depth_min_m | Starting minimum of the Threshold filter (m) |

---

#### 7.1.2 struct HardwareControlRange

| Type | Member | Description |
|---|---|---|
| float | min, max | Range |
| float | step | Step |
| float | def | Default |

---

#### 7.1.3 struct HardwareControls

Camera controls the Controls panel shows. Each is a callback; an unset one is not shown. makeHardwareControls()
fills it from a camera's capabilities.

| Type | Member | Description |
|---|---|---|
| std::function&lt;bool(bool&amp;)&gt; | get_auto_exposure | Auto exposure on or off |
| std::function&lt;void(bool)&gt; | set_auto_exposure | |
| bool | exposure_tracks_auto | False: the exposure getter returns the last value set while auto exposure runs |
| std::function&lt;bool(int&amp;)&gt; | get_exposure_us | Exposure time (µs). Left eye on a stereo pair |
| std::function&lt;bool([HardwareControlRange](#712-struct-hardwarecontrolrange)&amp;)&gt; | get_exposure_us_range | |
| std::function&lt;void(int)&gt; | set_exposure_us | |
| std::function&lt;bool(int&amp;)&gt; | get_gain | Gain. Left eye on a stereo pair |
| std::function&lt;bool([HardwareControlRange](#712-struct-hardwarecontrolrange)&amp;)&gt; | get_gain_range | |
| std::function&lt;void(int)&gt; | set_gain | |
| std::function&lt;bool(int&amp;)&gt; | get_right_exposure_us | Right eye of a stereo pair. Unset for a single sensor. The ranges are shared with the left eye |
| std::function&lt;void(int)&gt; | set_right_exposure_us | |
| std::function&lt;bool(int&amp;)&gt; | get_right_gain | |
| std::function&lt;void(int)&gt; | set_right_gain | |
| bool | white_balance_tracks_auto | As exposure_tracks_auto, for white balance |
| std::function&lt;bool(bool&amp;)&gt; | get_auto_white_balance | Auto white balance on or off |
| std::function&lt;void(bool)&gt; | set_auto_white_balance | |
| std::function&lt;bool(int&amp;)&gt; | get_white_balance_kelvin | Color temperature (K) |
| std::function&lt;bool([HardwareControlRange](#712-struct-hardwarecontrolrange)&amp;)&gt; | get_white_balance_kelvin_range | |
| std::function&lt;void(int)&gt; | set_white_balance_kelvin | |
| std::function&lt;bool(int&amp;)&gt; | get_power_line_frequency | Power line frequency |
| std::function&lt;void(int)&gt; | set_power_line_frequency | |
| std::function&lt;bool(std::vector&lt;std::pair&lt;int, std::string&gt;&gt;&amp;)&gt; | get_capture_modes | Capture modes as (id, label) |
| std::function&lt;bool(int&amp;)&gt; | get_capture_mode | Id of the current mode |
| std::function&lt;bool(int)&gt; | set_capture_mode | Switches by id. False when the switch failed |

Getters return false when the value cannot be read.

---

#### 7.1.4 struct DeviceEntry

| Type | Member | Description |
|---|---|---|
| std::string | label | Row text |
| bool | selected | Shown as selected |

---

#### 7.1.5 struct DeviceSelector

One selectable device list in the Controls panel. Until a row is selected, list_devices is called about once a
second to refresh the rows.

| Type | Member | Description |
|---|---|---|
| std::function&lt;std::vector&lt;[DeviceEntry](#714-struct-deviceentry)&gt;()&gt; | list_devices | Returns the rows |
| std::function&lt;void(int)&gt; | on_select | Called with the index of the clicked row |
| std::string | title | Section title, such as "Devices" or "Left Camera" |
| std::function&lt;bool()&gt; | visible | Asked once per frame; false hides the list. Unset: always shown |
| bool | refresh_while_selected | Keeps refreshing after a row is selected, keeping the selected row. Only for a list_devices that opens no device and keeps its row order. Default false |

---

#### 7.1.6 struct OptionControl

A labelled drop-down in the Controls panel. on_select may call setOptions() to rebuild the list, such as frame
rates that depend on a sensor mode.

| Type | Member | Description |
|---|---|---|
| std::string | label | Label |
| std::vector&lt;std::string&gt; | options | Rows |
| int | selected | Index of the selected row |
| std::function&lt;void(int)&gt; | on_select | Called with the newly picked index |
| std::string | before_action | Label of the button to sit directly above. Empty: with the other drop-downs |
| std::function&lt;bool()&gt; | visible | Asked once per frame; false hides it |

---

#### 7.1.7 struct ActionControl

A button in the Controls panel.

| Type | Member | Description |
|---|---|---|
| std::string | label | Button text |
| std::function&lt;void()&gt; | on_click | Called once per press |
| std::string | group | Empty: with the other buttons. Otherwise drawn at the bottom of the panel under a collapsing header of this name |
| std::function&lt;bool()&gt; | visible | Asked once per frame; false hides the button and the controls anchored to it |
| std::string | section | Within a group: a sub-heading the button sits under |
| std::function&lt;void(int)&gt; | on_click_count | Set: a count field is drawn beside the button, and a press calls this with the count instead of on_click |
| int | max_count | Largest count |
| int | count | Current count. The viewer keeps it |

---

#### 7.1.8 struct TextControl

A one-line text field in the Controls panel.

| Type | Member | Description |
|---|---|---|
| std::string | label | Label |
| std::string | text | Starting text |
| std::string | hint | Grayed text shown while the field is empty |
| std::function&lt;void(const std::string&)&gt; | on_change | Called on the main thread with the whole text after every edit |
| std::string | before_action | Label of the button to sit directly above. Empty: above the first button |
| std::function&lt;bool()&gt; | visible | Asked once per frame; false hides it |
| bool | browse | Draw a Browse button that opens a file picker |
| std::vector&lt;std::string&gt; | browse_extensions | Extensions the picker lists, such as ".png". Empty: every file |

---

#### 7.1.9 struct InfoRow

One entry of the Log strip.

| Type | Member | Description |
|---|---|---|
| std::string | label | Name |
| std::string | value | Value, already formatted |
| std::vector&lt;InfoRow&gt; | details | Entries shown in brackets after the value |

---

#### 7.1.10 struct InfoSection

One line of the Log strip, drawn after its title in brackets, such as [Performance].

| Type | Member | Description |
|---|---|---|
| std::string | title | Title |
| std::vector&lt;[InfoRow](#719-struct-inforow)&gt; | rows | Entries |

---

#### 7.1.11 struct SessionBar

Session buttons (such as CNS and CND) at the left of the toolbar, for an application that runs one of several
kinds of camera at a time. With one, the view buttons move to a tab bar under the toolbar.

| Type | Member | Description |
|---|---|---|
| std::vector&lt;std::string&gt; | sessions | Session names |
| int | current | Current session |
| std::function&lt;void(int)&gt; | on_select | Called on the main thread when another session is pressed |
| std::function&lt;bool(int)&gt; | session_enabled | Whether a session can be picked. Unset: every one |
| bool | tab_preview, tab_3d, tab_sparse, tab_calibration, tab_validation | Tabs to draw. A tab with nothing to show is drawn disabled |
| std::function&lt;bool()&gt; | preview_enabled | Unset: enabled once a stereo pair has arrived |
| std::function&lt;bool()&gt; | view2d_enabled | Unset: always |
| std::function&lt;bool()&gt; | view3d_enabled | Unset: while frames carry depth |
| std::function&lt;bool()&gt; | calibration_enabled | Unset: enabled once a rectification is published |
| std::function&lt;std::string()&gt; | confirm_switch | Asked when another session is pressed. Non-empty text is shown in a confirmation box, and on_select fires only on OK |

---

#### 7.1.12 class ImageViewer

The viewer window.

##### ImageViewer

<pre><code>explicit ImageViewer(const <a href="#711-struct-vieweroptions">ViewerOptions</a>&amp; opts = {});</code></pre>

Creates the viewer. The window is created by init(). Not copyable.

- **opts:** window settings.

##### init

<pre><code>bool init();</code></pre>

Creates the window, GL context, and ImGui.

##### shutdown

<pre><code>void shutdown();</code></pre>

Closes the window, GL context, and ImGui.

##### update

<pre><code>void update(const <a href="#9219-struct-frame">Frame</a>&amp; frame);</code></pre>

Gives a frame to show.

- **frame:** the frame to show.
- **Thread:** the main thread.

##### updateStereo

<pre><code>void updateStereo(const <a href="#9221-struct-stereoframe">StereoFrame</a>&amp; stereo);</code></pre>

Gives the raw pair for the Preview view.

- **stereo:** the pair to show.
- **Thread:** any thread, one call at a time.
- **Lifetime:** everything is copied before it returns.

##### spinOnce

<pre><code>bool spinOnce();</code></pre>

Handles events and draws when there is something new: a frame, input, or 100 ms gone by. With
nothing to do it waits up to 100 ms.

- **Returns:** false when the window closes.
- **Thread:** the main thread.

##### notifyFrame

<pre><code>void notifyFrame();</code></pre>

Wakes a waiting spinOnce().

- **Thread:** any thread.

##### setWindowTitle

<pre><code>void setWindowTitle(const std::string&amp; title);</code></pre>

Changes the window title.

- **title:** the window title.
- **Thread:** the main thread.
- **Call:** after init().

##### setDepthRange

<pre><code>void setDepthRange(double min_m, double max_m);</code></pre>

Sets the colormap and 3D range and the start of the 2D Threshold filter.

- **min_m, max_m:** the range (m). Applied when 0 <= min_m < max_m.
- **Thread:** the main thread.

##### setHoleFillUnavailable

<pre><code>void setHoleFillUnavailable(std::string reason);</code></pre>

Turns Post-Processing Hole Fill off in 2D and 3D, on the host and device paths, for a depth source that leaves no holes to fill. The box is greyed out and shows reason as its tooltip.

- **reason:** the tooltip text. Empty makes Hole Fill available again, with the user's last choice.
- **Thread:** the main thread.

##### setPreviewInfo

<pre><code>void setPreviewInfo(std::vector&lt;std::string&gt; lines);</code></pre>

Text drawn at the top left of the Preview view.

- **lines:** one entry per line.
- **Thread:** the main thread.

##### setView2DInfo

<pre><code>void setView2DInfo(std::vector&lt;std::string&gt; lines);</code></pre>

Text drawn at the top left of the 2D view.

- **lines:** one entry per line.
- **Thread:** the main thread.

##### setPreviewPanel

<pre><code>void setPreviewPanel(std::vector&lt;<a href="#7110-struct-infosection">InfoSection</a>&gt; sections);</code></pre>

The Log strip under the Preview view.

- **sections:** one line each.
- **Thread:** the main thread.

##### setView2DPanel

<pre><code>void setView2DPanel(std::vector&lt;<a href="#7110-struct-infosection">InfoSection</a>&gt; sections);</code></pre>

The Log strip under the 2D view. The 3D view shares it.

- **sections:** one line each.
- **Thread:** the main thread.

##### cudaUploadAvailable

<pre><code>bool cudaUploadAvailable() const;</code></pre>

Whether device frames go to GL directly. False means the camera must keep producing host images.

- **Call:** also before init().

##### View

<pre><code>enum class View { Preview, View2D, View3D };</code></pre>

The views the user can be on.

##### currentView

<pre><code>View currentView() const;</code></pre>

Returns the view the user is on, so a producer can skip work nothing is showing.

- **Thread:** any thread.

##### setCurrentView

<pre><code>void setCurrentView(View view);</code></pre>

Puts the user on a view, as a press of its button would.

- **view:** the view to show.
- **Thread:** the main thread.

##### setSessionBar

<pre><code>void setSessionBar(<a href="#7111-struct-sessionbar">SessionBar</a> bar);</code></pre>

The session buttons and tab bar.

- **bar:** the session buttons and tabs. An empty session list goes back to the plain toolbar.
- **Thread:** the main thread.

##### setStatusText

<pre><code>void setStatusText(std::string text);</code></pre>

One short line left of the session buttons, such as "Fail".

- **text:** the line.
- **Thread:** the main thread.

##### setOverlayText

<pre><code>void setOverlayText(std::string text);</code></pre>

A line shown centered over the views, such as "Opening...".

- **text:** the line.
- **Thread:** any thread.

##### hideOverlayOnFrame

<pre><code>void hideOverlayOnFrame();</code></pre>

Takes the overlay text down with the next update() or updateStereo() that brings a picture.

- **Thread:** any thread.

##### resetViewState

<pre><code>void resetViewState();</code></pre>

Goes back to how a fresh window starts, before showing a different camera: no picture, post-processing at its
defaults, no temporal history, nothing paused, the 3D view reset. The grid setting is kept.

- **Thread:** the main thread.

##### memoryUsage

<pre><code>std::vector&lt;<a href="#9222-struct-memoryitem">MemoryItem</a>&gt; memoryUsage() const;</code></pre>

Returns what the viewer holds to show frames.

- **Thread:** the main thread.

##### setHardwareControls

<pre><code>void setHardwareControls(<a href="#713-struct-hardwarecontrols">HardwareControls</a> controls);</code></pre>

Shows camera controls in the Controls panel.

- **controls:** the controls, such as from makeHardwareControls().

##### setDeviceSelector

<pre><code>void setDeviceSelector(<a href="#715-struct-deviceselector">DeviceSelector</a> selector);</code></pre>

A device list in the Controls panel. Same as setDeviceSelectors({selector}).

- **selector:** the device list.

##### setDeviceSelectors

<pre><code>void setDeviceSelectors(std::vector&lt;<a href="#715-struct-deviceselector">DeviceSelector</a>&gt; selectors);</code></pre>

Device lists in the Controls panel.

- **selectors:** the device lists, in panel order.

##### setOptions

<pre><code>void setOptions(std::vector&lt;<a href="#716-struct-optioncontrol">OptionControl</a>&gt; options);</code></pre>

Drop-downs in the Controls panel.

- **options:** the drop-downs.

##### setActions

<pre><code>void setActions(std::vector&lt;<a href="#717-struct-actioncontrol">ActionControl</a>&gt; actions);</code></pre>

Buttons in the Controls panel.

- **actions:** the buttons.

##### setTextFields

<pre><code>void setTextFields(std::vector&lt;<a href="#718-struct-textcontrol">TextControl</a>&gt; fields);</code></pre>

Text fields in the Controls panel.

- **fields:** the text fields.

##### setSourceSelector

<pre><code>void setSourceSelector(<a href="#716-struct-optioncontrol">OptionControl</a> selector);</code></pre>

A choice drawn at the top of the Controls panel as a row of radio buttons, such as Source: Device | Image Pair.

- **selector:** the choice. Empty options draw nothing.
- **Thread:** the main thread.

##### setAboutInfo

<pre><code>void setAboutInfo(<a href="#7113-struct-aboutinfo">AboutInfo</a> info);</code></pre>

Content of the About window. Drawn only with a session bar.

- **info:** the content. An empty title removes the (i) button.
- **Thread:** the main thread.

##### setSparseModeControls

<pre><code>void setSparseModeControls(<a href="#7114-struct-sparsemodecontrols">SparseModeControls</a> controls);</code></pre>

The panel of the Sparse view.

- **controls:** the controls. With no sliders, the view shows that the feature is not supported.
- **Thread:** the main thread.

##### Example

Continues the [2.2.1](#221-class-idepthcamera) example, after open() and before the capture loop: cam.

```cpp
cndcam::viewer::ImageViewer viewer;
if (!viewer.init()) return 1;
viewer.setHardwareControls(cndcam::viewer::makeHardwareControls(*cam));
while (viewer.spinOnce()) {
    cndcam::Frame f;
    if (cam->grab(f)) viewer.update(f);
}
viewer.shutdown();
```

#### 7.1.13 struct AboutInfo

Content of the About window, passed to setAboutInfo().

| Type | Member | Description |
|---|---|---|
| std::string | title, subtitle | Heading and secondary text |
| std::vector&lt;[InfoSection](#7110-struct-infosection)&gt; | sections | Information groups |
| std::string | footer | Footer text |

#### 7.1.14 struct SparseModeControls

Controls of the Sparse view, passed to setSparseModeControls().
Callbacks run on the GUI thread. Returning false leaves the panel unchanged.

| Type | Member | Description |
|---|---|---|
| std::vector&lt;Slider&gt; | sliders | Each Slider contains std::string label and int min, max, value |
| bool | enabled | Initial enable state |
| std::function&lt;bool(bool, std::vector&lt;int&gt;&amp;)&gt; | on_enable | Applies Enable; may return replacement slider values, or an empty vector to keep them |
| std::function&lt;bool(int, int)&gt; | on_change | Applies a slider index and value |
| std::function&lt;bool(std::vector&lt;int&gt;&amp;)&gt; | on_reset | Restores saved values and returns them |
| std::function&lt;bool(const std::vector&lt;int&gt;&amp;)&gt; | on_save | Saves the slider values |
| std::function&lt;bool(std::vector&lt;int&gt;&amp;)&gt; | on_factory_reset | Factory Reset button. Restores the camera's defaults and returns them. Unset: no button |

The sliders and the buttons accept input only while enabled.

### 7.2 image_viewer_depthcam_controls.hpp

Builds the [HardwareControls](#713-struct-hardwarecontrols) of ImageViewer from a camera's capabilities. Namespace cndcam::viewer. All functions are inline.

- The application builds the controls of an [IDepthCamera](#221-class-idepthcamera) or
  [IStereoRawSource](#231-class-istereorawsource) with these functions for ImageViewer.
- It wires them to the camera's capabilities, such as [ICaptureModeControl](#2414-class-icapturemodecontrol) and
  [IExposureControl](#2415-class-iexposurecontrol).

| Item | Description |
|---|---|
| [makeHardwareControls](#721-makehardwarecontrols) | Builds [HardwareControls](#713-struct-hardwarecontrols) from a camera |
| [fillCaptureModes](#722-fillcapturemodes) | Fills the capture-mode callbacks |
| [fillImageControls](#723-fillimagecontrols) | Fills the exposure and white balance callbacks |
| [toHardwareControlRange](#724-tohardwarecontrolrange) | Converts a [ControlRange](#2411-struct-controlrange) |
| [readHardwareControlRange](#725-readhardwarecontrolrange) | Reads a range through a getter |
| [supportsHardwareValue](#726-supportshardwarevalue) | Whether a value getter answers |
| [supportsHardwareRange](#727-supportshardwarerange) | Whether a range getter answers |
| [supportsHardwareControl](#728-supportshardwarecontrol) | Whether a value or range getter answers |

---

#### 7.2.1 makeHardwareControls

<pre><code><a href="#713-struct-hardwarecontrols">HardwareControls</a> makeHardwareControls(<a href="#221-class-idepthcamera">IDepthCamera</a>&amp; cam);
<a href="#713-struct-hardwarecontrols">HardwareControls</a> makeHardwareControls(<a href="#231-class-istereorawsource">IStereoRawSource</a>&amp; src);</code></pre>

Builds the controls a camera supports. For an [IDepthCamera](#221-class-idepthcamera): capture modes, exposure, white
balance, and power line frequency. For an [IStereoRawSource](#231-class-istereorawsource): capture modes, exposure, and
white balance.

- **cam, src:** an open camera.

---

#### 7.2.2 fillCaptureModes

<pre><code>template &lt;class Source&gt; void fillCaptureModes(<a href="#713-struct-hardwarecontrols">HardwareControls</a>&amp; hw, Source&amp; src);</code></pre>

Fills the capture-mode callbacks.

- **hw:** the controls to fill.
- **src:** the camera. Without [ICaptureModeControl](#2414-class-icapturemodecontrol) the callbacks stay unset.

---

#### 7.2.3 fillImageControls

<pre><code>template &lt;class Source&gt; void fillImageControls(<a href="#713-struct-hardwarecontrols">HardwareControls</a>&amp; hw, Source&amp; src);</code></pre>

Fills the exposure and white balance callbacks.

- **hw:** the controls to fill.
- **src:** the camera. Without [IExposureControl](#2415-class-iexposurecontrol) or
  [IWhiteBalanceControl](#2418-class-iwhitebalancecontrol), those callbacks stay unset.

---

#### 7.2.4 toHardwareControlRange

<pre><code><a href="#712-struct-hardwarecontrolrange">HardwareControlRange</a> toHardwareControlRange(const <a href="#2411-struct-controlrange">ControlRange</a>&amp; range);</code></pre>

Converts a capability range to the viewer's range.

- **range:** the capability range.

---

#### 7.2.5 readHardwareControlRange

<pre><code>template &lt;class Control&gt;
bool readHardwareControlRange(Control* control, bool (Control::*getter)(<a href="#2411-struct-controlrange">ControlRange</a>&amp;),
                              <a href="#712-struct-hardwarecontrolrange">HardwareControlRange</a>&amp; range);</code></pre>

Calls a range getter of a capability and converts the result.

- **control:** the capability to query.
- **getter:** the range getter to call.
- **range:** receives the converted range.

---

#### 7.2.6 supportsHardwareValue

<pre><code>template &lt;class Control, class Value&gt;
bool supportsHardwareValue(Control* control, bool (Control::*getter)(Value&amp;));</code></pre>

Returns whether a value getter returns true.

- **control:** the capability to query.
- **getter:** the value getter.

---

#### 7.2.7 supportsHardwareRange

<pre><code>template &lt;class Control&gt;
bool supportsHardwareRange(Control* control, bool (Control::*getter)(<a href="#2411-struct-controlrange">ControlRange</a>&amp;));</code></pre>

Returns whether a range getter returns true.

- **control:** the capability to query.
- **getter:** the range getter.

---

#### 7.2.8 supportsHardwareControl

<pre><code>template &lt;class Control, class Value&gt;
bool supportsHardwareControl(Control* control, bool (Control::*value_getter)(Value&amp;),
                             bool (Control::*range_getter)(<a href="#2411-struct-controlrange">ControlRange</a>&amp;));</code></pre>

Returns whether the value getter or the range getter returns true.

- **control:** the capability to query.
- **value_getter:** the value getter.
- **range_getter:** the range getter.

## 8. cndcam_depthcam_c

Opening a CND camera and receiving frames from C. CNS cameras and depth computation are not in the C API. List
CXX in the project's languages.

| Package | Target | Header directory |
|---|---|---|
| cndcam_depthcam | cndcam::depthcam_c | src/cndcam_depthcam/c_api/include/cndcam/ |

Call relationships of this module:

<p align="center"><img src="images/api_reference/api_module_depthcam_c.png" alt="cndcam_depthcam_c" width="1248"></p>

- A C application opens a CND camera through a handle and grabs frames from it.
- The handle holds an [IDepthCamera](#221-class-idepthcamera) created with [factory.hpp](#21-factoryhpp) of
  cndcam_depthcam.

### 8.1 cndcam_c.h

Opens a CND camera and grabs frames from C.

- A C application opens a CND camera and grabs frames with these functions.
- They create the camera with [factory.hpp](#21-factoryhpp) and open, grab from, and close it through
  [IDepthCamera](#221-class-idepthcamera).

| Item | Description |
|---|---|
| [cndcam_format_t](#811-cndcam_format_t) | Pixel formats |
| [cndcam_model_t](#812-cndcam_model_t) | Camera models |
| [cndcam_frame_t](#813-cndcam_frame_t) | One received frame |
| [cndcam_camera_t](#814-cndcam_camera_t) | Camera handle |
| [cndcam_create](#815-cndcam_create) | Creates a handle |
| [cndcam_destroy](#816-cndcam_destroy) | Releases a handle |
| [cndcam_open](#817-cndcam_open) | Opens the device |
| [cndcam_close](#818-cndcam_close) | Closes the device |
| [cndcam_is_open](#819-cndcam_is_open) | Whether the device is open |
| [cndcam_grab](#8110-cndcam_grab) | Receives a frame |
| [Status and Logging](#8111-status-and-logging) | Error queries, status codes, and logging callbacks |

---

#### 8.1.1 cndcam_format_t

Enum of pixel formats. The meanings are those of [PixelFormat](#911-enum-class-pixelformat).

| Value | Description |
|---|---|
| CNDCAM_FMT_UNKNOWN | Not set |
| CNDCAM_FMT_BGR8, CNDCAM_FMT_RGB8 | 8-bit × 3 color |
| CNDCAM_FMT_YUYV | 4:2:2 packed color |
| CNDCAM_FMT_NV12 | 4:2:0 semi-planar color |
| CNDCAM_FMT_GRAY8 | 8-bit × 1 |
| CNDCAM_FMT_Z16 | 16-bit depth |
| CNDCAM_FMT_F32 | 32-bit float depth (DEPTH_F32) |

---

#### 8.1.2 cndcam_model_t

Enum of camera models.

| Value | Description |
|---|---|
| CNDCAM_MODEL_CND100, CNDCAM_MODEL_CND110 | CND models |
| CNDCAM_MODEL_CNS100, CNDCAM_MODEL_CNS101 | CNS models. Not openable through the C API |

---

#### 8.1.3 cndcam_frame_t

Struct of one received frame. The pointers belong to the handle and are valid until the next cndcam_grab(),
cndcam_close(), or cndcam_destroy().

| Type | Member | Description |
|---|---|---|
| const uint8_t\* | color_data | First color pixel |
| int | color_width, color_height, color_stride | Color size and bytes per row |
| int | color_format | [cndcam_format_t](#811-cndcam_format_t) |
| const uint8_t\* | depth_data | First depth pixel |
| int | depth_width, depth_height, depth_stride | Depth size and bytes per row |
| int | depth_format | [cndcam_format_t](#811-cndcam_format_t) |
| double | fx, fy, cx, cy | Camera model of depth |
| double | depth_scale | Z16 value to meters |
| uint64_t | timestamp_ns, seq | Frame time and number |

---

#### 8.1.4 cndcam_camera_t

<pre><code>typedef struct cndcam_camera* cndcam_camera_t;</code></pre>

Opaque camera handle.

---

#### 8.1.5 cndcam_create

<pre><code><a href="#814-cndcam_camera_t">cndcam_camera_t</a> cndcam_create(const char* backend);</code></pre>

Creates a handle.

- **backend:** "cnd100", "cnd110", or "cnd_usb".
- **Returns:** the handle, or NULL for an unknown name.

---

#### 8.1.6 cndcam_destroy

<pre><code>void cndcam_destroy(<a href="#814-cndcam_camera_t">cndcam_camera_t</a> cam);</code></pre>

Releases a handle.

- **cam:** the handle.

---

#### 8.1.7 cndcam_open

<pre><code>int cndcam_open(<a href="#814-cndcam_camera_t">cndcam_camera_t</a> cam, <a href="#812-cndcam_model_t">cndcam_model_t</a> model,
                int width, int height, int fps, const char* serial);</code></pre>

Opens the device.

- **cam:** the handle.
- **model:** the camera model.
- **width, height, fps:** 0 for the defaults.
- **serial:** NULL for the first device.
- **Returns:** 0 on success. On failure, one of these negative [status codes](#8111-status-and-logging).
  - -1 (InvalidParam): cam is NULL.
  - -11 (InternalError): an exception was thrown inside.
  - Any other value: the negated code [IDepthCamera](#221-class-idepthcamera)::openDevice() returned.

---

#### 8.1.8 cndcam_close

<pre><code>void cndcam_close(<a href="#814-cndcam_camera_t">cndcam_camera_t</a> cam);</code></pre>

Closes the device.

- **cam:** the handle.

---

#### 8.1.9 cndcam_is_open

<pre><code>int cndcam_is_open(<a href="#814-cndcam_camera_t">cndcam_camera_t</a> cam);</code></pre>

Returns whether the device is open.

- **cam:** the handle.
- **Returns:** 1 when open, 0 otherwise.

---

#### 8.1.10 cndcam_grab

<pre><code>int cndcam_grab(<a href="#814-cndcam_camera_t">cndcam_camera_t</a> cam, <a href="#813-cndcam_frame_t">cndcam_frame_t</a>* out);</code></pre>

Waits for the next frame.

- **cam:** the handle.
- **out:** receives the frame. Its pointers are valid until the next cndcam_grab(), cndcam_close(), or cndcam_destroy().
- **Returns:** 0 on success. On failure, one of these negative [status codes](#8111-status-and-logging).
  - -1 (InvalidParam): cam or out is NULL.
  - -11 (InternalError): an exception was thrown inside.
  - Any other value: the negated code [IDepthCamera](#221-class-idepthcamera)::grabFrame() returned.

##### Example

```c
cndcam_camera_t cam = cndcam_create("cnd110");
if (cam && cndcam_open(cam, CNDCAM_MODEL_CND110, 0, 0, 0, NULL) == 0) {
    cndcam_frame_t frame;
    if (cndcam_grab(cam, &frame) == 0)
        printf("depth %dx%d\n", frame.depth_width, frame.depth_height);
    cndcam_close(cam);
}
cndcam_destroy(cam);
```

#### 8.1.11 Status and Logging

cndcam_open() and cndcam_grab() return 0 on success or -status on failure.

| cndcam_status_t | Value | Meaning |
|---|---|---|
| CNDCAM_OK | 0 | Success |
| CNDCAM_ERR_INVALID_PARAM | 1 | Invalid parameter |
| CNDCAM_ERR_DEVICE_NOT_FOUND | 2 | Device not found |
| CNDCAM_ERR_DEVICE_BUSY | 3 | Device busy |
| CNDCAM_ERR_PERMISSION | 4 | Permission denied |
| CNDCAM_ERR_TIMEOUT | 5 | Timeout |
| CNDCAM_ERR_BACKEND | 6 | Backend failure |
| CNDCAM_ERR_NOT_SUPPORTED | 7 | Unsupported operation |
| CNDCAM_ERR_DISCONNECTED | 8 | Device disconnected |
| CNDCAM_ERR_IO | 9 | I/O failure |
| CNDCAM_ERR_CALIB | 10 | Calibration failure |
| CNDCAM_ERR_INTERNAL | 11 | Internal failure |

```c
const char* cndcam_status_name(int status);
int cndcam_last_status(cndcam_camera_t camera);
int cndcam_last_system_code(cndcam_camera_t camera);
const char* cndcam_last_message(cndcam_camera_t camera);
typedef void (*cndcam_log_fn)(int level, const char* tag, const char* message, void* user);
void cndcam_set_log_callback(cndcam_log_fn fn, void* user);
void cndcam_set_log_level(int level);
```

cndcam_status_name() accepts either sign. cndcam_last_status() returns the positive
status code. Passing NULL to the last-error getters reads the calling thread's last
failure, including creation failures. The message is never NULL and is valid until
the next call affecting that handle or thread; copy it if it must be retained.

The logging callback may run on any thread and must be thread-safe. Its strings are
valid during the callback. NULL restores console logging. Levels are Trace=0,
Debug=1, Info=2, Warn=3, Error=4, Fatal=5, Off=6; see [logging.hpp](#99-logginghpp).

## 9. cndcam_core

Header-only module with the types every module shares. It is part of the other targets and does not need to
be linked directly.

| Package | Target | Header directory |
|---|---|---|
| cndcam_core | cndcam::core | src/cndcam_core/include/cndcam/ |

Headers: image_buffer.hpp, types.hpp, stereo_calibration.hpp, depth_metrics.hpp,
[isp_config.hpp](#97-isp_confighpp), [status.hpp](#98-statushpp), [logging.hpp](#99-logginghpp),
build_config.hpp

build_config.hpp is generated when the SDK is configured and installed with the headers.
`CNDCAM_WITH_SWISP` is 1 in a build with the Nexell SW ISP and 0 otherwise; isp_config.hpp,
isp_config_io.hpp, StereoOpenParams::isp and IStereoIspControl exist only when it is 1.

### 9.1 image_buffer.hpp

Pixel buffers.

- Every module and the application pass images in it.

| Item | Description |
|---|---|
| enum class [PixelFormat](#911-enum-class-pixelformat) | Pixel format of an [ImageBuffer](#912-struct-imagebuffer) |
| struct [ImageBuffer](#912-struct-imagebuffer) | A non-owning view of host pixel memory |
| struct [CudaImageBuffer](#913-struct-cudaimagebuffer) | The same view for CUDA pitch-linear device memory |

---

#### 9.1.1 enum class PixelFormat

Pixel format of an [ImageBuffer](#912-struct-imagebuffer).

| Value | Description |
|---|---|
| Unknown | Not set |
| BGR8, RGB8 | 8-bit × 3 color |
| YUYV | 4:2:2 packed color |
| NV12 | 4:2:0 semi-planar color |
| GRAY8 | 8-bit × 1. Grayscale image or confidence map |
| Z16 | 16-bit unsigned depth. Multiply by depth_scale for meters |
| DEPTH_F32 | 32-bit float depth in meters |
| BAYER_GRBG16, BAYER_RGGB16, BAYER_BGGR16, BAYER_GBRG16 | Raw CFA before the ISP, one photosite per 16-bit container |
| DISPARITY_F32 | 32-bit float disparity in model output pixels |

Bayer samples are MSB-aligned: 10-bit data saturates at 1023 << 6. The name gives the color of the top-left
pixel (the V4L2 fourcc convention), which differs from OpenCV's naming: BAYER_GBRG16 is BayerGR to
cv::cvtColor.

---

#### 9.1.2 struct ImageBuffer

A non-owning view of host pixel memory. See [9.6](#96-memory-ownership) for how long it is valid.

| Type | Member | Description |
|---|---|---|
| const uint8_t\* | data | First pixel. Not owned |
| int | width, height | Size in pixels |
| int | stride | Bytes per row, padding included |
| [PixelFormat](#911-enum-class-pixelformat) | format | Pixel format |

| Function | Description |
|---|---|
| bool empty() const | True when data is null or the size is 0 |

Reading pixel (x, y) of a Z16 image buf:

```cpp
const auto* row = reinterpret_cast<const uint16_t*>(buf.data + y * buf.stride);
uint16_t value = row[x];
```

---

#### 9.1.3 struct CudaImageBuffer

The same view for CUDA pitch-linear device memory. Filled only in builds with CUDA.

| Type | Member | Description |
|---|---|---|
| const void\* | data | First pixel in device memory. Not owned |
| int | width, height | Size in pixels |
| int | stride | Bytes per row |
| [PixelFormat](#911-enum-class-pixelformat) | format | Pixel format |
| int | device_id | CUDA device |

| Function | Description |
|---|---|
| bool empty() const | True when data is null or the size is 0 |

### 9.2 types.hpp

Device models, open parameters, frames, and camera models.

- The application and every module use these types for models, open parameters, and frames.

| Item | Description |
|---|---|
| enum class [DeviceModel](#921-enum-class-devicemodel-devicefamily), [DeviceFamily](#921-enum-class-devicemodel-devicefamily) | Camera model and family |
| enum class [DeviceKind](#922-enum-class-devicekind-backendkind), [BackendKind](#922-enum-class-devicekind-backendkind) | What a model outputs, and the backend that opens it |
| struct [ProductProfile](#923-struct-productprofile) | The fixed properties of a model |
| [toString](#924-tostring) | Returns the name of a kind or backend |
| [getProductProfile](#925-getproductprofile) | Returns the profile of a model |
| [defaultModelForFamily](#926-defaultmodelforfamily) | Returns CND100 for CND and CNS100 for CNS |
| enum class [DistortionModel](#927-enum-class-distortionmodel) | Lens distortion model |
| enum class [CalibrationSource](#928-enum-class-calibrationsource) | Where a camera model came from |
| [toString](#929-tostring) | Returns "host file", "device flash", "device eeprom", "estimated", or "unknown" |
| [isMeasured](#9210-ismeasured) | Returns true for HostFile, DeviceFlash, and DeviceEeprom |
| struct [Intrinsics](#9211-struct-intrinsics) | A pinhole camera model |
| struct [OpenParams](#9212-struct-openparams) | Parameters of [IDepthCamera](#221-class-idepthcamera)::open() |
| struct [StereoOpenParams](#9213-struct-stereoopenparams) | Parameters of [IStereoRawSource](#231-class-istereorawsource)::open() |
| [resolveOpenParams](#9214-resolveopenparams) | Returns user with the fields left at 0 filled from the model's [ProductProfile](#923-struct-productprofile) |
| [resolveStereoOpenParams](#9215-resolvestereoopenparams) | Returns user with the size and frame rate left at 0 filled from the model's [ProductProfile](#923-struct-productprofile) |
| [defaultValidationCriteria](#9216-defaultvalidationcriteria) | Returns criteria with the plausible range taken from the model's [ProductProfile](#923-struct-productprofile) |
| struct [FrameMeta](#9217-struct-framemeta) | The base of [Frame](#9219-struct-frame) and [StereoFrame](#9221-struct-stereoframe) |
| struct [StereoCaptureMeta](#9218-struct-stereocapturemeta) | Per-sensor capture metadata of a stereo pair |
| struct [Frame](#9219-struct-frame) | Color and depth of one frame |
| struct [StereoIntrinsics](#9220-struct-stereointrinsics) | Left and right camera models of a stereo pair |
| struct [StereoFrame](#9221-struct-stereoframe) | A synchronized left and right pair |
| struct [MemoryItem](#9222-struct-memoryitem) | One entry of the memory reports returned by memoryUsage() functions |
| enum class [DepthComputeDevice](#9223-enum-class-depthcomputedevice) | Where a host stereo engine computed the depth of a frame |

---

#### 9.2.1 enum class DeviceModel, DeviceFamily

Camera model and family.

| Enum | Values |
|---|---|
| DeviceModel | CND100, CND110, CNS100, CNS101 |
| DeviceFamily | CND, CNS |

---

#### 9.2.2 enum class DeviceKind, BackendKind

What a model outputs, and the backend that opens it.

| Enum | Value | Description |
|---|---|---|
| DeviceKind | DepthCamera | Outputs depth. Opened as [IDepthCamera](#221-class-idepthcamera) |
| | StereoSource | Outputs a left and right pair. Opened as IStereoRawSource |
| BackendKind | Dcam | CND camera over USB |
| | GmslStereo | CNS camera over GMSL |
| | Synthetic | Generated stereo pairs |
| | ImagePair | Left and right image files |

---

#### 9.2.3 struct ProductProfile

The fixed properties of a model. getProductProfile() returns one per [DeviceModel](#921-enum-class-devicemodel-devicefamily).

| Type | Member | Description |
|---|---|---|
| [DeviceModel](#921-enum-class-devicemodel-devicefamily) | model | The model this profile describes<br>CND100, CND110, CNS100, CNS101 |
| [DeviceFamily](#921-enum-class-devicemodel-devicefamily) | family | Family the model belongs to<br>CND: depth computed in the camera<br>CNS: left and right images, depth computed on the host |
| [DeviceKind](#922-enum-class-devicekind-backendkind) | kind | What the model outputs<br>DepthCamera: color and depth, opened with createDepthCamera()<br>StereoSource: left and right images, opened with createStereoRawSource() |
| [BackendKind](#922-enum-class-devicekind-backendkind) | backend | Backend the factory functions create for the model<br>Dcam: CND camera over USB<br>GmslStereo: CNS camera over GMSL |
| int | default_width, default_height, default_fps | Size and frame rate open() uses when [OpenParams](#9212-struct-openparams) or [StereoOpenParams](#9213-struct-stereoopenparams) leaves them at 0 |
| double | baseline_m | Nominal distance between the two lenses (m)<br>Used when no measured calibration is available |
| double | min_depth_m, max_depth_m | Nominal depth range (m)<br>Used by defaultValidationCriteria() |
| bool | default_align_to_color | Value resolveOpenParams() puts in [OpenParams](#9212-struct-openparams)::align_to_color when it is left at its default |
| const char\* | calibration_profile | Calibration file path<br>Empty for every model |
| const char\* | depth_preset | Depth preset for the model<br>Empty for every model |
| const char\* | default_left_node, default_right_node | Default stereo device nodes; CNS uses left 101, right 100 |

---

#### 9.2.4 toString

<pre><code>std::string_view toString(<a href="#922-enum-class-devicekind-backendkind">DeviceKind</a> kind);
std::string_view toString(<a href="#922-enum-class-devicekind-backendkind">BackendKind</a> backend);</code></pre>

Returns the name of a kind or backend.

- **kind, backend:** the kind or backend.

---

#### 9.2.5 getProductProfile

<pre><code>const <a href="#923-struct-productprofile">ProductProfile</a>&amp; getProductProfile(<a href="#921-enum-class-devicemodel-devicefamily">DeviceModel</a> model);</code></pre>

Returns the profile of a model.

- **model:** the camera model.

---

#### 9.2.6 defaultModelForFamily

<pre><code><a href="#921-enum-class-devicemodel-devicefamily">DeviceModel</a> defaultModelForFamily(<a href="#921-enum-class-devicemodel-devicefamily">DeviceFamily</a> family);</code></pre>

Returns CND100 for CND and CNS100 for CNS.

- **family:** the product family.

---

#### 9.2.7 enum class DistortionModel

Lens distortion model.

| Value | Description |
|---|---|
| None | No distortion, or already rectified |
| PlumbBob | Five Brown-Conrady coefficients (k1, k2, p1, p2, k3) |
| RationalPolynomial | Eight coefficients |
| Equidistant | Fisheye (Kannala-Brandt) |

---

#### 9.2.8 enum class CalibrationSource

Where a camera model came from.

| Value | Description |
|---|---|
| Unknown | Not stated |
| Estimated | Derived from the image size. Not measured |
| HostFile | Calibration file on the host |
| DeviceFlash | Flash of a CND camera |
| DeviceEeprom | EEPROM of a CNS camera |

---

#### 9.2.9 toString

<pre><code>const char* toString(<a href="#928-enum-class-calibrationsource">CalibrationSource</a> s);</code></pre>

Returns "host file", "device flash", "device eeprom", "estimated", or "unknown".

- **s:** the source.

---

#### 9.2.10 isMeasured

<pre><code>bool isMeasured(<a href="#928-enum-class-calibrationsource">CalibrationSource</a> s);</code></pre>

Returns true for HostFile, DeviceFlash, and DeviceEeprom. Check it before metric work such as point clouds or
distance measurement.

- **s:** the source.

---

#### 9.2.11 struct Intrinsics

A pinhole camera model.

| Type | Member | Description |
|---|---|---|
| int | width, height | Image size the model applies to |
| double | fx, fy | Focal length (px) |
| double | cx, cy | Principal point (px) |
| double | depth_scale | Z16 value to meters |
| [DistortionModel](#927-enum-class-distortionmodel) | distortion_model | Distortion model |
| double | distortion[5] | k1, k2, p1, p2, k3 |
| [CalibrationSource](#928-enum-class-calibrationsource) | calibration_source | Where fx, fy, cx, cy came from |

---

#### 9.2.12 struct OpenParams

Parameters of [IDepthCamera](#221-class-idepthcamera)::open().

| Type | Member | Description |
|---|---|---|
| [DeviceModel](#921-enum-class-devicemodel-devicefamily) | model | Model. The device's own model is used when they differ |
| int | width, height | Depth resolution. 0 for the model's default |
| int | fps | Frame rate. 0 for the model's default |
| std::string | serial | Serial of the camera to open. Empty for the first device |
| bool | align_to_color | Align depth to color. Ignored by devices without support |

---

#### 9.2.13 struct StereoOpenParams

Parameters of [IStereoRawSource](#231-class-istereorawsource)::open(). Start from defaultOpenParams():
StereoOpenParams{} contains fallback ISP values; it does not load the product's shipped profiles.

| Type | Member | Description |
|---|---|---|
| [DeviceModel](#921-enum-class-devicemodel-devicefamily) | model | CNS100, CNS101 |
| int | width, height, fps | Size of one image and frame rate |
| std::string | left_serial, right_serial | Left and right devices, as device numbers such as "101". For image_pair, the image file paths |
| bool | swap_lr | Swap left and right outputs |
| [PixelFormat](#911-enum-class-pixelformat) | preferred_format | Output format. BGR8 or GRAY8 |
| int | sensor_mode | Driver mode index. -1 selects by width/height/fps. An explicit mode must agree with any requested size and frame rate |
| [IspConfig](#97-isp_confighpp) | isp | AE, AWB, color, tone, noise reduction, sharpening, and raw-plane output settings. Only when `CNDCAM_WITH_SWISP` is 1 |
| std::string | module_profile | SW ISP module profile path. Empty selects the installed profile (`profiles/cns/module.bin`); the released SW ISP takes no other (open fails with NotSupported) |
| std::string | white_balance_calibration | Overrides the module's AWB calibration file. Empty uses the module's file |
| std::string | usage_profile | Usage profile over the module profile: an installed one (`profiles/usage/view_low_light.yaml`, `view_high_light.yaml`) or one of the user's (`/var/lib/nexell_swisp/usage/<name>.yaml`). Empty: the module's (view_low_light). Changing it requires reopening; use defaultOpenParamsFor() to obtain its ISP settings |

---

#### 9.2.14 resolveOpenParams

<pre><code><a href="#9212-struct-openparams">OpenParams</a> resolveOpenParams(const <a href="#9212-struct-openparams">OpenParams</a>&amp; user);</code></pre>

Returns the parameters with the fields left at 0 filled from the model's [ProductProfile](#923-struct-productprofile).

- **user:** the parameters the application set.

---

#### 9.2.15 resolveStereoOpenParams

<pre><code><a href="#9213-struct-stereoopenparams">StereoOpenParams</a> resolveStereoOpenParams(const <a href="#9213-struct-stereoopenparams">StereoOpenParams</a>&amp; user);</code></pre>

Returns the parameters with the size and frame rate left at 0 filled from the model's [ProductProfile](#923-struct-productprofile).

- **user:** the parameters the application set.

---

#### 9.2.16 defaultValidationCriteria

<pre><code><a href="#942-struct-validationcriteria">ValidationCriteria</a> defaultValidationCriteria(<a href="#921-enum-class-devicemodel-devicefamily">DeviceModel</a> model);</code></pre>

Returns criteria with the plausible range taken from the model's [ProductProfile](#923-struct-productprofile).

- **model:** the camera model.

---

#### 9.2.17 struct FrameMeta

The base of [Frame](#9219-struct-frame) and [StereoFrame](#9221-struct-stereoframe).

| Type | Member | Description |
|---|---|---|
| uint64_t | timestamp_ns | Frame time (ns) |
| uint64_t | seq | Frame number, incremented by the camera |
| std::shared_ptr&lt;void&gt; | holder | Owner of the pixel memory. See 9.7 |

| Function | Description |
|---|---|
| void setCaptureMeta(uint64_t timestamp, uint64_t sequence) | Sets timestamp_ns and seq |
| void copyCaptureMetaFrom(const FrameMeta& other) | Copies timestamp_ns and seq from another frame |

---

#### 9.2.18 struct StereoCaptureMeta

Per-sensor capture metadata of a stereo pair. The fields use two clocks:

- left_timestamp_ns and right_timestamp_ns are stamped by the capture hardware and compare only with each other.
- The stage times, from left_wait_started_ns to right_downloaded_ns, are in steady_clock (CLOCK_MONOTONIC), not the
  clock of the hardware stamps. Differences between them are stage durations. 0 for a stage that did not run.
- ae_written_ns is in steady_clock but is not a stamp of this frame: the exposure loop runs on its own thread, and
  what it writes exposes a later frame.

| Type | Member | Description |
|---|---|---|
| bool | valid | Whether the hardware capture times are valid |
| uint32_t | isp_config_id | ISP configuration applied to this frame; 0 for the open-time configuration |
| uint64_t | left_timestamp_ns, right_timestamp_ns | Sensor capture times |
| uint64_t | left_sequence, right_sequence | Sensor frame numbers |
| uint64_t | pair_delta_ns | Difference between the two capture times |
| uint64_t | left_wait_started_ns, right_wait_started_ns | Waiting for a buffer began |
| uint64_t | left_dequeued_ns, right_dequeued_ns | Buffer taken from V4L2 |
| uint64_t | left_uploaded_ns, right_uploaded_ns | Raw plane on the GPU |
| uint64_t | left_processed_ns, right_processed_ns | Demosaic, black level, shading, and auto-exposure statistics done |
| uint64_t | left_downloaded_ns, right_downloaded_ns | Result back on the host |
| uint64_t | ae_written_ns | When auto exposure last wrote the sensor |
| int | sensor_gain_left, sensor_gain_right, sensor_gain_factor | Sensor gain read back, in driver units |
| AeDiagnostics | ae | Auto exposure state as of this frame |

**AeDiagnostics**

| Type | Member | Description |
|---|---|---|
| bool | active | Auto exposure running |
| int | state | 0: INIT, 1: SEARCH, 2: TRACK, 3: LOCK |
| bool | metered | This frame was measured |
| bool | committed | This frame wrote a new exposure |
| bool | at_limit | Off target with the exposure or gain at its limit |
| int | exposure_us, exposure_min_us, exposure_max_us | Exposure and its range (µs) |
| float | gain_x, gain_max_x | Gain set by the loop as a multiplier, and its ceiling. A ceiling of 1 means exposure time only |
| int | write_failures | Sensor writes the driver refused since the loop started |
| float | scene_log2 | log2 of the frame's mean, linear light, black level removed |
| float | target_log2 | Center of the target band, after key compensation (log2) |
| float | error_stops | How far outside the target band (stops); 0 inside it |
| float | worst_saturation | Clipped fraction in the worst zone |
| int | frames_dropped | Frames dropped by the loop |

---

#### 9.2.19 struct Frame

Color and depth of one frame. The output of [IDepthCamera](#221-class-idepthcamera) and [StereoPipeline](#512-class-stereopipeline). Any image may be empty; check
empty() before reading.

| Type | Member | Description |
|---|---|---|
| [ImageBuffer](#912-struct-imagebuffer) | color | Color image. Empty in depth-only modes |
| [ImageBuffer](#912-struct-imagebuffer) | color_right | Right image, in modes that output a pair with depth |
| [ImageBuffer](#912-struct-imagebuffer) | depth | Depth (Z16), as the device or depth engine produced it. The SDK applies no post-processing filter; see [6](#6-cndcam_depthfilter) |
| [ImageBuffer](#912-struct-imagebuffer) | confidence | Per-pixel confidence (GRAY8). 0: invalid or lowest, 255: highest |
| [CudaImageBuffer](#913-struct-cudaimagebuffer) | cuda_color, cuda_color_right, cuda_depth | The same images in device memory. See [9.6](#96-memory-ownership) |
| [Intrinsics](#9211-struct-intrinsics) | intrinsics | Camera model of depth |
| [StereoCaptureMeta](#9218-struct-stereocapturemeta) | stereo_capture | Capture metadata of the stereo pair |
| uint64_t | pipeline_started_ns, pipeline_rectified_ns, pipeline_depth_ns | [StereoPipeline](#512-class-stereopipeline) stage times. 0 outside [StereoPipeline](#512-class-stereopipeline) |
| [ImageBuffer](#912-struct-imagebuffer) | disparity | Engine disparity before quantization (DISPARITY_F32, px). May differ in size from depth |
| double | disparity_baseline_m | Rectified baseline (m). Set by the CND chip and host stereo; with intrinsics.fx it converts depth to disparity (d = fx × B / Z). 0 when unknown |
| [CudaImageBuffer](#913-struct-cudaimagebuffer) | cuda_disparity | The same disparity in device memory, when the engine publishes it there (NSDNet with StereoParams::model_cuda_disparity_output) |
| [DepthComputeDevice](#9223-enum-class-depthcomputedevice) | depth_compute | Where the depth engine ran for this frame. Set by the SGBM engine |

---

#### 9.2.20 struct StereoIntrinsics

Left and right camera models of a stereo pair.

| Type | Member | Description |
|---|---|---|
| [Intrinsics](#9211-struct-intrinsics) | left, right | Left and right camera models |
| double | baseline_m | Distance between the cameras (m) |
| [CalibrationSource](#928-enum-class-calibrationsource) | calibration_source | Where the whole stereo model came from, baseline included |

---

#### 9.2.21 struct StereoFrame

A synchronized left and right pair. The output of [IStereoRawSource](#231-class-istereorawsource) and an input of [StereoPipeline](#512-class-stereopipeline).

| Type | Member | Description |
|---|---|---|
| [ImageBuffer](#912-struct-imagebuffer) | left, right | Left and right images, normally before rectification (BGR8 or GRAY8). See 2.3.1 grab() |
| [CudaImageBuffer](#913-struct-cudaimagebuffer) | cuda_left, cuda_right | The same images in device memory. See [9.6](#96-memory-ownership) |
| [StereoIntrinsics](#9220-struct-stereointrinsics) | intrinsics | Left and right camera models and baseline |
| [StereoCaptureMeta](#9218-struct-stereocapturemeta) | capture | Capture metadata |
| [ImageBuffer](#912-struct-imagebuffer) | raw_left, raw_right | Bayer images before the ISP. Filled only with [StereoOpenParams](#9213-struct-stereoopenparams)::isp.want_raw at open, or after open by [IStereoRawPlanes](#2426-class-istereorawplanes)::setWantRaw() or [IStereoIspControl](#24210-class-istereoispcontrol)::setIspConfig(), from the next grab |

---

#### 9.2.22 struct MemoryItem

One entry of the memory reports returned by memoryUsage() functions.

| Type | Member | Description |
|---|---|---|
| std::string | name | Buffer name |
| std::size_t | bytes | All count buffers together |
| int | count | Number of buffers |
| bool | host | true: host memory. false: device memory |

---

#### 9.2.23 enum class DepthComputeDevice

Where a host stereo engine computed the depth of a frame ([Frame](#9219-struct-frame)::depth_compute).

| Value | Description |
|---|---|
| Unknown = 0 | Not reported: a camera that measures depth itself, or an engine that does not say |
| Cpu = 1 | CPU |
| Cuda = 2 | CUDA |

### 9.3 stereo_calibration.hpp

The stereo camera model every backend reports. Lengths are in meters. Reading and writing files is in
[4.1](#41-rectify_paramshpp).

- cndcam_depthcam, cndcam_calibstore, and cndcam_imageviewer read a module's calibration into it.
- cndcam_rectify computes rectify parameters from it.

| Item | Description |
|---|---|
| struct [CameraIntrinsics](#931-struct-cameraintrinsics) | Camera model with up to eight distortion coefficients |
| struct [CalibrationIdentity](#932-struct-calibrationidentity) | Which calibration this is |
| [kQualityNotMeasured](#933-kqualitynotmeasured) | Value of a quality item that was not measured |
| [isQualityMeasured](#934-isqualitymeasured) | Returns true when v >= 0 |
| struct [CalibrationQuality](#935-struct-calibrationquality) | Quality of the solve |
| struct [CalibrationModeQc](#936-struct-calibrationmodeqc) | QC of one mode |
| struct [CalibrationMode](#937-struct-calibrationmode) | One output resolution of a calibration |
| struct [RectifyCorrection](#938-struct-rectifycorrection) | A small correction to the right eye's rectification, measured by recalibration |
| struct [CalibrationCorrection](#939-struct-calibrationcorrection) | A correction stored with a calibration, and what measured it |
| struct [StereoCalibration](#9310-struct-stereocalibration) | A whole calibration file: one solve and the modes cropped from it |
| struct [StereoRectifyParams](#9311-struct-stereorectifyparams) | One mode of a calibration |

---

#### 9.3.1 struct CameraIntrinsics

Camera model with up to eight distortion coefficients.

| Type | Member | Description |
|---|---|---|
| int | width, height | Image size |
| double | fx, fy, cx, cy | Camera model (px) |
| double | dist[8] | Distortion coefficients |
| int | num_dist | Number of coefficients used |

---

#### 9.3.2 struct CalibrationIdentity

Which calibration this is.

| Type | Member | Description |
|---|---|---|
| int | format_version | File format version. 0 when not versioned |
| std::string | serial_num | Module serial |
| std::string | stereo_model | Model name |
| std::string | calibrated_at | Calibration time (ISO 8601 UTC) |
| [CalibrationSource](#928-enum-class-calibrationsource) | source | Where it was read from |

---

#### 9.3.3 kQualityNotMeasured

<pre><code>constexpr double kQualityNotMeasured = -1.0;</code></pre>

The value of a quality item that was not measured. Treat it as absent, not as a number to compare.

---

#### 9.3.4 isQualityMeasured

<pre><code>bool isQualityMeasured(double v);</code></pre>

Returns whether a quality item was measured.

- **v:** a quality value.
- **Returns:** true when v >= 0.

---

#### 9.3.5 struct CalibrationQuality

Quality of the solve. A value of [kQualityNotMeasured](#933-kqualitynotmeasured) was not measured.

| Type | Member | Description |
|---|---|---|
| int | num_views | Views used |
| double | rms_stereo | Stereo reprojection RMS |
| double | z_min_m, z_max_m | Board distance span (m) |
| double | dist_ratio_z | Distance ratio of the span |
| double | z_log_ks | Uniformity of the distances (0: log-uniform) |
| double | z_band_min | Smallest population among the distance bands |
| std::vector&lt;int&gt; | z_bands | Populations of the distance bands, near to far |
| bool | present | Whether the record exists |

---

#### 9.3.6 struct CalibrationModeQc

QC of one mode. Pairs are [left, right], [median, p95], or [rms, max].

| Type | Member | Description |
|---|---|---|
| bool | present, pass | Whether the QC record exists, and whether it passed |
| std::vector&lt;std::string&gt; | failed | Checks that did not pass |
| int | views | Views used |
| double | rms[2] | Reprojection RMS |
| double | epipolar_dy[2] | Row error |
| double | epipolar_edge[2] | Row error at the edges |
| double | depth_error_max_pct | Largest depth error (%) |
| double | coverage[2] | Image coverage |
| double | pose_diversity_deg | Pose diversity (deg) |
| double | src_lost_pct[2] | Input image area lost by rectification (%) |

---

#### 9.3.7 struct CalibrationMode

One output resolution of a calibration.

| Type | Member | Description |
|---|---|---|
| int | sensor_mode | Driver sensor_mode. -1 when unknown |
| int | read[4] | Sensor read window (x, y, w, h) |
| int | rect_width, rect_height | Rectified size |
| double | rect_f, rect_cx, rect_cy | Rectified camera model, both eyes |
| [CalibrationModeQc](#936-struct-calibrationmodeqc) | qc | QC of this mode |

---

#### 9.3.8 struct RectifyCorrection

A small correction to the right eye's rectification, measured by recalibration.

| Type | Member | Description |
|---|---|---|
| double | pitch_rad | Rotation about the rectified x axis: a vertical shift |
| double | roll_rad | Rotation about the optical axis |
| double | vscale | Right-eye vertical scale relative to the left, minus 1 |

| Function | Description |
|---|---|
| bool isIdentity() const | True when all three are 0 |

---

#### 9.3.9 struct CalibrationCorrection

A correction stored with a calibration, and what measured it.

| Type | Member | Description |
|---|---|---|
| bool | present | Whether a correction is stored |
| [RectifyCorrection](#938-struct-rectifycorrection) | value | The correction |
| std::string | measured_at | Measurement time (ISO 8601 UTC) |
| std::string | method | What measured it |
| int | samples | Matched points it was solved from |
| double | dy_rms_before, dy_rms_after | Row error RMS without and with it (px) |
| double | dy_median_before, dy_median_after | Row error median without and with it (px) |
| double | dy_p95_before, dy_p95_after | Row error p95 without and with it (px) |

---

#### 9.3.10 struct StereoCalibration

A whole calibration file: one solve and the modes cropped from it.

| Type | Member | Description |
|---|---|---|
| [CalibrationIdentity](#932-struct-calibrationidentity) | identity | Serial, time, where it came from |
| [DistortionModel](#927-enum-class-distortionmodel) | distortion_model | Distortion model |
| int | sensor_width, sensor_height | Sensor frame all windows are in |
| int | solve_window[4] | Window the solve used (x, y, w, h) |
| [CameraIntrinsics](#931-struct-cameraintrinsics) | left, right | Camera models in the sensor frame |
| double | R[9], T[3] | Right camera relative to left |
| double | baseline_m | Baseline (m) |
| double | R1[9], R2[9] | Rectifying rotations |
| [CalibrationQuality](#935-struct-calibrationquality) | quality | Quality of the solve |
| std::string | qc_at, qc_tool | When and with what the per-mode QC was taken |
| std::vector&lt;[CalibrationMode](#937-struct-calibrationmode)&gt; | modes | Per-resolution modes |
| [CalibrationCorrection](#939-struct-calibrationcorrection) | correction | Stored recalibration correction |

---

#### 9.3.11 struct StereoRectifyParams

One mode of a calibration. The input of [Rectifier](#423-class-rectifier) and [StereoPipeline](#512-class-stereopipeline).

| Type | Member | Description |
|---|---|---|
| [CameraIntrinsics](#931-struct-cameraintrinsics) | left, right | Camera models of the sensor read window, with distortion |
| double | baseline_m | Baseline (m) |
| double | R[9], T[3] | Right camera relative to left |
| double | R1[9], R2[9] | Rectifying rotations |
| double | P1[12], P2[12] | Rectified projections. P1[0] is the rectified fx |
| double | Q[16] | Disparity-to-3D matrix |
| int | rect_width, rect_height | Rectified size |
| [DistortionModel](#927-enum-class-distortionmodel) | distortion_model | Distortion model |
| [CalibrationIdentity](#932-struct-calibrationidentity) | identity | Serial, time, where it came from |
| [CalibrationQuality](#935-struct-calibrationquality) | quality | Quality of the solve |
| [CalibrationModeQc](#936-struct-calibrationmodeqc) | qc | Factory QC of this mode |
| int | sensor_mode | Driver sensor_mode of this mode |
| int | read[4] | Sensor read window (x, y, w, h) |
| [RectifyCorrection](#938-struct-rectifycorrection) | correction | Recalibration correction |

| Function | Description |
|---|---|
| int outputWidth() const | Rectified width. The input width when rect_width is 0 |
| int outputHeight() const | Rectified height. The input height when rect_height is 0 |

### 9.4 depth_metrics.hpp

Metrics and a pass/fail check for one depth frame.

- It measures a depth frame. [types.hpp](#92-typeshpp) gives the default criteria of each model.

| Item | Description |
|---|---|
| struct [DepthMetrics](#941-struct-depthmetrics) | Metrics of one depth frame |
| struct [ValidationCriteria](#942-struct-validationcriteria) | Criteria evaluate() checks against |
| struct [Verdict](#943-struct-verdict) | Result of evaluate() |
| [computeDepthMetrics](#944-computedepthmetrics) | Computes the metrics of a Z16 or DEPTH_F32 frame |
| [evaluate](#945-evaluate) | Checks the metrics against the criteria |

---

#### 9.4.1 struct DepthMetrics

Metrics of one depth frame.

| Type | Member | Description |
|---|---|---|
| uint64_t | total_pixels, valid_pixels | All and valid pixels |
| double | valid_ratio | valid_pixels / total_pixels |
| double | min_m, max_m, mean_m, median_m, stddev_m | Statistics of the valid depth (m) |
| double | p01_m, p99_m | 1st and 99th percentiles (m) |

---

#### 9.4.2 struct ValidationCriteria

Criteria evaluate() checks against.

| Type | Member | Description |
|---|---|---|
| double | min_valid_ratio | Smallest valid_ratio that passes |
| double | plausible_min_m, plausible_max_m | Plausible range, compared with p01_m and p99_m |
| double | expected_distance_m | Above 0: check mean_m against it |
| double | distance_tolerance_m | Tolerance of the expected_distance_m check |

---

#### 9.4.3 struct Verdict

Result of evaluate().

| Type | Member | Description |
|---|---|---|
| bool | pass | True when every check passed |
| std::vector&lt;std::string&gt; | reasons | Why it failed. Empty on pass |

---

#### 9.4.4 computeDepthMetrics

<pre><code><a href="#941-struct-depthmetrics">DepthMetrics</a> computeDepthMetrics(const <a href="#912-struct-imagebuffer">ImageBuffer</a>&amp; depth, double depth_scale);</code></pre>

Computes the metrics of a depth frame.

- **depth:** the frame, Z16 or DEPTH_F32. 0 is invalid.
- **depth_scale:** meters per Z16 unit. Not used for DEPTH_F32.

---

#### 9.4.5 evaluate

<pre><code><a href="#943-struct-verdict">Verdict</a> evaluate(const <a href="#941-struct-depthmetrics">DepthMetrics</a>&amp; m, const <a href="#942-struct-validationcriteria">ValidationCriteria</a>&amp; c);</code></pre>

Checks the metrics against the criteria.

- **m:** the metrics.
- **c:** the criteria.

### 9.5 Depth Values and Coordinates


A Z16 pixel is converted to meters with value × intrinsics.depth_scale.

- **Invalid pixel:** 0.
- **Maximum:** 65535 × depth_scale.
- **Meaning:** distance along the optical axis (Z), not the straight-line distance to the camera center.

The camera frame has X to the right, Y down, and Z forward, in meters. A depth pixel (u, v) becomes a 3D point:

```
Z = value × depth_scale
X = (u − cx) × Z / fx
Y = (v − cy) × Z / fy
```

### 9.6 Memory Ownership


holder owns the pixel memory of a [Frame](#9219-struct-frame) or [StereoFrame](#9221-struct-stereoframe), and the [ImageBuffer](#912-struct-imagebuffer) fields point into it.

- **[Frame](#9219-struct-frame) lifetime:** grab() and process() create a new holder per frame. A frame stays valid after the
  next grab().
- **Copying a frame:** shares holder.
- **Keeping an [ImageBuffer](#912-struct-imagebuffer):** not on its own. data is freed with the frame. Keep the whole frame, or copy the
  pixels.
- **Modifying pixels:** data is const and may be shared. Modify a copy.
- **[CudaImageBuffer](#913-struct-cudaimagebuffer):** a view that owns nothing. Who owns the memory depends on where it came from.

| Device image | Memory | Valid |
|---|---|---|
| [StereoFrame](#9221-struct-stereoframe)::cuda_left, cuda_right (CNS camera) | Capture buffers of the camera. holder does not hold them | Until the next grab(). The camera writes later frames into them |
| [Rectifier](#423-class-rectifier)::leftRectCuda(), rightRectCuda() | Output slots of the [Rectifier](#423-class-rectifier) | Until the next rectifyCuda(), or while a cudaOutputLease() is held |
| [Frame](#9219-struct-frame)::cuda_color, cuda_depth ([StereoPipeline](#512-class-stereopipeline)) | Output slot of the depth engine, and the rectified pair it took color from | While the frame's holder is held. The engine does not reuse a slot a frame still holds |

A frame kept by the application keeps its engine output slot too, so the engine allocates more slots, and more
device memory, while many frames are held.

### 9.7 isp_config.hpp

Public aliases of the Nexell SW ISP configuration types in namespace cndcam.
Start with IStereoRawSource::defaultOpenParams() or defaultOpenParamsFor() so
product settings are loaded. For runtime changes, read the current configuration,
change the required fields, and pass the whole configuration to
[IStereoIspControl](#24210-class-istereoispcontrol).

- The application and [IStereoIspControl](#24210-class-istereoispcontrol) change CNS ISP settings with these types.
- Only in a build with the Nexell SW ISP (a Jetson with `libnexell-swisp` installed), where `CNDCAM_WITH_SWISP` in `cndcam/build_config.hpp` is 1. Code that also builds elsewhere puts its uses under `#if CNDCAM_WITH_SWISP`. Without it, including this header is a compile error.

| Type | Member | Description |
|---|---|---|
| AeConfig | IspConfig::ae | Automatic exposure settings below |
| AwbConfig | IspConfig::awb | enabled follows the illuminant; disabling keeps the last balance and matrix |
| CcmConfig | IspConfig::ccm | mode: CcmMode::Off or Sensor (calibrated sensor matrix) |
| ToneConfig | IspConfig::tone | curve: ToneCurve::Gamma or Srgb; gamma (0,4] applies only to Gamma; contrast [0,1]; lift [0,0.12]; toe_sigmas [0,1] (shadow toe in read-noise sigmas, 0 off) |
| ShadingConfig | IspConfig::shading | Lens shading: strength [0,4] (share of the module's lens curve); gain_limit [1,4.6] (1 off); high_gain_limit [1,gain_limit] and high_gain_from_x [1,16] lower the ceiling at high sensor gain |
| ChromaNrConfig | IspConfig::chroma_nr | enabled, strength [0,3]; radius [1,4] quarter-resolution cells; coarse_radius [0,4] 16-pixel cells (0 off); no effect on GRAY8 |
| LumaNrConfig | IspConfig::luma_nr | enabled, strength [0,3]; method LumaNrMethod::Bilateral or Nlm; radius [1,4] pixels, lowered to the sensor mode's limit (reported in adjusted); no effect on GRAY8 |
| SharpenConfig | IspConfig::sharpen | profile: SharpenProfile::Off, Natural, Crisp; strength [0,2]; gain_floor [0.01,1] (share of the strength left at x16 gain). BGR8 only; leave off for depth matching |
| bool | IspConfig::want_raw | Also deliver StereoFrame::raw_left/raw_right; incurs a copy per eye |

The types are those of Nexell SW ISP 0.10 (`find_package(nexell_swisp 0.10)`). From 0.10 the filter radii and
method, the lens shading limits, the shadow toe and the sharpening gain floor are fields here, settable at open
and while streaming; before, they were the profiles' tuning. `NrConfig` (enabled, strength) is kept for code that
names it; `LumaNrConfig` and `ChromaNrConfig` begin with the same two fields. An application built against 0.9
must be rebuilt: `IspConfig`, and with it `StereoOpenParams`, changed size.

**AeConfig**

| Type | Member | Description |
|---|---|---|
| bool | enabled | Run automatic exposure |
| int | flicker_hz | Lighting frequency: 0, 50, or 60 Hz |
| int | exposure_min_us, exposure_max_us | Integration limits in microseconds; minimum 0 selects the device minimum |
| float | gain_max | Analog gain ceiling, multiplier [1,16] |
| float | target | Linear brightness target (0,0.9] |
| float | ev_stops | Exposure compensation [-2,2] stops |
| AeMetering | metering | Average or Center |
| AeRoi | roi | Frame-relative x, y, w, h; w/h in [0.1,1], full frame by default |
| float | speed | Convergence multiplier [0.25,2] |

**IspApplyResult and IspAdjustment**

| Type | Member | Description |
|---|---|---|
| bool | IspApplyResult::accepted | False means no change; adjusted explains why |
| uint32_t | IspApplyResult::config_id | Stamped on StereoCaptureMeta::isp_config_id of the frames it applies to; 0 is the open-time configuration |
| std::vector&lt;IspAdjustment&gt; | IspApplyResult::adjusted | Clamped, replaced, or ineffective fields; empty when accepted as requested |
| std::string | IspAdjustment::field, reason | Affected field path and explanation |

### 9.8 status.hpp

StatusCode values match the [C status codes](#8111-status-and-logging): Ok=0,
InvalidParam=1, DeviceNotFound=2, DeviceBusy=3, PermissionDenied=4, Timeout=5,
BackendError=6, NotSupported=7, Disconnected=8, IoError=9, CalibError=10, InternalError=11.
toString(StatusCode) returns the name.

- The application and the modules return and check results as a Status.

| Function | Description |
|---|---|
| Status() | Constructs success |
| explicit Status(StatusCode code, std::string message = "", int system_code = 0) | Constructs an explicit status |
| static Status Ok() | Named constructor for success |
| static Status Error(StatusCode code, std::string message, int system_code = 0) | Named constructor for an error |
| bool ok() const | True on success |
| explicit operator bool() const | True on success |
| StatusCode code() const | SDK error code |
| const std::string& message() const | Human-readable reason |
| int systemCode() const | Underlying OS error, or 0 when absent |
| std::string toString() const | Code, message, and optional system code; also supported by operator&lt;&lt; |

Result&lt;T> contains a value and a Status. Construct it from T, Status, or
(StatusCode, message, system_code). Check ok() (or explicit bool) before using
value(), operator\*, or operator->: these accessors do not throw on failure.
status(), code(), and message() expose the result status. Result&lt;void> has only the
status queries.

### 9.9 logging.hpp

- The application sets the log level or a log callback. The modules print their logs with it.

| API | Description |
|---|---|
| LogLevel | Trace=0, Debug=1, Info=2, Warn=3, Error=4, Fatal=5, Off=6 |
| void setLogLevel(LogLevel level) | Sets the minimum severity; initially Info |
| LogLevel getLogLevel() | Reads the minimum severity |
| using LogCallback = std::function&lt;void(LogLevel, const char*, const char*)&gt; | Receives level, tag, and message |
| void setLogCallback(LogCallback cb) | Installs the sink; an empty callback restores console output |
| void logMessage(LogLevel level, const char* tag, const std::string& message) | Emits a message subject to the configured level |
| Status getLastStatus() | Reads the calling thread's recorded status |
| void clearLastStatus() | Resets the calling thread's recorded status |

Callback replacement is thread-safe. The callback itself may run concurrently on
any thread and must be thread-safe; copy tag/message text if retaining it. The default
sink sends Warn and above to stderr and lower levels to stdout.

## 10. Errors and Threads

### 10.1 Return Values

| API | Failure | Reason |
|---|---|---|
| Camera openDevice/grabFrame, depth openEngine/calcFrame, pipeline openWithStatus/grabWithStatus | Non-OK Status | Code, message, and system code; see [status.hpp](#98-statushpp) |
| Bool-returning camera/depth/pipeline open, grab, calc | false | Read lastStatus(); use the Status-returning wrapper for a non-OK fallback when a backend gives no reason |
| Other bool APIs, including process | false | Follow the individual API contract; not every bool API exposes Status |
| [Context](#2113-class-context), [Sensor](#2126-class-sensor), [Pipeline](#2103-class-pipeline) | Non-OK Status or Result | See [status.hpp](#98-statushpp) |
| create functions | nullptr | Unknown name, feature not in the build, or a model of the other family |
| as | nullptr | Capability not supported |
| Capability getters | false | Item not supported by the device |
| Calibration functions | false or nullptr | In the error or why argument. The Status forms return it as a Status |
| C API | Negative | See [8](#8-cndcam_depthcam_c) |

### 10.2 Threads

| Object | Rule |
|---|---|
| [IDepthCamera](#221-class-idepthcamera), [IStereoRawSource](#231-class-istereorawsource) | grab() from one thread at a time |
| [IStereoRawPlanes](#2426-class-istereorawplanes) | setWantRaw() from the thread that calls grab() |
| [ISensorExposureControl](#2417-class-isensorexposurecontrol) | Any thread, but not while the camera closes or changes mode |
| [Pipeline](#2103-class-pipeline), [Sensor](#2126-class-sensor), [Context](#2113-class-context) | Callbacks run on an internal thread. Do not call Pipeline start() or stop() from the reconnect callback |
| [StereoPipeline](#512-class-stereopipeline) | grab() and process() from one thread. setFilterParams() and setRectifyCorrection() from any thread |
| rectifyStage, depthStage | May run on separate threads |
| [ImageViewer](#7112-class-imageviewer) | Main thread, except updateStereo(), notifyFrame(), currentView(), setOverlayText(), and hideOverlayOnFrame() |
| [RecalibrationSession](#449-class-recalibrationsession) | Every call from one thread |
| [LiveRectification](#451-class-liverectification) | Any thread |
| depthfilter functions | Any thread, without sharing a cv::Mat or a [TemporalFilter](#6110-class-temporalfilter) between concurrent calls |
| C API | One thread per handle |

### 10.3 Platforms

| Item | Linux PC | Jetson | Windows |
|---|---|---|---|
| CND cameras | Yes | Yes | Yes |
| CNS cameras | - | Yes | - |
| cndcam_calibstore | Yes | Yes | - |
| V4L2 discovery, [queryCnsSensorModes](#271-querycnssensormodes) | Yes | Yes | Empty list |
| CUDA, NSDNet | CNDCAM_WITH_CUDA, CNDCAM_WITH_NSDNET builds | CNDCAM_WITH_CUDA, CNDCAM_WITH_NSDNET builds | - |
