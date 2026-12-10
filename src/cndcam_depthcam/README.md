# cndcam_depthcam

Abstraction module for cameras that output depth directly in hardware and for raw stereo input sources.

## Responsibilities

- `IDepthCamera`
- `IStereoRawSource`
- `createDepthCamera("cnd_usb")`
- `createStereoRawSource("cnd_usb")` / `createStereoRawSource("cns_gmsl")`
- capability-based device-specific control extensions, including `ICaptureModeControl`
- C API shim (`cndcam_c.h`)
- user API: `Context` (device enumeration, hot-plug events), `Device`/`Sensor`,
  `Config`/`Pipeline` (`waitForFrames`)
- explicit error reporting: `Status`/`Result<T>` and `lastStatus()` (see below)

## Current Paths

- eSP876 over USB: backend `cnd_usb`, reachable as **both** a depth camera and a raw
  stereo source
- CNS GMSL stereo source: internal backend `cns_gmsl`

`cnd_usb` is the one backend for the eSP876. It drives the device through the kernel's UVC
Extension Unit and needs no vendor SDK.

The same device presents two faces, and they are separate classes only because
`IDepthCamera::intrinsics()` and `IStereoRawSource::intrinsics()` differ in return type,
which C++ does not allow one class to overload:

- `CndUsbAdapter` — hardware depth computed on the chip
- `CndUsbStereoSource` — the raw stereo pair, for `cndcam_rectify` + `cndcam_calcdepth`

Both publish metric Z16 millimetres. Z14 modes are millimetres already; the disparity
(D11) modes need the unit's disparity-to-distance table, and that follows from the
module's own focal length and baseline, which the XU transport reads out of the chip's
flash. So no calibration file and no provisioning step are required — see
[DESIGN.md §5.4](DESIGN.md#54-cndusbadapter).
`CNDCAM_CND_USB_CALIB` remains as a bring-up override.

### Capture modes

`ICaptureModeControl` is answered by both faces, because mode selection is a property of
the device rather than of one interface. `CaptureModeInfo` describes what a mode
*produces* — colour present or not, depth present or not, both eyes in one frame,
rectified, interleaved, needs a lookup table — plus separate colour and depth geometry
and which face delivers it. On a CND100 or CND110 the list is the product specification's
modes (the table in the [readme](../../readme.md#cnd100-and-cnd110)) that the device also
advertises on the current link, so the USB 2.0 rows appear only on a USB 2.0 link.

`IDepthModeControl` is the previous, narrower capability. It is kept for one release as
a forwarding shim and lists only the modes it could already describe.

### The layout module

The XU transport needs register addresses that eYs3D supplied under NDA, so they are not
in this repository. They live behind `esp876_layout.hpp` in a module built separately
and shipped as an archive under `prebuilt/esp876_layout/`. Without one the backend
compiles and links, and `open()` declines with a log line rather than half-working; no
other backend is affected. See [DESIGN.md §12.1](DESIGN.md#121-빌드-옵션) for the build options
that select the module.

### Memory report

`IMemoryReport` lists the buffers a stereo source allocated -- per eye, the V4L2
capture buffers and the ISP's output slots, denoise planes and
statistics -- as `MemoryItem` (name, bytes, count, host or device). The GMSL source
answers it. `StereoPipeline::memoryUsage()` and `ImageViewer::memoryUsage()` cover
the rest of the chain, so the three together give what each stage holds:

```cpp
std::vector<cndcam::MemoryItem> items;
if (auto* report = source->as<cndcam::IMemoryReport>()) items = report->memoryUsage();
for (auto& item : pipeline.memoryUsage()) items.push_back(item);
for (auto& item : viewer.memoryUsage()) items.push_back(item);
```

Ask once frames are flowing: buffers are allocated when the stream opens, by the first
frames and by a stage's first use, and none per frame. TensorRT's weights and
activations are not in the list.

## Error Handling

A failed call says why; nothing is reported only as `false` or written straight to stderr.

- **New API** (`Context`, `Device`, `Sensor`, `Pipeline`): every call returns `Status` or `Result<T>`.
  `Status` carries a `StatusCode` (`DeviceNotFound`, `PermissionDenied`, `DeviceBusy`, `Timeout`,
  `Disconnected`, `NotSupported`, ...), a message naming the device or errno, and the system error code.
- **Camera interfaces**: `IDepthCamera` / `IStereoRawSource` keep `bool open()` / `bool grab()` for
  compatibility. Whenever one returns `false`, `lastStatus()` holds the reason. Prefer
  `openDevice()` / `grabFrame()`, which return the `Status` directly and never report a failure as `Ok`,
  even for a backend that does not implement `lastStatus()`.
- **While streaming**: a lost device is reported as `Disconnected` and a stalled stream as `Timeout`
  through `Sensor::setErrorCallback()`; `Pipeline::waitForFrames()` returns it once the queued frames
  are drained. Frames flowing again clears it.
- **`Pipeline::start()` is all-or-nothing**: on failure every sensor it opened is closed and the pipeline is
  back to its pre-start state, so the same call can be retried. A requested stream the device has no sensor
  for, or a configuration that leaves nothing streaming, is `NotSupported`.
- **First frame is late**: streams start on the first grab and the first frameset takes several seconds.
  Until one has arrived, `Pipeline::waitForFrames()` waits at least 10 s whatever `timeout_ms` says; after that
  `timeout_ms` applies as given.
- **Unplug while streaming**: the CND USB backends (`CndUsbAdapter` and the raw stereo `CndUsbStereoSource`) report it as `Disconnected` (`capture device lost: /dev/videoN: No such
  device`) on the first failed grab and releases the dead nodes, so the pipeline can be stopped and started again after the
  replug. A stall that is not an unplug stays `Timeout`; `waitForFrames()` still waits out its timeout for that case.
- **Auto-reconnect**: `Config::enableAutoReconnect()` makes the pipeline release a lost device, retry `start()` until it is back
  and resume with the same configuration. `waitForFrames()` times out meanwhile (it says the device is being reconnected);
  `Pipeline::setReconnectCallback()` reports the loss and the recovery. `stop()` ends it.
- **Hot-plug**: `Context::setDevicesChangedCallback()` delivers `Connected` / `Disconnected` events
  (device list polled every 500 ms).
- **Logging**: SDK code logs through `CNDCAM_LOG_*` (`cndcam/logging.hpp`), never `std::cerr`.
  `setLogCallback()` redirects it and `setLogLevel()` filters it; both may be called at any time from any
  thread. Without a callback, warnings and errors go to stderr and the rest to stdout.
- **C API**: functions return `0` or `-(status)`; `cndcam_last_status()`, `cndcam_last_system_code()`,
  `cndcam_last_message()` give the reason (with `NULL` for a failed `cndcam_create()`), and
  `cndcam_set_log_callback()` receives the SDK's diagnostics.

```cpp
cndcam::Status s = camera->openDevice(params);
if (!s.ok()) {
    std::cerr << "open failed: " << s.toString() << "\n";   // e.g. DeviceNotFound: need two capture nodes ... found 0
    return 1;
}
```

## When To Use It

- when the device already provides computed depth directly
- when raw stereo sources need to be normalized behind a common capture interface
- when downstream code should consume only `Frame` or `StereoFrame` without caring about the camera type

## Build Options

- `CNDCAM_WITH_GMSL_STEREO`
- `CNDCAM_WITH_JETSON_CAPTURE` — the Nexell SW ISP on the GPU for the GMSL cameras (needs CUDA). ON by
  default on a Jetson with a CUDA compiler; with it OFF on a Jetson, the GMSL cameras are not built
- `CNDCAM_WITH_STEREO_TEST_SOURCES`
- `CNDCAM_ESP876_LAYOUT_LIB` / `CNDCAM_ESP876_LAYOUT_SRC` — the eSP876 layout module.
  Unset, an architecture-matched archive under `prebuilt/esp876_layout/` is picked up
  automatically; with neither, the stub is compiled and the eSP876 reports itself
  unavailable.

### Environment overrides

Bring-up only:

| Variable | Effect |
| --- | --- |
| `CNDCAM_CND_USB_CALIB` | Rectification YAML, as an override. The camera model and the disparity table are read from the chip's own flash, so this is not normally needed |
| `CNDCAM_CND_USB_STEREO_MODE` | `raw` or `rectified`, for the stereo source's initial output mode |

On Linux, numeric dual-camera input first uses native V4L2 MMAP capture. It preserves monotonic buffer timestamps and sequence numbers, pairs the nearest left/right frames, and retains only the latest pair. The adapter uses the FPS negotiated by V4L2 after `VIDIOC_S_PARM`, so cameras that cannot provide the requested FPS can still run at their accepted frame interval. If native capture cannot be initialized, the adapter falls back to OpenCV V4L2.

## Related Documents

- [DESIGN.md](DESIGN.md)
