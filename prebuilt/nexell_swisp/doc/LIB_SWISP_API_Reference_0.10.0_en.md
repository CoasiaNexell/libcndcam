<!-- The first version is a Markdown conversion of ~/work/Nexell_SW_ISP_API_Reference_0.9.2.html (2026-11-19) (only the figure in section 1.3 was redrawn in mermaid). Changes up to 0.10.0 have been applied since then (Appendix C). -->

# Nexell SW ISP API Reference 0.10.0

libnexell_swisp 0.10.0 · 2026-12-03 (changes since 0.9.2: [Appendix C](#appendix-c-change-history))

**Contents**

- 1. Overview
- 2. Data types
- 3. Errors and logs
- 4. API functions
- 5. Sensor connection (SensorControl)
- 6. Usage examples
- Appendix A. Performance and resources
- Appendix B. Installation and profiles
- Appendix C. Change history

## 1. Overview

### 1.1 What is Nexell SW ISP

Nexell SW ISP is a **GPU-based software ISP**. It converts the RAW Bayer image of a camera sensor into an image (BGR8 or Gray8) that people can view or that vision algorithms can take as input. It does not use a hardware ISP and runs on the Jetson GPU (CUDA). So it can apply the same image quality processing to sensors and stereo cameras that the hardware ISP does not support.

The library is `libnexell_swisp.so`, the C++17 API is in namespace `nexell::swisp`, and the headers are `<nexell/swisp/...>`.

### 1.2 Main features

| Feature | Description |
|---|---|
| Image processing | Black level correction, lens shading correction, demosaic, noise reduction (luma·chroma), color correction (CCM), tone curve (sRGB·gamma, contrast, lift), sharpening |
| AE (auto exposure) | Measures image brightness and controls the sensor's exposure·gain directly. Supports flicker (50/60 Hz) avoidance, metering region (ROI), and exposure compensation (EV) |
| AWB (auto white balance) | Estimates the color temperature of the light, controls the sensor's R/B balance, and applies the CCM that matches that balance |
| Stereo | Processes a pair of left and right cameras in one session. Both cameras use the same exposure·white balance, so the left and right images match in brightness and color |
| Zero-copy input/output | Takes capture buffers (dma_buf) as input without copying, and can keep the result in GPU memory and pass it to the next stage (e.g. depth computation) |
| Profile | Manages per-camera-module characteristics (sensor, lens, color calibration, tuning values) in YAML files. The default profile is installed with the library (Appendix B) |

AF (auto focus) is not supported.

### 1.3 What the library does and what the app does

SW ISP **does not open the camera.** The app (or a camera SDK such as libcndcam) does the capture, and SW ISP processes the frames it receives. This lets the same API process not only live cameras but also recorded RAW files and test images.

```mermaid
flowchart LR
    subgraph APP["App (or camera SDK)"]
        S["Camera sensor"]
        C["Capture (V4L2, etc.)"]
        SC["SensorControl implementation<br/>Interface that reads and writes sensor values"]
    end
    subgraph ISP["Nexell SW ISP (IspSession)"]
        P["ISP processing (GPU)<br/>BLC · LSC · demosaic · NR · CCM · tone · sharpen"]
        A["AE / AWB<br/>Runs on the session's own thread"]
    end
    S --> C
    C -- "RawFrame (RAW + sensor state)" --> P
    P -- "Frame (result image + AE/AWB state)" --> APP
    P -- "Image statistics" --> A
    A -- "Write exposure · gain · balance" --> SC
    SC --> S
```

*The app handles capture and the sensor; SW ISP handles image processing and AE/AWB decisions*

| What SW ISP does | What the app does |
|---|---|
| RAW → BGR8/Gray8 conversion<br>AE/AWB decisions and writing sensor values (through SensorControl)<br>Reading profiles and checking setting values | Opening·streaming·capturing the camera<br>Pairing left and right frames (stereo)<br>Sensor driver access (SensorControl implementation)<br>Passing the sensor state each frame was captured with |

AE/AWB runs **only in a session connected to a real sensor**. If you pass a `SensorControl` at open, the session runs AE/AWB on its own thread and changes sensor values. If you do not pass one (e.g. playback of recorded images), AE/AWB does not run, and the session only processes images according to the sensor state written in each frame.

> If you use the CNS GMSL stereo camera, the depth camera API of libcndcam already implements capture and SensorControl. The API in this document is needed when you implement capture yourself or process recorded images.

### 1.4 Basic usage flow

1. Fill `RawParams` with the input size, Bayer pattern, and bit depth, and get the default ISP settings with `defaultConfig()`.
2. Open a session with `openRaw()`. For a live camera, pass a `SensorControl` as well.
3. For each frame, put the RAW buffer and that frame's sensor state in a `RawFrame`, call `process()`, and receive the result image as a `Frame`.
4. If needed, change settings during operation with `setConfig()` (applied from the next frame).
5. When done, close the session (`close()` or destruction).

### 1.5 Supported environment

| Item | Description |
|---|---|
| Platform | NVIDIA Jetson Orin series (GPU sm_87) |
| OS | JetPack 6.2 (Ubuntu 22.04, CUDA 12.6) · JetPack 7.2 (Ubuntu 24.04, CUDA 13.2). Each JetPack has its own package (Appendix B.1) |
| Language | C++17. The structs contain `std::string` and `std::vector`, so this is not a C ABI. Use it from apps built with the same compiler and standard library |
| Dependencies | CUDA runtime, EGL, OpenCV (JetPack 6.2: 4.10, JetPack 7.2: 4.14. Installed in `/usr/local`) |
| Input | RAW Bayer 8–16 bits, even size, Mono (1 camera) or Stereo (2 cameras) |

### 1.6 Headers

| Header | Contents |
|---|---|
| `session.hpp` | `IspSession` and open parameters. Most apps only need to include this one |
| `types.hpp` | Common types such as Buffer, sensor state, and output Frame |
| `isp_config.hpp` | ISP settings that the user can change (`IspConfig`) |
| `isp_config_io.hpp` | Reading and writing `IspConfig` as YAML files |
| `sensor_control.hpp` | Sensor interface that the app implements |
| `status.hpp`, `log.hpp` | Error codes, log settings |
| `version.hpp`, `platform.hpp`, `cuda.hpp`, `export.hpp` | Version information, platform constants, CUDA pointer helpers, export macros |

## 2. Data types

All are in namespace `nexell::swisp`. Sizes are for aarch64 (LP64): `int` is 32 bits, `size_t` is 64 bits, and `float`/`double` are IEEE 754. Use `enum class` values by name; do not store or exchange them as numbers.

### 2.1 Enumerations

| Type | Values | Meaning |
|---|---|---|
| `PixelFormat` | `Bgr8`, `Gray8` | Output format. Gray8 outputs brightness only and does no NR·CCM·sharpening (for when color is not needed, such as stereo matching input) |
| `BayerPattern` | `Rggb`, `Grbg`, `Gbrg`, `Bggr` | Color order of the top-left pixels of the RAW image |
| `Eyes` | `Mono` (1), `Stereo` (2) | Number of cameras |
| `Buffer::Kind` | `None`, `Host`, `DmaBuf`, `Native` | Kind of memory the buffer is in (section 2.2) |
| `AeMetering` | `Average`, `Center` | Metering method. Average weights the whole frame equally; Center gives more weight to the center |
| `CcmMode` | `Off`, `Sensor` | Color correction. Sensor uses the CCM calibrated for the current white balance |
| `ToneCurve` | `Gamma`, `Srgb` | Curve that converts linear brightness to display values |
| `SharpenProfile` | `Off`, `Natural`, `Crisp` | Natural is a weak unsharp mask; Crisp is stronger sharpening plus local contrast |
| `LumaNrMethod` | `Bilateral`, `Nlm` | Luma NR filter. Bilateral is an edge-preserving weighted average (default); Nlm (non-local means) weights by patch similarity and is slower. Added in 0.10.0 |
| `StatusCode` | Section 3.1 | Error code |
| `LogLevel` | `Trace` … `Off` | Log level (section 3.3) |
| `Platform`, `NativeKind` | Jetson build: `Platform::Jetson`, `NativeKind::CudaDevicePointer` | Types of the constants `kPlatform` and `kNative` in `platform.hpp` |

### 2.2 Buffer — Image buffer

A struct that points to an input or output image. **It does not own the memory; it only points to it.** Use the factory functions below rather than filling it directly (section 4.5).

| Kind | Memory | When to use | Factory function |
|---|---|---|---|
| `Host` | CPU memory | RAW read from a file, images made on the CPU. Copied to the GPU once | `Buffer::fromHost()` |
| `DmaBuf` | Linux dma_buf | Passing V4L2 capture buffers without copying (recommended for live cameras) | `Buffer::fromDmaBuf()` |
| `Native` | GPU memory (Jetson: CUDA device pointer) | Images already on the GPU. Result images (`Frame::image`) are also this kind | `Buffer::fromNative()`, `cuda::buffer()` |

| Field | Type | Description |
|---|---|---|
| `kind` | `Kind` | Which fields are valid |
| `host` / `native` | `void*` | Address of a Host·Native buffer |
| `dmabuf_fd`, `dmabuf_offset` | `int`, `size_t` | dma_buf fd (owned by the caller) and start position. Only offset 0 is currently supported |
| `width`, `height` | `int` | Size in pixels |
| `pitch` | `size_t` | Number of bytes from the start of one row to the start of the next row |

### 2.3 RAW input format and output format

| Data | Format | Conditions |
|---|---|---|
| RAW input | `uint16_t` per sample (little-endian), Bayer mosaic. Values are MSB-aligned: stored value = sample × 2^(16 − bits). For example, 10-bit RAW is stored ×64, so the saturation value is 65472 | bits 8–16, width·height even, pitch ≥ width × 2 |
| BGR8 output | 3 bytes per pixel (B, G, R), display values after the tone curve (default sRGB) | The session sets the pitch |
| Gray8 output | 1 byte of brightness per pixel | No NR·CCM·sharpening |

### 2.4 SensorState — Sensor state when the frame was captured

For each frame, the ISP must know the sensor state the frame was **actually captured with**. The noise reduction strength and black level depend on the gain, and AWB estimates the light color after removing the R/B balance the sensor already applied.

Values written to the sensor appear in the image only a few frames later. So you must pass "the value that was applied to this frame", not "the value currently set in the driver". Matching this delay is the app's job.

| Field | Type | Unit | Default | Description |
|---|---|---|---|---|
| `exposure_us` | `int` | µs | 0 | Exposure time |
| `gain` | `int` | Sensor driver units | -1 | Total gain. The value for x1 differs by sensor and is given by `SensorInfo::gain_factor`. -1 means unknown (treated as x1) |
| `red_balance`, `blue_balance` | `int` | 256 = x1 | 256 | R/B digital gain the sensor is applying |

### 2.5 Open parameters

#### ProfileParams — Which profile to use

Usually you leave all fields empty. The session then uses the default profile installed with the library and, if a per-device overrides file exists, applies it on top. For the detailed rules, see Appendix B.2.

| Field | Default | Description |
|---|---|---|
| `module_profile` | `""` (installed default module) | **Internal build only.** The release library uses only the installed module. If this is not empty, `openRaw`·`sensorInfo`·`defaultConfig` end with `NotSupported` ("supported by internal builds only"). In an internal build (YAML profiles), this is the path of a custom module profile (`module.yaml`) |
| `usage_profile` | `""` (the one the module specifies. For the CNS module, `usage/view_low_light.yaml`) | Path of a per-use settings file (e.g. `usage/view_high_light.yaml` for display in bright places). Put user-made usage files in `/var/lib/nexell_swisp/usage/<name>.yaml` and pass that path here (the library does not search that folder). From a usage file, only `isp_config` is read; the `tuning` section is ignored with a warning for each key |
| `awb_calibration` | `""` (overrides, or the module's if none) | Color calibration file. If it cannot be read, AWB and CCM are turned off |
| `overrides` | `/var/lib/nexell_swisp/overrides.yaml` | Per-device overrides file. If the file does not exist, it is skipped. `""` means it is not used. Only `isp_config` and `awb_calibration` are read; the `tuning` section is ignored with a warning for each key (the 10 keys moved to isp_config in 0.10.0 are read as isp_config even if they are under `tuning`) |

Relative paths are relative to the working directory. To use paths relative to the app's settings file, the app converts them to absolute paths before passing them.

#### RawParams — Settings for opening a session

| Field | Type | Default | Description |
|---|---|---|---|
| `eyes` | `Eyes` | Stereo | 1 or 2 cameras |
| `width`, `height` | `int` | 0 (required) | Input size of one camera. Even |
| `pattern` | `BayerPattern` | Gbrg | Bayer pattern of the input image |
| `bits` | `int` | 10 | Bits per sample (8–16) |
| `output` | `PixelFormat` | Bgr8 | Output format |
| `sensor_mode` | `int` | -1 | Sensor readout mode number. Used to select the lens shading and tuning values for the mode. -1 if unknown (in this case, if `shading_corner_field` is also 0, no lens shading correction is done) |
| `shading_corner_field` | `float` | 0 | Sets the lens shading geometry directly when the mode number is unknown [0, 1]. 0 means follow `sensor_mode` |
| `sensors` | `SensorControl*` | nullptr | Real sensor. If passed, AE/AWB runs (chapter 5). Must outlive the session |
| `profile` | `ProfileParams` |  | Table above |
| `isp` | `IspConfig` |  | ISP settings to start with. Fill with `defaultConfig(profile)`, then change only what you need |

#### RawFrame — Input for one frame

| Field | Type | Description |
|---|---|---|
| `raw[2]` | `Buffer` | RAW image per camera. [0] = left, [1] = right. Mono uses only [0] |
| `sensor[2]` | `SensorState` | Sensor state this frame was captured with (section 2.4) |
| `frames_elapsed` | `int` | Number of frames the sensor output since the previous `process()` (including this frame, default 1). If the app dropped frames, increase it by that many. AE uses it to wait until the values it wrote take effect |
| `timestamp_ns` | `uint64_t` | App timestamp. Copied as is to the result Frame |

#### SensorInfo — Information needed to drive the sensor

Sensor information written in the module profile. Apps that implement capture themselves use it to select a mode and convert gain units (`sensorInfo()`, section 4.1).

| Field | Type | Description |
|---|---|---|
| `sensor`, `lens` | `std::string` | Sensor and lens names |
| `modes` | `std::vector<SensorMode>` | List of readout modes (number, size, supported fps, window position in the sensor `read_x`/`read_y`). If the driver reports a size·fps, the driver's values take precedence |
| `gain_factor` | `int` | Driver gain value for x1 |
| `analog_code_per_x`, `digital_code_per_x` | `int` | Code value per x1 for the analog·digital gain controls |
| `analog_gain_max`, `digital_gain_max` | `float` | Maximum analog·digital gain multiplier |
| `isp_apply_latency_frames` | `int` | How many frames later a value written to the sensor appears. -1 means not measured |

### 2.6 IspConfig — User settings

ISP settings that the app can change. It contains the items that common camera stacks (Android Camera2, libcamera, Argus, etc.) commonly provide, and, from 0.10.0, 10 items that were in the profile `tuning` (NR filter radius·method, shading strength·limit, sharpen gain floor, toe). The profile still manages sensor characteristics, lens curves, detailed constants of sharpen profiles, and AE step sizes.

- **Exchange the whole struct.** Read it with `config()`, change only the fields you need, and pass it to `setConfig()`.
- **Get the starting values from `defaultConfig()`.** The defaults of `IspConfig{}` are a fallback for when there is no profile.
- **Out-of-range values are not rejected; they are brought into range** (clamp). NaN·Inf become the default value. `IspApplyResult::adjusted` reports what was changed (section 3.2).
- Changed settings apply to both left and right cameras at the same time from the next frame. The same holds for the items added in 0.10.0 (for filter radius·method, only GPU parameters change; buffers are not reallocated).
- **Per-sensor-mode limits**: The installed profile defines, for each mode, an upper limit on the filter radius it can handle (CNS: `luma_nr.radius` 1 for mode 0 (4000x3000)). At open and at `setConfig()`, larger values are lowered to the limit and reported through `adjusted`. So `config()` returns the values actually applied. `defaultConfig()` does not know the sensor mode, so it returns the profile value (e.g. 4) as is.
- **0.10.0 is not binary compatible with 0.9.x.** Fields were added, so the size and layout of `IspConfig` changed (`sizeof(IspConfig)` 104 → 144 bytes on aarch64). Apps built with the 0.9.x headers must be rebuilt. The SONAME changed to `libnexell_swisp.so.0.10`, so an app that was not rebuilt does not load the 0.10 library by mistake; it fails immediately at run time because it cannot find `.so.0.9`.

| Field | Type | Range | Default | Description |
|---|---|---|---|---|
| `ae.enabled` | `bool` |  | true | Use AE. Becomes false in a session with no sensor connected |
| `ae.flicker_hz` | `int` | 0, 50, 60 | 60 | Mains frequency of the lighting. Aligns the exposure time to half-period units to remove fluorescent light flicker. 0 means not used |
| `ae.exposure_max_us` | `int` | ≥ device minimum | 16667 | Maximum exposure time (µs) AE uses. Shorter reduces motion blur; longer reduces noise in dark places. Gain makes up the remaining brightness |
| `ae.exposure_min_us` | `int` | 0 or [device minimum, exposure_max_us] | 0 | Minimum exposure time (µs). 0 means the device minimum |
| `ae.gain_max` | `float` | [1, 16] | 16 | Analog gain upper limit (multiplier) |
| `ae.target` | `float` | (0, 0.9] | 0.18 | Target brightness. A linear value with black to saturation as 0–1; 0.18 is middle gray |
| `ae.ev_stops` | `float` | [−2, 2] | 0 | Exposure compensation (in stops). + is brighter, − is darker |
| `ae.metering` | `AeMetering` |  | Center | Metering method |
| `ae.roi` (`x`, `y`, `w`, `h`) | `float` | w, h in [0.1, 1] | 0, 0, 1, 1 | Metering region. Ratio to the frame size, applied equally to left and right cameras |
| `ae.speed` | `float` | [0.25, 2] | 1 | AE convergence speed multiplier. 0.5 is about twice as slow; 2 is about twice as fast (with larger overshoot) |
| `awb.enabled` | `bool` |  | true | Use AWB. When off, the last balance and CCM are kept. Becomes false if there is no sensor or color calibration |
| `ccm.mode` | `CcmMode` |  | Sensor | Whether to use color correction |
| `tone.curve` | `ToneCurve` |  | Srgb | Tone curve type |
| `tone.gamma` | `float` | (0, 4] | 2.2 | Gamma value (only for the Gamma curve). 1 gives linear output |
| `tone.contrast` | `float` | [0, 1] | 0 | Strength of an S-curve that steepens the midtones and flattens both ends |
| `tone.lift` | `float` | [0, 0.12] | 0 | Brightens only the midtones and leaves black and white as is |
| `tone.toe_sigmas` | `float` | [0, 1] | 0.17 | Dark-side toe. How far noise dots near black are pushed to black, in units of the read noise sigma at the current gain. 0 means off. *0.10.0, formerly `tuning.tone.toe_sigmas`* |
| `shading.strength` | `float` | [0, 4] | 1 | How much lens shading correction to apply. 0 means no correction, 1 means the measured lens curve as is, above 1 means overcorrection. *0.10.0, formerly `tuning.shading`* |
| `shading.gain_limit` | `float` | [1, 4.6] | 4.6 | Upper limit of the correction gain. 1 turns correction off. The corners of the CNS module need 4.53x, so 4.6 is not reached in practice |
| `shading.high_gain_limit` | `float` | [1, gain_limit] | 4.6 | Correction limit at maximum sensor gain. From `high_gain_from_x`, it decreases from `gain_limit` to this value in proportion to log gain (reduces corner noise amplification in the dark). If equal to gain_limit, it is not lowered |
| `shading.high_gain_from_x` | `float` | [1, 16] | 4 | Sensor gain (multiplier) at which the correction limit starts to decrease |
| `chroma_nr.enabled`, `.strength` | `bool`, `float` | [0, 3] | true, 1.5 | Chroma noise reduction. The strength is a multiple of the noise estimated at the current gain |
| `chroma_nr.radius` | `int` | [1, 4] | 3 | Chroma NR filter radius (in 1/4-resolution cells). At most the sensor mode limit, if there is one. *0.10.0, formerly `tuning.chroma_nr`* |
| `chroma_nr.coarse_radius` | `int` | [0, 4] | 2 | Radius of the coarse stage (in 16-pixel cells). 0 turns that stage off |
| `luma_nr.enabled`, `.strength` | `bool`, `float` | [0, 3] | true, 1.0 | Luma noise reduction. Stronger settings also reduce fine detail |
| `luma_nr.method` | `LumaNrMethod` |  | Bilateral | Luma NR filter method. *0.10.0, formerly `tuning.luma_nr`* |
| `luma_nr.radius` | `int` | [1, 4] | 2 | Luma NR filter radius (pixels). At most the sensor mode limit, if there is one (1 for CNS mode 0). 4 in both installed usage profiles |
| `sharpen.profile` | `SharpenProfile` |  | Off | Sharpening. Stereo matching uses the same output, so turn it off when computing depth |
| `sharpen.strength` | `float` | [0, 2] | 1 | Sharpening strength multiplier |
| `sharpen.gain_floor` | `float` | [0.01, 1] | 0.5 | Fraction of sharpening strength that remains at sensor gain x16. It decreases from x2 in proportion to log gain (local contrast by half that amount). 1 means no reduction. *0.10.0, formerly `tuning.sharpen.gain_floor`* |
| `want_raw` | `bool` |  | false | Not used by the session. A switch for receiving the RAW image as well in the libcndcam depth camera API |

NR, sharpening, and CCM have no effect on Gray8 output.

### 2.7 Frame — Processing result

The result that `process()` fills. [0] is the left camera and [1] is the right camera.

| Field | Type | Description |
|---|---|---|
| `image[2]` | `Buffer` (Native) | Result image (GPU memory). Can be passed to the next GPU stage without copying. **Valid only until the next `process()` call** |
| `host_image[2]` | `Buffer` (Host) | CPU memory copy of the same image. Filled only when `setHostOutput(true)`. Valid while you hold `holder` |
| `holder` | `std::shared_ptr<const void>` | If you keep a copy, `host_image` stays valid during that time |
| `stats[2]` | `std::vector<ZoneStats>` | Brightness statistics of 16 × 12 zones. Only when AE/AWB is running |
| `sensor[2]`, `sensor_gain_factor` |  | Sensor state given as input and gain value per x1 (0 = unknown) |
| `ae` | `AeResult` | AE state (table below) |
| `awb` | `AwbResult` | AWB state (table below) |
| `timing[2]` | `EyeTiming` | ISP stage times (steady_clock ns): `uploaded_ns`, `processed_ns`, `downloaded_ns`. The capture-related fields are for the app to fill; the session leaves them 0 |
| `sequence` | `uint64_t` | Frame number output by the session |
| `timestamp_ns` | `uint64_t` | Input `RawFrame::timestamp_ns` as is |
| `ae_written_ns` | `uint64_t` | Time AE last wrote values to the sensor (steady_clock ns). 0 means none yet |
| `config_id` | `uint32_t` | Settings applied to this frame. Compare with the `config_id` returned by `setConfig()` to know from when the new settings apply. 0 means the settings at open |

#### AeResult

| Field | Description |
|---|---|
| `active` | AE is running (sensor connected and `ae.enabled`) |
| `state` | 0 init, 1 search, 2 track, 3 lock (converged to the target brightness). The result is reflected one cycle later than the frame |
| `metered`, `committed` | Whether metering was done in this cycle, and whether a new exposure value was written to the sensor |
| `at_limit` | Exposure·gain reached the end of the set range and cannot go brighter (darker) |
| `exposure_us`, `gain`, `gain_x` | Exposure (µs), gain (driver units), and gain multiplier written to the sensor |
| `exposure_min_us`, `exposure_max_us`, `gain_max_x` | Range AE actually uses (settings combined with device limits) |
| `scene_log2`, `target_log2`, `error_stops` | Measured brightness and target brightness (log2), and their difference (stops) |
| `worst_saturation` | Saturation ratio of the most saturated zone |
| `write_failures`, `frames_dropped` | Number of writes the sensor rejected (retried), number of frames dropped between meterings |

#### AwbResult

| Field | Description |
|---|---|
| `active`, `metered`, `write` | AWB is running, metering was done in this cycle, a new balance was written to the sensor |
| `cct` | Estimated color temperature (K) |
| `red[2]`, `blue[2]` | R/B balance applied to the sensor (256 = x1) |
| `ccm[9]` | 3×3 CCM (row-major) for that balance. Applied from the first frame captured with that balance |

#### ZoneStats, MemoryItem

| Type | Fields | Description |
|---|---|---|
| `ZoneStats` | `logsum_r/g/b`, `cells`, `sat_r/gr/gb/b` | Sum of log2 of black-subtracted linear brightness in one zone, and number of saturated samples. The average is `logsum / cells` (for G, `/ (2 × cells)`) |
| `MemoryItem` | `name`, `bytes`, `count`, `host` | Name, total size, count, and whether in CPU memory, for one buffer the session allocated |

### 2.8 Macros and constants

| Name | Header | Description |
|---|---|---|
| `NEXELL_SWISP_VERSION_MAJOR/MINOR/PATCH/STRING` | `version.hpp` | Header version at compile time (0, 10, 0, `"0.10.0"`) |
| `NEXELL_SWISP_PLATFORM_JETSON` | `platform.hpp` | 1 in a Jetson build. For splitting platform-specific code with `#if` |
| `NEXELL_SWISP_NATIVE_CUDA` | `platform.hpp` | 1 if `Buffer::Kind::Native` is a CUDA device pointer |
| `kPlatform`, `kNative` | `platform.hpp` | `constexpr` constants with the same information as above |
| `NEXELL_SWISP_API`, `NEXELL_SWISP_HIDDEN` | `export.hpp` | Symbol visibility markers for library internal use. Apps do not need them |

## 3. Errors and logs

### 3.1 Status — Error codes

Functions that can fail return a `Status`. A `Status` contains an error code (`StatusCode`) and a message that explains the cause. In a stereo session, the message is prefixed with which camera it is (`left:`/`right:`), and includes the cause reported by the GPU or driver.

```cpp
bool ok() const;                 // Success or not. Can also be used as a bool, as in if (status)
StatusCode code() const;
const std::string& message() const;
std::string toString() const;    // e.g. "InvalidParam: right: input is 1280x720, the session 1920x1080"
```

| StatusCode | Value | Meaning |
|---|---|---|
| `Ok` | 0 | Success |
| `InvalidParam` | 1 | Size·bit depth·buffer the session cannot accept |
| `BackendError` | 6 | The GPU or driver rejected the operation (out of memory, dma_buf import failure, etc.) |
| `NotSupported` | 7 | Feature not supported on this platform or build |
| `IoError` | 9 | Could not read a profile or calibration file |

Other values: DeviceNotFound (2), DeviceBusy (3), PermissionDenied (4), Timeout (5), Disconnected (8), CalibError (10), InternalError (11). The values are the same as libcndcam's `cndcam::StatusCode`, so you can convert directly with a cast

#### Failure causes by function

| Function | On failure | Code and cause |
|---|---|---|
| `openRaw` | Returns `nullptr`, with the cause in `status` | **InvalidParam**: width·height is 0 or less or odd, bits outside 8–16<br>**IoError**: the installed profile (`cns/module.bin`) is missing or changed (integrity check failed; "profile bundle: ...: integrity check failed" is logged at Error), a usage·overrides file exists but has a wrong format<br>**NotSupported**: platform without a GPU ISP, `module_profile` specified with the release library<br>**BackendError**: cannot open the ISP due to lack of GPU resources, etc. |
| `process` | Cause in `Status`. `out` may be only partly filled, so do not use it | **InvalidParam**: an input buffer is empty or its size differs from the session<br>**NotSupported**: dma_buf offset is not 0<br>**BackendError**: failure during dma_buf import, GPU processing, or copy to the CPU |
| `sensorInfo` | Cause in `Status` | **IoError**: cannot read the profile (including integrity check failure)<br>**NotSupported**: `module_profile` specified with the release library |
| `defaultConfig` | Returns settings that reflect only the files read | **IoError** (`*status`): some profile files could not be read<br>**NotSupported** (`*status`): `module_profile` specified with the release library (returns built-in defaults) |
| `setConfig` | `accepted = false` | The session is already closed |

Out-of-range setting values and a missing color calibration file are not treated as failures. Values are brought into range, and if there is no calibration, the session opens with only AWB·CCM turned off. Both cases leave a Warn log.

#### AE/AWB sensor write failures

AE/AWB writes sensor values on the session's own thread, so a write failure does not make the app's function calls fail. Instead, it retries and reports through result fields and logs.

| Situation | Behavior |
|---|---|
| The sensor rejects an exposure·gain write | Retries a few times immediately, and if that fails, retries on the next frame. `ae.write_failures` increases |
| The sensor rejects a balance write | Retries every frame until accepted and leaves a Warn log |
| Cannot read the sensor's range or current values | Starts AE with only the `IspConfig` ranges |

### 3.2 IspApplyResult — How settings were applied

`setConfig()` does not reject values; it corrects them to acceptable values and applies them. To see what was corrected, check `adjusted`.

| Field | Description |
|---|---|
| `accepted` | true if the session is open |
| `config_id` | Number stamped in `Frame::config_id` of the frames these settings apply to |
| `adjusted` | List of corrected fields (`IspAdjustment{field, reason}`). Empty if accepted as is |

| Reason for correction | Example (field: reason) |
|---|---|
| Out of range | `luma_nr.strength`: "5 is outside [0, 3]; set to 3" |
| NaN·Inf | `tone.gamma`: "not a number; set to 2.2" |
| Value not allowed | `ae.flicker_hz`: "45 is not 0, 50 or 60; set to 0" |
| Inconsistent with another field | `ae.exposure_min_us`: "... is above exposure_max_us; set to ..." |
| Not usable in this session | `ae.enabled`: becomes false in a session with no sensor |
| Sensor mode limit | `luma_nr.radius`: "4 is above what sensor mode 0 affords (1); set to 1" |
| No effect on the output format | `chroma_nr.enabled`: "no effect on GRAY8 output" |

### 3.3 Logs

All library messages go to the log: which profile the session opened with, disabled processing stages, AE/AWB retries, failure causes, and so on. If no callback is registered, Info and below go to stdout and Warn and above go to stderr, in the format `[tag] message`. When a problem occurs, check the log at open time first. It lists all profile files actually read.

| Tag | Contents |
|---|---|
| `IspSession` | Open details, profiles and calibration read, setting adjustments |
| `IspEngine` | Noise model, NR·sharpening state |
| `TegraSwIsp` | GPU·EGL errors |
| `AE`, `AWB` | AE/AWB start and state, sensor write retries |

The log level values are the same as libcndcam's `cndcam::LogLevel`. In apps that use the libcndcam depth camera API, SW ISP logs are automatically routed to the libcndcam log, so you only need to set `cndcam::setLogLevel()`/`setLogCallback()`.

## 4. API functions

The `IspSession` functions are in `session.hpp`. Call `process()` of a session from only one thread (hereafter the "processing thread"). "Thread-safe" in the tables means you may call the function from another thread while the processing thread runs `process()`. Call all functions only from Linux user space, never from a signal handler.

### 4.1 Session preparation

#### defaultConfig

```cpp
static IspConfig IspSession::defaultConfig(const ProfileParams& profile = ProfileParams{},
                                           Status* status = nullptr);
```

| Purpose | Gets the product default settings tuned for the camera module. Use them as the starting value of `RawParams::isp`. Does not open a session |
|---|---|
| Parameters | `profile`: profile to use (usually the default). `status`: where to receive the result (optional) |
| Return value | `IspConfig`. Always a valid value |
| Errors | If some profile files cannot be read, reflects only what was read and sets `*status` = IoError. If `module_profile` is given to the release library, built-in defaults and NotSupported |
| Threads | Reentrant |

#### sensorInfo

```cpp
static Status IspSession::sensorInfo(const ProfileParams& profile, SensorInfo& out);
```

| Purpose | Gets the sensor information of the module profile (mode list, gain units, apply latency). Used to select a sensor mode and implement SensorControl when you implement capture yourself |
|---|---|
| Return value | On Ok, `out` is filled. IoError if the profile cannot be read, NotSupported if `module_profile` is given to the release library |
| Threads | Reentrant |

#### installedModuleProfile · usageProfilePath

```cpp
static std::string IspSession::installedModuleProfile();
static std::string IspSession::usageProfilePath(const ProfileParams& profile = ProfileParams{});
```

| Purpose | Checks which profile files are actually used. `installedModuleProfile()` returns the default module file used when `module_profile` is empty, and `usageProfilePath()` returns the path of the usage profile that will be applied |
|---|---|
| Return value | A path. Empty string if the file does not exist. `installedModuleProfile()` returns `/usr/share/nexell_swisp/profiles/cns/module.bin` (the installed profile bundle, B.2) in the release library and `.../cns/module.yaml` in an internal build. Either way it is under `cns/`, so the installed usage profiles are in `../usage/` from that folder. The default of `usageProfilePath()` is `/usr/share/nexell_swisp/profiles/usage/view_low_light.yaml` |
| Threads | Reentrant |

#### openRaw

```cpp
static std::unique_ptr<IspSession> IspSession::openRaw(const RawParams& params, Status& status);
```

| Purpose | Opens an ISP session. Reads the profile, prepares GPU resources, and starts AE/AWB if `params.sensors` is set |
|---|---|
| Parameters | `params`: section 2.5 (`width`, `height` required). `status`: result |
| Return value | The session on success; on failure, `nullptr` with the cause in `status` (section 3.1) |
| Conditions | If you pass a sensor, the sensor must already be streaming, and the SensorControl object must outlive the session |
| Time | About 70 ms for the first session in a process because of CUDA initialization, 4–10 ms after that |
| Resources | GPU memory about 62–71 MiB for Stereo 1080p (Appendix A.2). One AE/AWB thread if there is a sensor |
| Threads | Reentrant |

### 4.2 Frame processing

#### process

```cpp
Status IspSession::process(const RawFrame& in, Frame& out);
```

| Purpose | Processes one RAW frame (a left/right pair for stereo) and receives the result image. The result is ready when the call returns (synchronous call). In a session connected to a sensor, this frame's statistics go to AE/AWB, and its state is placed in `out.ae` and `out.awb` |
|---|---|
| Parameters | `in`: RAW buffer per camera and the sensor state of that frame (section 2.5). `out`: result (section 2.7) |
| Return value | On Ok, `out` is usable. Otherwise the cause (section 3.1) |
| Buffer lifetime | Input buffers need to be valid only until the call returns (they can be reused·returned after it returns). Result `image[]` is valid until the next `process()`, and `host_image[]` while you hold `holder` |
| Time | Stereo 1080p: about 4.2 ms with dma_buf·GPU input, about 6.4 ms with CPU input·output (Appendix A.1) |
| Threads | Processing thread only |

#### wait

```cpp
bool IspSession::wait(const Frame& frame);
```

| Purpose | Waits until the GPU work of the frame finishes. Currently `process()` returns only completed frames, so this returns true immediately. A placeholder for future asynchronous processing |
|---|---|
| Threads | Thread-safe |

### 4.3 Changing settings

#### config · setConfig

```cpp
IspConfig IspSession::config() const;
IspApplyResult IspSession::setConfig(const IspConfig& config);
```

| Purpose | Reads and changes ISP settings during operation. Read the current settings with `config()`, change only the fields you need, and pass them to `setConfig()`. They apply to both left and right cameras at the same time from the next frame. If you change the AE range, AE converges again within the new range |
|---|---|
| Return value | `config()`: current settings (or new settings not yet applied, if any). `setConfig()`: apply result (section 3.2) |
| Time | Returns immediately. Applied from the first frame after the call |
| Threads | Thread-safe |

#### setHostOutput · hostOutput

```cpp
void IspSession::setHostOutput(bool on);
bool IspSession::hostOutput() const;
```

| Purpose | Sets whether to also receive the result image in CPU memory. Turn it on when you use or save images on the CPU. If you use the result only on the GPU, keep it off to avoid the copy cost. Off by default |
|---|---|
| Cost | Per camera per frame, a copy of about 6.2 MB for 1080p BGR8 (memory is reused from a pool), about 0.4 ms more processing time |
| Threads | Thread-safe. Applied from the next `process()` |

### 4.4 Session information and closing

#### eyes · width · height · output · sensorMode · isOpen

```cpp
Eyes IspSession::eyes() const;
int IspSession::width() const;      // Image width of one camera
int IspSession::height() const;
PixelFormat IspSession::output() const;
int IspSession::sensorMode() const; // sensor_mode given at open
bool IspSession::isOpen() const;
```

Return the values set when the session was opened. All are Thread-safe. `isOpen()` becomes false after `close()`.

#### memoryUsage

```cpp
std::vector<MemoryItem> IspSession::memoryUsage() const;
```

| Purpose | Shows the memory the session allocated, by item (output buffers, NR buffers, statistics, etc.). Use it to check memory usage. Capture buffers belong to the app and are not included |
|---|---|
| Threads | Calling from the processing thread is recommended. Do not call it at the same time as open·close |

#### close · ~IspSession

```cpp
void IspSession::close();
IspSession::~IspSession();          // Calls close()
```

| Purpose | Stops AE/AWB and releases GPU resources. Leaves the sensor settings as they are (the last exposure·gain remains). Safe to call more than once. The session is a `unique_ptr`, so it closes automatically when it goes out of scope |
|---|---|
| Conditions | When `process()` is not running. After closing, do not use `Frame::image[]` you already received (`host_image` held by `holder` stays valid). Clean up the SensorControl object after `close()` returns |
| Time | 2–6 ms. If AE/AWB was running, it can take up to 100 ms more |
| Threads | On the processing thread (or after processing has ended) |

### 4.5 Creating Buffers

```cpp
static Buffer Buffer::fromHost(const void* data, int width, int height, size_t pitch);
static Buffer Buffer::fromDmaBuf(int fd, int width, int height, size_t pitch, size_t offset = 0);
static Buffer Buffer::fromNative(const void* handle, int width, int height, size_t pitch);
// Jetson build (cuda.hpp)
Buffer nexell::swisp::cuda::buffer(const void* device_ptr, int width, int height, size_t pitch);
void*  nexell::swisp::cuda::pointer(const Buffer& b);   // nullptr if not Native
```

These create a `Buffer` for the memory kind (section 2.2). They do not copy or own the memory. Use `cuda::pointer()` to get the CUDA pointer of a result image (`Frame::image`) and pass it to the next CUDA processing. All are inline and can be called from any thread. The offset of `fromDmaBuf()` currently supports only 0.

### 4.6 Reading and writing settings files

```cpp
bool nexell::swisp::readIspConfig(const std::string& path, IspConfig& config, std::string& error);
bool nexell::swisp::writeIspConfig(const std::string& path, const IspConfig& config, std::string& error);
```

| Purpose | Use these to manage ISP settings in files instead of code (`isp_config_io.hpp`). `writeIspConfig()` writes all fields, and `readIspConfig()` overwrites in `config` only the fields present in the file. So the file only needs the items you want to change |
|---|---|
| Format | YAML (JSON if the extension is `.json`). Under the top-level key `isp_config`, use the struct field names as is. bool is on/off, true/false, yes/no, 1/0 |
| Errors | Returns false and reports the file and key in `error`. In this case `config` is not changed. Happens when the file does not exist, the format is wrong, or there is an unknown key (not ignored, to catch typos) or a value of the wrong type. No range check is done (`setConfig()` does it) |
| Threads | Reentrant |

```yaml
%YAML:1.0
isp_config:
  ae: { flicker_hz: 50, ev_stops: 0.5 }
  sharpen: { profile: natural }
```

### 4.7 Checking the version

```cpp
const char* nexell::swisp::libraryVersion();     // "0.10.0"
const char* nexell::swisp::libraryCommit();      // Source commit that was built
const char* nexell::swisp::libraryCommitDate();
const char* nexell::swisp::libraryBuildType();   // "Release"
```

| Purpose | Checks the version of the library actually loaded. `NEXELL_SWISP_VERSION_STRING` in the header is the version at compile time, so use these functions to check which version is running after a package update. Showing it in logs or the app's About screen helps with support requests |
|---|---|
| Compatibility | Until 1.0, only the same minor version is compatible (0.10.x, SONAME `libnexell_swisp.so.0.10`). For updates within the same minor version, you only replace the package without rebuilding the app. **0.10.0 is not compatible with 0.9.x** (the layout of `IspConfig` changed). Apps built with 0.9.x must be rebuilt with `find_package(nexell_swisp 0.10)` |
| Threads | Thread-safe |

### 4.8 Log settings

```cpp
using LogCallback = std::function<void(LogLevel level, const char* tag, const char* message)>;
void nexell::swisp::setLogCallback(LogCallback callback);
void nexell::swisp::setLogLevel(LogLevel level);   // Default Info
LogLevel nexell::swisp::logLevel();
```

| Purpose | Sends library logs to the app's log system, or sets the level to output. Passing an empty callback returns to the default output (stdout/stderr). Messages below the level are not built, so they cost nothing |
|---|---|
| Notes | A process-wide setting. `message` has no trailing newline |
| Threads | Thread-safe. Can be called at any time |

## 5. Sensor connection (SensorControl)

For AE/AWB to control the sensor directly, it needs an interface that reads and writes sensor values. The library does not access V4L2 or the sensor driver directly, so the app implements `SensorControl` (`sensor_control.hpp`) and passes it in `RawParams::sensors`. Driver differences between sensors are handled inside this implementation.

- **Units**: exposure in µs, gain in sensor driver units (`SensorInfo::gain_factor` is x1), balance with 256 = x1. `sensor` 0 is left, 1 is right.
- **Thread**: Called from the session's AE/AWB thread. It can be called at the same time as the app's capture or `process()`, so implement it to be thread-safe.
- **Return value**: Write functions return true if the value was applied to the sensor, and false if the sensor rejected it (the session retries). Read functions return false if the value is unknown.
- **Apply latency**: Putting a written value into `RawFrame::sensor` from the frame where it actually takes effect is the app's job.

| Function | Purpose | If it returns false |
|---|---|---|
| `bool exposureRange(int sensor, int& min_us, int& max_us)`<br>`bool gainRange(int sensor, int& min, int& max)` | Exposure·gain range the driver allows in the current mode. Keeps AE within device limits | Uses only the `IspConfig` ranges |
| `bool exposure(int sensor, int& us)`<br>`bool gain(int sensor, int& value)`<br>`bool balance(int sensor, int& red, int& blue)` | Current sensor values. Read at start so that AE/AWB starts from the current state | Starts from mid-range·x1·256 |
| `bool setExposure(int sensor, int us)`<br>`bool setGain(int sensor, int value)` | Writes the exposure·gain AE decided to the sensor | Retries |
| `bool setBalance(int sensor, int red, int blue)` | Writes the R/B balance AWB decided to the sensor. The session applies the CCM for that balance from the corresponding frame | Retries |
| `void prepareGainWrites(int sensor)` | Called once before AE writes gain for the first time. If the driver needs setup before the total gain control is written, do it here. The default implementation does nothing | — |

## 6. Usage examples

### 6.1 Processing recorded RAW (no sensor)

Processes 1080p stereo RAW read from a file. There is no sensor, so AE/AWB does not run, and processing follows the sensor state at recording time.

```cpp
#include <nexell/swisp/session.hpp>
namespace sw = nexell::swisp;

sw::RawParams p;
p.width = 1920; p.height = 1080;
p.pattern = sw::BayerPattern::Grbg;
p.sensor_mode = 3;
p.isp = sw::IspSession::defaultConfig(p.profile);

sw::Status status;
auto isp = sw::IspSession::openRaw(p, status);
if (!isp) { std::fprintf(stderr, "%s\n", status.toString().c_str()); return; }

sw::RawFrame in;
in.raw[0] = sw::Buffer::fromHost(left16,  1920, 1080, 1920 * 2);   // uint16, MSB-aligned
in.raw[1] = sw::Buffer::fromHost(right16, 1920, 1080, 1920 * 2);
for (auto& s : in.sensor) {             // Sensor state at recording time
    s.exposure_us = 16667; s.gain = rec_gain;
    s.red_balance = rec_red; s.blue_balance = rec_blue;
}

isp->setHostOutput(true);               // Because we save on the CPU
sw::Frame out;
if (sw::Status s = isp->process(in, out); s.ok()) {
    // out.host_image[0], [1]: BGR8 images
} else {
    std::fprintf(stderr, "%s\n", s.toString().c_str());
}
```

### 6.2 Live camera (with AE/AWB)

This is the case where you implement capture yourself. If you implement and pass the sensor interface, AE/AWB runs. Capture buffers are passed as dma_buf without copying.

```cpp
struct MySensors : sw::SensorControl {   // Called from the AE/AWB thread, so make it thread-safe
    bool exposureRange(int s, int& lo, int& hi) override { /* VIDIOC_QUERYCTRL, etc. */ }
    bool gainRange(int s, int& lo, int& hi) override     { /* ... */ }
    bool exposure(int s, int& us) override               { /* VIDIOC_G_CTRL, etc. */ }
    bool gain(int s, int& v) override                    { /* ... */ }
    bool balance(int s, int& r, int& b) override         { /* ... */ }
    bool setExposure(int s, int us) override             { /* VIDIOC_S_CTRL, record the frame it applies to */ }
    bool setGain(int s, int v) override                  { /* ... */ }
    bool setBalance(int s, int r, int b) override        { /* ... */ }
} sensors;

sw::SensorInfo info;
sw::IspSession::sensorInfo(p.profile, info);   // Mode list, gain units, apply latency
/* Start sensor streaming */
p.sensors = &sensors;                          // Use AE/AWB
auto isp = sw::IspSession::openRaw(p, status);

while (capturing) {
    in.raw[0] = sw::Buffer::fromDmaBuf(left_fd,  1920, 1080, pitch);   // zero-copy
    in.raw[1] = sw::Buffer::fromDmaBuf(right_fd, 1920, 1080, pitch);
    in.sensor[0] = /* Sensor state this frame was captured with */;
    in.sensor[1] = /* ... */;
    in.frames_elapsed = 1 + dropped;            // Add any dropped frames
    if (!isp->process(in, out)) break;
    /* Use out.image[] for the next GPU processing. Exposure has converged if out.ae.state == 3 */
    /* Processing is done, so return the capture buffers to the driver */
}
isp.reset();                                    // Close the session first,
/* then stop sensor streaming and clean up sensors */
```

### 6.3 Changing settings during operation

```cpp
sw::IspConfig c = isp->config();
c.ae.flicker_hz = 50;
c.sharpen.profile = sw::SharpenProfile::Natural;
sw::IspApplyResult r = isp->setConfig(c);       // May be called from another thread
for (const auto& a : r.adjusted)
    std::printf("%s: %s\n", a.field.c_str(), a.reason.c_str());
// Images from the frame where out.config_id == r.config_id onward have the new settings applied
```

### 6.4 Call order summary

| Step | Points to note |
|---|---|
| 1. `defaultConfig()`, prepare `RawParams` | The profile must be installed |
| 2. (Live) Start sensor streaming → `openRaw()` | SensorControl must outlive the session |
| 3. `process()` for each frame | From one thread only. Input size = session size. Result `image[]` is valid only until the next call, so copy it to use it longer |
| 4. `setConfig()` when needed | From any thread |
| 5. Stop the processing loop → `close()` → clean up the sensor | Do not close while `process()` is running |

## Appendix A. Performance and resources

Measurement environment: Jetson Orin, power mode MAXN_SUPER (GPU clock not fixed), 1920×1080, BGR8 output, default settings (AE·AWB·NR on, sharpening off). 300 measurements.

### A.1 Processing time

Processing one 1920×1080 stereo pair takes 4–7 ms, well within the 30 fps frame period (33.3 ms).

| Operation | Condition | p50 (ms) | p99 (ms) |
|---|---|---|---|
| `process` | Stereo, dma_buf·GPU input | 4.17 | 4.27 |
| `process` | Stereo, CPU input + CPU output | 6.39 | 6.57 |
| `process` | Mono, CPU input | 3.21 | 3.34 |
| `process` | Stereo 640×480, CPU input | 1.45 | 1.50 |
| `openRaw` | First session in a process (including CUDA initialization) | About 71 |  |
| `openRaw` | From the second session | 4–10 |  |
| `close` | No AE/AWB | 2–6 |  |

Settings changed with `setConfig()` apply from the first frame after the call.

### A.2 Memory

| Session | GPU memory |
|---|---|
| Stereo 1920×1080, CPU input | 70.6 MiB |
| Stereo 1920×1080, dma_buf·GPU input | 62.2 MiB |
| Mono 1920×1080 | 35.3 MiB |
| Stereo 640×480 | 10.6 MiB |

| Item (one 1920×1080 camera) | Count | Size (bytes) | Condition |
|---|---|---|---|
| Output buffer | 3 | 19,906,560 | Always |
| Luma NR buffer | 2 | 8,294,400 | Always |
| Chroma NR buffer | 4 | 4,408,320 | Always |
| CPU input upload buffer | 1 | 4,423,680 | With CPU input |
| Statistics (16×12 zones) | 1 | 6,144 | When AE/AWB is used |

CPU memory: about 26 MB for the first session in a process (mostly the CUDA context), and 1–2.4 MB more for each later session. With CPU output on, it uses 6.2 MB of pinned memory per camera per frame, reused from a pool. Capture buffers (about 16.6 MB per camera for 1080p) are allocated separately by the app.

### A.3 Data paths and threads

| Input·output | Method |
|---|---|
| dma_buf input | Imported through EGL, no copy. The same fd is imported only the first time and released when the session closes |
| GPU (Native) input | No copy |
| CPU input | Copied to the GPU once |
| Output | GPU buffer. With CPU output on, copied once more to pinned memory |

`process()` runs on the calling thread. The session creates one thread for AE/AWB only when a sensor is connected.

## Appendix B. Installation and profiles

### B.1 Installation

SW ISP is distributed as the Debian package `libnexell-swisp`. The CUDA and OpenCV versions differ by JetPack, so the packages are also split by JetPack.

| Package | JetPack | CUDA | OpenCV |
|---|---|---|---|
| `libnexell-swisp_0.10.0_arm64.deb` | 6.2 (L4T R36.4) | 12.6 | 4.10 |
| `libnexell-swisp_0.10.0+jp7_arm64.deb` | 7.2 (L4T R39.2) | 13.2 | 4.14 |

```bash
sudo apt install ./libnexell-swisp_0.10.0_arm64.deb
# To reinstall the same version
sudo apt install --reinstall ./libnexell-swisp_0.10.0_arm64.deb
```

There is only one package name, `libnexell-swisp`, regardless of version. Installing 0.10.0 **replaces** 0.9.x (`.so.0.9` is removed and `.so.0.10` is installed). The two versions cannot be installed together, so rebuild apps built with 0.9.x (libcndcam, etc.) around the time you install 0.10.0.

OpenCV is not in the package dependencies, so install the version in the table in `/usr/local` beforehand. If OpenCV is not found at install time, a warning appears. Do not link it mixed with the system default OpenCV (4.5, etc.).

| Install location | Contents |
|---|---|
| `/usr/lib/libnexell_swisp.so*` | Library |
| `/usr/include/nexell/swisp/` | Headers |
| `/usr/lib/cmake/nexell_swisp/` | CMake package |
| `/usr/share/nexell_swisp/profiles/` | Default profiles (B.2) |
| `/usr/share/nexell_swisp/LICENSE` | License |
| `/var/lib/nexell_swisp/` | Folder for the per-device overrides file. Remains after the package is removed |
| `/var/lib/nexell_swisp/usage/` | Folder for user-made usage profiles (created empty at install). Remains after the package is removed |

#### Building the app

```cmake
find_package(nexell_swisp 0.10 REQUIRED)   # Accepts only 0.10.x. If 0.9 is required, 0.10 is not found
target_link_libraries(my_app PRIVATE nexell::swisp)
```

### B.2 Profiles

A profile is a file that holds the characteristics of a camera module (sensor, lens, lens shading, color calibration), default ISP settings, and tuning values. The profile of the default camera module is installed with the library, so you usually do not need to specify one.

| File (`/usr/share/nexell_swisp/profiles/`) | Contents |
|---|---|
| `cns/module.bin` | Installed profile bundle: common ISP settings and tuning, CNS module (sensor·lens·lens shading), color calibration, sensor characteristics. It is encrypted and integrity-checked, so it cannot be read or modified. If even one byte changes, the session does not open (IoError; reinstall the package) |
| `usage/view_low_light.yaml`, `usage/view_high_light.yaml` | Per-use settings (YAML, `isp_config` only): for display, measured on the L6 module. 200 lux or below (default for the CNS module), 400 lux or above |
| `overrides_example.yaml` | Example of a per-device overrides file |

#### Order in which settings are layered

At open, files are read in the order below, and for the same item the value read later wins. Values the app gives with `setConfig()` apply on top of that.

Installed profile (`cns/module.bin`) → usage profile → `overrides.yaml` → app's `IspConfig`

From the usage profile and `overrides.yaml`, `isp_config` and `awb_calibration` (overrides only) are read. `tuning` holds internal constants fixed in the product, so the `tuning` section of user files is ignored, and the ignored files and keys are logged as warnings at open (e.g. `overrides.yaml: tuning.ae.key.max_stops: ignored -- tuning is fixed in this build`). However, the 10 keys moved to `isp_config` in 0.10.0 are read as `isp_config`, with a warning, even if they are under `tuning` as in 0.9.x files.

#### Which file to modify

| What you want to do | How |
|---|---|
| Change brightness·noise reduction·sharpening, etc. from the app | `setConfig()`, or a file read with `readIspConfig()` (section 4.6). Do not modify the profile |
| Change the setting values or color calibration of one specific device | Copy `overrides_example.yaml` to `/var/lib/nexell_swisp/overrides.yaml` and keep only the items to change. You can use the `isp_config` and `awb_calibration` sections (`tuning` is ignored with a warning; the 10 keys moved to isp_config in 0.10.0 are read as isp_config even if written under `tuning`). It is not removed by library updates. After changing it, reopen the session to apply it |
| Create your own per-use settings | Copy an installed `usage/` file to `/var/lib/nexell_swisp/usage/<name>.yaml`, modify it, and pass that path in `ProfileParams::usage_profile`. It is not removed by library updates |
| Use a different camera module (sensor·lens) | Not supported in the release library (`module_profile` gives NotSupported). Internal build only |

Do not modify the installed profiles (`/usr/share/nexell_swisp/`) directly. Package updates overwrite them, and if `cns/module.bin` is changed, sessions do not open.

#### Custom module profiles (internal build only)

Using a custom `module.yaml` through `ProfileParams::module_profile` works only in an internal library built with YAML profiles (`-DNEXELL_SWISP_PROFILE_YAML=ON`). The release library uses only the installed CNS module. If you need a different camera module, contact Nexell.

The open log lists all file paths actually read (including overrides), so you can check in the log that the intended profile was used.

## Appendix C. Change history

| Version | Date | Changes |
|---|---|---|
| 0.10.0 | 2026-12-03 | **API·ABI change**: SONAME `libnexell_swisp.so.0.10`; apps built with 0.9.x must be rebuilt. Moved 10 items of the profile `tuning` (NR filter radius·method, shading strength·limit, sharpen gain floor, toe) to `IspConfig` (new types `LumaNrMethod`, `LumaNrConfig`, `ChromaNrConfig`, `ShadingConfig`). Bundled the installed profile into a single encrypted `cns/module.bin` (`tuning` in user files is ignored; `module_profile` is internal build only). Renamed usage files: `view_low_light.yaml` (default), `view_high_light.yaml` |
| 0.9.3 | 2026-12-03 | AE sensor write failure log, rewrite (nudge) when metering of the two eyes disagrees. Replaced the default usage profiles with 2 L6-measured presets (default 200lux). User usage folder `/var/lib/nexell_swisp/usage/`. No API change |
| 0.9.2 | 2026-11-19 | First release |
