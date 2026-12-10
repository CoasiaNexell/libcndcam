# StereoDepth Tutorial

English | [한국어](README_KO.md)

A Jetson-based stereo depth example using the **cndcam SDK** and **NSDNet TensorRT**. It accepts live GMSL stereo cameras or prerecorded left/right images and produces disparity or metric depth. Depending on the input mode, the pipeline includes GPU ISP processing and stereo rectification.

The tutorial comes in two forms that behave the same: the C++ program (`main.cpp`) and a Python script (`tutorial_stereo.py`, see [Python version](#python-version)).

## API calls and configuration sequence

1. Set `width`, `height`, `sensor_mode`, and `calibration` in the configuration file (`config_from_cam.json` for cameras, `config_from_image.json` for image files). An empty YAML path loads calibration from the GMSL module's calibration EEPROM. Select the matching resolution and mode with `selectStereoRectifyParams()`, then construct `cndcam::Rectifier` from `cndcam_rectify` with `RectifyDevice::Auto`. The `after_rectify` mode still needs calibration to initialize the rectifier and obtain the rectified intrinsics and baseline.
2. Set `engine` to an NSDNet engine compatible with the current Jetson/TensorRT environment. Use `cndcam::createCalcDepth("nsdnet")` from `cndcam_calcdepth`. Fill `StereoParams` from `leftRectifiedIntrinsics()`, `rightRectifiedIntrinsics()`, and `baseline()`, then call `depth->open(params)`. The camera and RAW-file paths also check `depth->supportsCudaInput()`.
3. For live input, create the source with `createStereoRawSource("cns_gmsl")`. Call `IStereoHostFrames::setHostFrames(false)`, start from `defaultOpenParamsFor(module_profile)` (an empty `module_profile` is the module installed with the SW ISP), fill in the resolution, `fps`, `capture_sensor_mode` and left/right device numbers, then call `camera->openDevice(capture)`, which returns a `cndcam::Status` explaining any failure. For file input, set both `left_image` and `right_image` and choose the insertion point with `force_to_insert`.
4. For live input, call `camera->grabFrame(pair)` each iteration to obtain a `StereoFrame`. Live input and `before_isp` pass the GPU ISP’s BGR8 `CudaImageBuffer` pair to `rectifier.rectifyCuda()` and feed `leftRectCuda()` and `rightRectCuda()` to `depth->calcCuda()`. With `before_rectify`, pass host BGR images to `rectifier.rectify()`, then feed the host results from `leftRect()` and `rightRect()` to `depth->calc()`. With `after_rectify`, pass the supplied BGR pair directly to `depth->calc()`. Close the camera and depth backend on exit.

## Grabbed frame data format

In live mode, `grabFrame(cndcam::StereoFrame&)` returns a left/right pair and capture metadata. Because this example calls `setHostFrames(false)`, it processes `pair.cuda_left` and `pair.cuda_right`. Both buffers must be `BGR8` (8 bits each for B, G, and R) and match the configured `width × height`. The GPU buffer's `data` is a CUDA device pointer and cannot be dereferenced on the CPU. `stride` is the number of bytes per row. Host buffers `pair.left` and `pair.right` may be empty with this setting.

`StereoFrame` includes `timestamp_ns`, `seq`, `intrinsics` (per-eye camera parameters and baseline), and `capture` (left/right timestamps, sequences, `pair_delta_ns`, and other metadata). Check `capture.valid` before using its per-eye capture metadata. `ImageBuffer` and `CudaImageBuffer` are non-owning views; the frame's `holder` keeps their image memory alive. Copy the data during the frame's lifetime if needed.

The camera produces a `StereoFrame`, and the depth backend produces a separate `cndcam::Frame result`. `depth->calc()` returns host `Z16` in `result.depth`. `depth->calcCuda()` returns device `Z16` in `result.cuda_depth` and leaves `result.depth` empty. Multiply the raw depth by `result.intrinsics.depth_scale` to obtain meters (NSDNet uses `0.001` m per unit). A raw value of `0` marks invalid depth.

The tutorial requests host `result.disparity` only in `output_mode: "disparity"`. It is `DISPARITY_F32` in model-output pixels and is cropped to the valid output region. `output_width` and `output_height` govern the returned color and depth geometry. The disparity grid keeps its model resolution after cropping.

The tutorial calls capture, rectification, and inference separately. For display, it uses the static helpers `StereoPipeline::copyColorToHost()` for rectified GPU color images and `StereoPipeline::copyDepthToHost()` for host or device depth. The left/right views use the images passed to inference, before any resize of the returned color and depth.

## Features

- Live GMSL capture and prerecorded BGR or Bayer16 stereo pairs.
- CUDA ISP, rectification, and NSDNet inference for camera and RAW-file inputs, avoiding intermediate CPU BGR downloads.
- Optional full ISP processing (shading, CCM, denoising) for RAW-file playback.
- Disparity visualization, depth visualization in millimeters, or headless timing measurements.
- Configurable depth output resolution independent of the TensorRT engine input size.

## Processing Pipelines

| Input mode | Pipeline |
| --- | --- |
| Live camera | GMSL capture → GPU ISP → GPU rectification → GPU tensor preparation → TensorRT |
| `before_isp` | Bayer16 file → GPU ISP → GPU rectification → GPU tensor preparation → TensorRT |
| `before_rectify` | BGR image file → rectification (GPU preferred, CPU fallback) → CPU tensor preparation → TensorRT |
| `after_rectify` | Already-rectified BGR image file → CPU tensor preparation → TensorRT |

Specify **both** `left_image` and `right_image` to use file input. The tutorial opens the cameras when both paths are omitted or empty; supplying only one nonempty path causes an error. Files are loaded once at startup and reused for each iteration. Camera and `before_isp` modes require CUDA rectification and CUDA NSDNet input. Camera capture can use DMA-BUF zero-copy RAW access when available; otherwise it falls back to a RAW upload.

Live-camera input uses the same SDK `cns_gmsl` source, Nexell SW ISP (`nexell::swisp::IspSession`, with its exposure and white balance loops driving the sensors), and source defaults as the CNS session of `cndcam-viewer` (`apps/session/cns_session.cpp`). The tutorial does not apply cndcam-viewer's `cndcam_config.yaml` or the presets it names. Compare the effective ISP settings and AWB tuning file when matching their output or performance. RAW-file replay runs the same SW ISP through its public API (`IspSession::openRaw()`) without the loops: there is no sensor to move, and recorded pixels cannot be re-exposed.

### RAW-file ISP options

With `force_to_insert: "before_isp"`, the `cndcam_isp_en` setting selects one of two paths:

| | `0` — DirectIsp (default) | `1` — CndCamIsp |
| --- | --- | --- |
| Purpose | Minimal RAW-to-BGR processing | Replay the SDK's fuller camera ISP workload |
| ISP | One `IspSession` for the pair | One `IspSession` for the pair |
| Processing | Demosaic, the camera profile's black level, tone curve | ISP plus optional shading, CCM and denoising |
| AE/AWB | None (no sensor) | None (no sensor); CCM from the recorded balance |
| Display | Disabled with `output_mode: ""` | Disabled with `output_mode: ""` |

CndCamIsp uses the SW ISP's CUDA ISP for RAW-file playback, through the public API only. The black level, gains and white level come from the camera profile (`module_profile`), never from the configuration file: the former `raw_black_level`, `raw_white_level`, `raw_gamma` and `raw_gain_*` keys are ignored with a message. Both DirectIsp and CndCamIsp process the left and right images sequentially. The 3A loops do not run on a recording; the CCM is the calibration's for the recorded white balance. `cndcam_isp_en` applies only to RAW-file input at `before_isp`.

RAW inputs must be headerless, little-endian Bayer16 files of exactly `width × height × 2` bytes each; packed RAW10/RAW12 is not supported. Set the correct Bayer pattern (`raw_bayer_pattern`) and the recorded metadata (`cndcam_isp`); the black and white levels come from the module profile. CndCamIsp reads the module profile (`module_profile`, empty: the installed one); the colour calibration is the one it names unless `white_balance_calibration` replaces it.

## Requirements and Build

Run on an NVIDIA Jetson with a compatible JetPack/TensorRT environment and a matching NSDNet `.engine` (the tracked ones are in `resource/models_jetpack6.2.1/` and `resource/models_jetpack7.2.2/`, described in each folder's [README_Model.md](../../resource/models_jetpack6.2.1/README_Model.md); the SDK's Linux build links `resource/models/` to the one for the board's JetPack, and the configs use that link). The installed cndcam SDK must include the `cns_gmsl` and `nsdnet` backends. For CUDA camera/RAW pipelines, build the SDK with:

- `CNDCAM_WITH_JETSON_CAPTURE=ON`
- `CNDCAM_WITH_CUDA=ON`
- `CNDCAM_WITH_NSDNET=ON`

OpenCV HighGUI and an accessible display session are needed for visualization. The SDK's installed headers and libraries must come from the same build.

From the repository root:

```bash
cd tutorials/tutorial_stereo
./build.sh
./build/tutorial_stereo config_from_cam.json
```

`build.sh` first rebuilds the selected SDK and stages it in `<CNDCAM_ROOT>/install`, then builds the tutorial against that SDK. Existing SDK build options (CUDA, NSDNet, camera backends) are preserved. Cached system SDK package paths are cleared to avoid mixing old headers with this checkout. No `sudo` is needed. Configure SDK backend options in `<CNDCAM_ROOT>/build` before running the script.


If necessary, pass the SDK location using `./build.sh -DCNDCAM_ROOT=/path/to/libcndcam`, and supply `-DCUDAToolkit_ROOT=/usr/local/cuda` if CMake cannot locate CUDA. Quit with **Esc**, **q**, or **Ctrl+C**.

## Python version

`tutorial_stereo.py` (with `cndcam_isp.py`) is `main.cpp` ported to the `cndcam` Python module (pybind11). The module's calls are in the [Python API Reference](../../doc/PYTHON_API_REFERENCE.md).

- Configuration files: the same files
- Steps: the same as `main.cpp`, marked by the same `Step 1` to `Step 6` comments (prepare the camera or image, ISP, rectification, inference, depth result, display)
- Timing logs: the same format

### Requirements

- Everything in [Requirements and Build](#requirements-and-build): a Jetson, an NSDNet engine, and an SDK built with `CNDCAM_WITH_JETSON_CAPTURE`, `CNDCAM_WITH_CUDA` and `CNDCAM_WITH_NSDNET`.
- `numpy` and OpenCV for Python (`cv2`) to run the script (`pip install numpy opencv-python`, or the system `python3-numpy` and `python3-opencv` packages).
- The module's own requirements (Python development files, pybind11) are in [python/README.md](../../python/README.md#요구-사항) (Korean).

### Build the module

The module is built together with the SDK (see [Requirements and Build](#requirements-and-build)), so `./build.sh` already produced it. Its location and how to put it on the module search path are in [python/README.md](../../python/README.md#빌드) (Korean).

### Run

From this directory:

```bash
python3 tutorial_stereo.py config_from_cam.json     # live CNS camera
python3 tutorial_stereo.py config_from_image.json   # recorded pair
```

The script uses the module in `<CNDCAM_ROOT>/build*/python`. If your build folder is elsewhere, put it on the search path as described in [python/README.md](../../python/README.md#불러오기).

Quit with **Esc**, **q**, or **Ctrl+C**. The configuration (`Key Configuration` below) is the same for both versions.


### Troubleshooting (Python)

- Module problems (`ModuleNotFoundError`): see [python/README.md](../../python/README.md#문제-해결) (Korean).
- `force_to_insert "before_isp" needs the Nexell SW ISP, which this build of the module does not have`: the module was built without the SW ISP library. Build the SDK on the Jetson.
- `Camera/before_isp requires a CUDA rectifier (CNDCAM_WITH_CUDA=ON)` or `... NSDNet CUDA input support`: the same SDK build requirements as the C++ program; see [Requirements and Build](#requirements-and-build).
## Key Configuration

Edit `config_from_cam.json` or `config_from_image.json`. Relative file paths are resolved relative to the configuration file.

| Setting | Description |
| --- | --- |
| `engine` | **Required** TensorRT engine path |
| `calibration` | Stereo calibration YAML; empty uses the GMSL module's calibration EEPROM (also for image-pair input, so the module must be connected) |
| `left_device`, `right_device` | GMSL video device numbers (default `101`, `100`) |
| `width`, `height` | Input capture/rectification size (default `1920 × 1080`) |
| `fps` | Camera frame rate, live input only (default `30`) |
| `sensor_mode`, `capture_sensor_mode` | Calibration mode and camera capture mode; must match the actual sensor configuration |
| `left_image`, `right_image` | Optional stereo file pair |
| `force_to_insert` | `before_isp`, `before_rectify`, or `after_rectify` |
| `cndcam_isp_en` | `0` (DirectIsp) or `1` (CndCamIsp), for `before_isp` only |
| `raw_bayer_pattern` | Bayer order of the Bayer16 files, for `before_isp` only: `RGGB`, `GRBG`, `GBRG` (default) or `BGGR` |
| `white_balance_calibration` | Optional color/AWB tuning YAML replacing the one `module_profile` names |
| `module_profile` | SW ISP module profile. Empty (default): the one installed with the SW ISP (`<prefix>/share/nexell_swisp/profiles/cns/module.bin`). The released SW ISP (0.10) takes no other: a path here fails to open. Changes for one machine go in `/var/lib/nexell_swisp/overrides.yaml` (`isp_config`, `awb_calibration`) |
| `output_mode` | `disparity` (default), `depth`, `depth_color`, or `""` (headless) |
| `output_width`, `output_height` | Optional returned color/depth size. Both `0` (default) preserve the configured input dimensions |
| `info_duration` | `0`: log the fourth pair after three warm-up pairs; positive: log at that frame interval |

For example, to replay a RAW stereo pair through the extended ISP, add these entries to an existing configuration containing `engine`, `calibration`, and matching image dimensions:

```json
{
  "force_to_insert": "before_isp",
  "left_image": "images/left.raw",
  "right_image": "images/right.raw",
  "raw_bayer_pattern": "GBRG",
  "cndcam_isp_en": 1,
  "module_profile": "",
  "cndcam_isp": {
    "exposure_us": 16667,
    "sensor_gain": 100,
    "white_balance": {
      "left": { "red": 256, "blue": 256 },
      "right": { "red": 256, "blue": 256 }
    },
    "shading_corner_field": 0.881
  },
  "output_mode": ""
}
```

These metadata values are examples; use the values recorded at capture time. Sensor gain is in driver units (`100 = 1×`), while red/blue white-balance registers use `256 = 1×`. The JSON block is a **configuration fragment**, not a complete configuration file.

The example's `shading_corner_field: 0.881` assumes an original S5K3LU mode-3 (1920 × 1080) RAW frame. It lets shading run when calibration selection uses `sensor_mode: -1`. If the calibration file has a matching mode-3 entry, set `sensor_mode: 3` and omit `shading_corner_field` to select that geometry automatically. For other readout geometries, supply the corresponding value or disable shading with `cndcam_isp.shading: 0`. Matching image dimensions alone does not establish the sensor readout geometry.

## Output and Performance

- `disparity`: colorized disparity (closer objects generally have larger disparity).
- `depth`: 16-bit depth in millimeters, displayed as grayscale over `0–5000 mm`.
- `depth_color`: JET colorized depth, matching cndcam-viewer's CNS display mapping.
  Invalid depth (`0`) is black. The fixed range is `70–940 mm` for baselines
  below `40 mm`, and `190–2830 mm` otherwise. Set `"output_mode": "depth_color"`
  in any input configuration to enable it; metric depth is unchanged.
- `output_mode: ""`: disables visualization and display-related readbacks for benchmarking.
- `output_width` and `output_height`: control the returned depth/image geometry without changing the TensorRT engine input size. Both values must be zero or both positive.

Timing logs distinguish input/capture, ISP, rectification, NSDNet inference, and optional display work. **Compute total excludes startup file loading, visualization, and GUI work.** In disparity mode, the GPU-to-host disparity transfer inside `calcCuda()` is part of compute time. File replay reports processing latency for repeated input frames, not live-camera FPS or sensor-control overhead. Live camera timing may include asynchronous capture and ISP work, so SDK internal timings must not simply be added to `grabFrame()` latency.

## Notes

- CUDA buffers are passed directly from ISP to rectification and NSDNet for live-camera and RAW-file pipelines. Display readback happens only when requested.
- Camera DMA-BUF import may vary between local desktop and SSH sessions; fallback RAW uploads can affect performance.
- Calibration data and the left/right camera order must match the selected sensor mode.
- The depth backends do not filter their output. To smooth or fill depth, convert it to disparity and call the `cndcam_depthfilter` functions (`cndcam/disparity_filter.hpp`, or `disparity_filter_cuda.hpp` on device buffers); see API_REFERENCE section 6.
- Rebuild and reinstall the SDK, then rebuild the tutorial, when SDK interfaces or shared metadata structures change.
