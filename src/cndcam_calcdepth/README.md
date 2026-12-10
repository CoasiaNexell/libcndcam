# cndcam_calcdepth

Module for computing depth in host software from left/right stereo input.

## Responsibilities

- `ICalcDepth`
- `StereoPipeline`
- `StereoParams`
- `createCalcDepth("sgbm" | "nsdnet")`

## Boundary

- raw stereo capture is handled by `cndcam_depthcam`
- runtime rectification is handled by `cndcam_rectify`
- stereo-to-depth computation is handled by `cndcam_calcdepth`

In other words, this module owns the host-software branch of the pipeline whenever the host is responsible for computing depth.

## Current Implementation

- `SgbmStereoBackend`
- optional `NsdnetStereoBackend` (TensorRT, `CNDCAM_WITH_NSDNET`)
- matcher-coupled disparity processing: WLS refinement and confidence masking (SGBM)
- outputs: `Frame::depth` (Z16), `Frame::disparity` (float px) and `Frame::disparity_baseline_m`;
  no post-processing filters -- callers apply `cndcam_depthfilter` themselves

## Errors

`ICalcDepth::open()` / `calc()` keep their `bool` result; `lastStatus()` then holds the reason.
`openEngine()` / `calcFrame()` return it directly as a `cndcam::Status` and never report a failure as
`Ok`, even for a backend that does not implement `lastStatus()`. `StereoPipeline` does the same:
`lastStatus()`, `openWithStatus()`, `grabWithStatus()`, and it keeps the depth engine's own reason when
`open()` fails or a frame cannot be computed. The CUDA entry points (`calcCuda`) still return only `bool`.

## Build Dependency

This module currently requires OpenCV `ximgproc` from `opencv_contrib` in addition to `core`, `imgproc`, and `calib3d`.

The SGBM path uses `ximgproc`. If it is not present, CMake configuration fails.

The SGBM backend runs on CUDA when the build has that path (`CNDCAM_WITH_CUDA=ON` and an OpenCV with
`cudastereo`) and on the CPU otherwise; there is no run-time choice. `sgbmCudaAvailable()` says which.
Host input still gives host output on CUDA. See
[SGBM_BACKEND.md](SGBM_BACKEND.md) §12 for its limits.

## When To Use It

- when depth must be computed from raw left/right input such as GMSL stereo
- when rectification, matching, and post-processing should be composed into one pipeline

## Related Documents

- [DESIGN.md](DESIGN.md)
- [SGBM_BACKEND.md](SGBM_BACKEND.md)

## NSDNet result resolution

`StereoParams::output_width` and `output_height` optionally select the returned
resolution for both `calc()` and `calcCuda()`. Both default to zero, preserving
the rectified input resolution. Set both to positive values before `open()`;
a partial pair or negative value is rejected. These fields are NSDNet-specific.

```cpp
cndcam::StereoParams params;
params.width = 1920;
params.height = 1080;
params.output_width = 960;
params.output_height = 540;
// Set model path, calibrated input intrinsics and baseline as usual.
backend->open(params);
```

Depth is still computed in millimeters using disparity and focal length at the
model input scale. Only result sampling changes: depth and
confidence use nearest-neighbor sampling; returned color is resized linearly
to stay aligned. A target equal to the valid model depth size skips depth
resizing. Returned intrinsics scale with pixel-center resize geometry;
`intrinsics()` reports the configured output camera model. Raw disparity stays
at its valid native model resolution and in model-pixel units.

CUDA output resizes run on the TensorRT stream after depth generation. The
zero/default options preserve the existing input-sized outputs. Rebuild the
SDK, reinstall its headers/libraries, and rebuild dependent applications after
changing the public `StereoParams` layout.
