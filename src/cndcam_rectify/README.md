# cndcam_rectify

Module for applying runtime undistortion and rectification to raw stereo input.

## Responsibilities

- `Undistorter`
- `Rectifier`
- the calibration file (`rectify_params.hpp`): `loadStereoCalibrationYaml` / `parseStereoCalibrationYaml`,
  `saveStereoCalibrationYaml` / `emitStereoCalibrationYaml`, `validateStereoCalibration`, and
  `selectStereoRectifyParams` to turn one of its modes into `StereoRectifyParams`
- recalibration: `RectifyCorrection` helpers and `Recalibrator` (`rectify_correction.hpp`),
  `RecalibrationSession` (`recalibration_session.hpp`), `LiveRectification` (`live_rectification.hpp`)
- provide rectified intrinsics and baseline information
- optional CUDA remap output through `CudaImageBuffer`

## Boundary

- raw stereo capture is handled by `cndcam_depthcam`
- runtime rectification is handled by `cndcam_rectify`
- depth computation from rectified input is handled by `cndcam_calcdepth`

This module is the layer that applies calibration results at runtime.

`CNDCAM_WITH_CUDA=ON` adds the OpenCV CUDA `cudawarping` backend. Rectification maps are uploaded once and reused. A CUDA-capable depth backend can consume the rectified device buffers directly; otherwise the existing CPU `cv::remap` path remains available.

## When To Use It

- when left/right stereo input must be converted into rectified images suitable for depth computation
- when YAML output from an external calibration tool must be applied at runtime
- when downstream depth computation should be able to assume rectified input

## Out of Scope

- checkerboard / ChArUco detection
- stereo calibration solver execution
- depth computation
- camera device control

## Related Documents

- [DESIGN.md](DESIGN.md)
