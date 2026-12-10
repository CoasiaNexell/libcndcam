# Tests

Every test runs without a camera, module or board.

## cndcam_api_tests (public headers only)

| Case | Scope |
|---|---|
| public_api_basics | Status, Result, logging, StreamProfile, Frame, Pipeline config |
| error_paths | Failure reasons from open, grab and calc. Factory names, default status codes, StereoPipeline input checks, sensors on a fake camera |
| product_profile | ProductProfile and resolveOpenParams agree with each other |
| c_api_errors | C API argument errors and failure reasons |
| dll_interface | Public C++ API across the library boundary |
| stereo_pipeline | SGBM depth from synthetic pairs. StereoPipeline output, its stages, direct `calc()` |
| rectify | Rectifier, including fisheye |
| rectify_conformance | Same rectified output on every platform |
| rectify_correction | Recalibration correction: arithmetic, storage, estimator |
| calib_format | Calibration YAML format, mode selection, calibration source |
| calib_store | Calibration storage on a file-backed EEPROM (calibstore builds) |
| device_calibration | eSP876 flash calibration decode (public path) |
| depth_metrics | Depth quality metrics |
| disparity_filter | Disparity filters |

## cndcam_internal_tests (internal headers)

| Case | Scope |
|---|---|
| esp876_depth | eSP876 depth payload decode |
| esp876_restore | eSP876 restore of saved chip settings (sparse mode off): every entry is written even after one fails, and the failures are listed by index |
| esp876_strings | Module string table in flash (Linux) |
| esp876_write | Flash writes on a simulated module (Linux) |
| esp876_descriptor | USB descriptor decode (Windows) |
| nsdnet_input_pack | NSDNet input tensor packing |
| portable_crt | Portable C runtime helpers |
| sgbm_cuda_limits | When the SGBM CUDA path drops 8 paths to 4 (size after downscale, disparity count); runs without CUDA |
| depth_display_range | The viewer's depth colour range by baseline (`apps/common/view_helpers.hpp`) |

## cndcam_gpu_tests (CUDA builds, label `gpu`)

| Case | Scope |
|---|---|
| disparity_filter_cuda | Disparity filters, CPU and GPU results match |
| cuda_rectify_lease | GPU rectify output buffer exhaustion |
