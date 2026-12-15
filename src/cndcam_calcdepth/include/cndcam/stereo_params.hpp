// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/types.hpp"
#include <string>

namespace cndcam {

// Stereo depth computation parameters.
struct StereoParams {
    int    width   = 1280;
    int    height  = 720;
    int    fps     = 30;

    Intrinsics left_intrinsics;   // Left camera intrinsics (default: estimated values).
    Intrinsics right_intrinsics;  // Right camera intrinsics.

    // Distance between cameras (rectified baseline; typically 6 cm for stereo).
    double baseline_m = 0.06;

    // --- SGBM (software stereo matching) tuning parameters ---
    // Used only by the SGBM backend; other backends may ignore them.
    int min_disparity   = 0;    // Minimum disparity.
    int num_disparities = 128;  // Disparity search range (multiple of 16). Increase for nearer objects or a longer baseline.
    int block_size      = 5;    // Matching block size (odd value from 3 to 11).
    // OpenCV StereoSGBM mode: "3way" is the current default speed/quality balance.
    // Supported values: "default", "sgbm", "hh", "3way", "hh4".
    std::string sgbm_mode = "3way";

    // Processing scale in the range (0, 1]. For example, 0.5 runs matching at
    // half resolution. SGBM restores depth to the original resolution.
    // Metric depth is preserved because disparity and fx are scaled together.
    // 1.0 disables downscaling and processes at full resolution.
    double downscale = 1.0;

    // SGBM's CUDA matcher (a build with CNDCAM_SGBM_CUDA, see
    // sgbmCudaAvailable()) is cv::cuda::StereoSGM, not the CPU StereoSGBM:
    // num_disparities is rounded up to 64, 128 or 256, sgbm_mode
    // "hh"/"sgbm"/"default" run 8 paths and the rest 4, block_size,
    // pre_filter_cap and the speckle filter do not apply, P1/P2 are these two
    // (census cost, not the CPU's 8/32 * block^2), and there is no WLS
    // (disp_filter and conf_threshold are ignored).
    int sgbm_cuda_p1 = 10;
    int sgbm_cuda_p2 = 120;

    // --- SGBM quality tuning (defaults match the backend's original constants) ---
    int uniqueness_ratio    = 10;   // Best/second-best match margin (%). Higher values remove ambiguous matches (more holes, less noise).
    int speckle_window_size = 100;  // Speckle-filter region size in pixels. 0 disables it.
    int speckle_range       = 32;   // Allowed disparity variation for speckles.
    int disp12_max_diff     = 1;    // Left-right consistency tolerance. -1 disables it.
    int pre_filter_cap      = 63;   // X-Sobel prefilter clamp.

    // --- Disparity-stage post-processing filters (cv::ximgproc) ---
    // Edge-preserving refinement and hole filling in the disparity domain. These
    // filters belong to the backend because they are coupled to the matcher, and
    // are separate from the depth-map filters in cndcam_depthfilter. Experimental options:
    //   "none" | "wls" (WLS = FGS + left-right confidence, one extra right match)
    std::string disp_filter = "none";
    double wls_lambda = 8000.0;     // WLS smoothing strength; larger values produce smoother results.
    double wls_sigma  = 1.5;        // WLS edge (color) sensitivity.
    // WLS-only confidence masking in [0, 1]. When greater than zero, pixels with
    // confidence below conf_threshold become invalid (0). Lower completeness but
    // higher accuracy, intended for measurement/evaluation. 0 disables it.
    double conf_threshold = 0.0;

    // Crop the invalid left disparity band. Left-reference SGBM always leaves
    // min_disparity + num_disparities pixels invalid on the left. When true, crop
    // that width from color/depth and adjust cx, removing the black band and
    // reducing output width. This tracks num_disparities automatically.
    bool crop = false;

    // --- AI depth (NSDNet TensorRT) backend parameters ---
    // Used only by the "nsdnet" backend; other backends ignore them.
    // Print a per-stage timing summary (convert / pack / infer / depth) every 60
    // frames. Off by default. The stages are what a zero-copy rewrite would
    // remove one at a time, so this is what says which one is worth removing --
    // note `infer` covers the host-to-device upload, the engine, and the
    // device-to-host readback together, because the TensorRT wrapper
    // synchronizes on the stream before returning.
    bool   stage_timing = false;
    // Path to the serialized TensorRT engine (.engine). Required for the nsdnet backend.
    std::string model_path = "";
    // Optional raw FP32 tensor data in engine input order. When set, NSDNet
    // reuses these bytes for every inference instead of packing the image pair.
    std::string model_input_bin = "";
    // Export the raw NSDNet float disparity in Frame for visualization.
    bool model_disparity_output = true;
    // Channel order fed to the network. true feeds RGB, false feeds BGR. The
    // rectified input is treated as BGR internally, matching the SGBM backend.
    //
    // Defaults to RGB, which is what the vendor's nsdnetv1 engines actually
    // expect. This was measured, not inferred: their reference preprocessing
    // dumps (*_model_in_left.byte, from the vendor drop) are planar CHW RGB and
    // match the source PNG with zero difference, and feeding RGB reproduces
    // their golden disparity bit-exactly (EPE 0.0000 px) while BGR yields
    // EPE 3.89 px and gets 98% of the far field (disparity < 4 px) wrong.
    // An earlier default of BGR was reasoned from the reference pipeline's
    // colour conversion setting; the measurement overrides that.
    bool   model_input_rgb = true;
    // How the rectified image is fitted to the model input size. true letterboxes
    // (uniform scale, top-left anchor, zero padding) as the reference pipeline
    // does; false stretches to fill the input tensor. Letterboxing a
    // 1280x720 frame into a 960x544 tensor yields 960x540 of content plus 4 padded
    // rows, and the disparity map is cropped back to that region.
    bool   model_letterbox = true;
    // Normalization. When false, MINMAX is used: value = pixel / 255 -> [0,1],
    // matching the reference pipeline's default. When true, mean/std is
    // applied after the /255 scaling: value = (pixel/255 - mean) / std.
    // On by default at mean 0 / std 1, which the model's owner gives as its
    // training normalisation; that input is bit-identical to MINMAX.
    bool   model_mean_std_en = true;
    double model_mean[3] = {0.0, 0.0, 0.0};  // Per-channel mean in model channel order.
    double model_std[3]  = {1.0, 1.0, 1.0};  // Per-channel std in model channel order.

    // NSDNet result resolution, independent of rectified input/model size.
    // Both zero preserve input-sized results; otherwise both must be positive.
    // Color, metric depth and confidence stay aligned. Raw
    // disparity remains in model pixels at its native, unpadded resolution.
    // Other stereo backends may ignore these NSDNet-specific options.
    int output_width = 0;
    int output_height = 0;
    // Publish a device snapshot of raw disparity from calcCuda() in place of a host download.
    bool model_cuda_disparity_output = false;
    // NSDNet confidence cutoff. Zero disables the per-pixel cutoff.
    float model_confidence_threshold = 0.5f;
};

} // namespace cndcam
