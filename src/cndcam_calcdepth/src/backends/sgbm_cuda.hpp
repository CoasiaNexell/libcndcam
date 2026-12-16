// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// The SGBM backend's CUDA path: cv::cuda::StereoSGM plus one kernel for depth,
// disparity, confidence and the left-band crop. Compiled only with
// CNDCAM_SGBM_CUDA (CNDCAM_WITH_CUDA and OpenCV cudastereo); without it,
// available() is false and open() refuses, so the backend stays on the CPU.
#include "cndcam/types.hpp"

#include <memory>
#include <string>

namespace cndcam {
namespace detail {

// What the CUDA matcher is built with, already mapped from StereoParams.
struct SgbmCudaConfig {
    int min_disparity = 0;
    int num_disparities = 128;   // 64, 128 or 256
    int p1 = 10;
    int p2 = 120;
    int uniqueness_ratio = 10;
    int disp12_max_diff = 1;
    bool eight_paths = false;    // MODE_HH instead of MODE_HH4
    double downscale = 1.0;      // compute scale in (0, 1]
};

// One frame's geometry, from the backend's shared settings.
struct SgbmCudaFrameParams {
    double fxb_mm = 0.0;         // (fx * focal_scale * sx) * baseline, at the compute scale
    double sx = 1.0;             // compute width / full width
    int crop_x = 0;              // columns cut from the left at full resolution
    double dd_compute_px = 0.0;  // disparity shift at compute scale (dd_full_px * sx)
};

class SgbmCuda {
public:
    SgbmCuda();
    ~SgbmCuda();
    SgbmCuda(const SgbmCuda&) = delete;
    SgbmCuda& operator=(const SgbmCuda&) = delete;

    // This build has the path and a CUDA device is present.
    static bool available();

    bool open(const SgbmCudaConfig& config, std::string& why);
    // The compute scale a w x h input runs at (cols ratio), for the caller's crop math.
    double computeScale(int width, int height) const;
    // Rectified device pair (BGR8, RGB8 or GRAY8) to a device Frame: depth (Z16,
    // mm), confidence (GRAY8, 255 valid), colour (BGR8, the left image) and
    // disparity (F32, compute-scale pixels) at full resolution minus the crop.
    // `lease` keeps the caller's left image alive when the colour borrows it.
    bool compute(const CudaImageBuffer& left, const CudaImageBuffer& right,
                 const std::shared_ptr<void>& lease, const SgbmCudaFrameParams& fp,
                 Frame& out, std::string& why);
    // The same for a host pair: uploaded, matched on the GPU and returned on
    // the host (Frame::color, depth, confidence, disparity), as the CPU path does.
    bool computeHost(const ImageBuffer& left, const ImageBuffer& right,
                     const SgbmCudaFrameParams& fp, Frame& out, std::string& why);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#if defined(CNDCAM_SGBM_CUDA)
// sgbm_cuda.cu: disparity (CV_16S, 4 fractional bits, compute size dw x dh) to
// the full-size outputs (ow x oh = full width minus crop_x), nearest sampled.
bool launchSgbmDepthKernel(const void* disp, size_t disp_step, int dw, int dh,
                           void* depth, size_t depth_step,
                           void* disparity, size_t disparity_step,
                           void* conf, size_t conf_step,
                           int ow, int oh, int full_w, int full_h, int crop_x,
                           double fxb_mm, double sx, void* stream,
                           double dd_compute_px = 0.0);
#endif

} // namespace detail
} // namespace cndcam
