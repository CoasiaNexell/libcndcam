// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/icalc_depth.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/ximgproc/disparity_filter.hpp>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>

namespace cndcam {

// Temporary stereo depth backend based on SGBM (Semi-Global Block Matching).
//
// Rectified left/right images -> disparity via cv::StereoSGBM -> depth (Z = fx*baseline / disparity).
// This exists to run the real pipeline until an AI depth model ("external") is integrated.
//
// Input assumption: left/right frames have already been rectified by cndcam_rectify or similar.
// For metric depth, open() must receive calibrated values for fx (left_intrinsics.fx) and baseline_m.
//
// Where it matches is fixed by the build:
//   CPU  - cv::StereoSGBM (+ optional WLS) on host images. Every build without
//          CNDCAM_SGBM_CUDA, and a CUDA build on a machine with no CUDA device.
//   CUDA - cv::cuda::StereoSGM, a build with CNDCAM_SGBM_CUDA (CNDCAM_WITH_CUDA +
//          OpenCV cudastereo). Device input (calcCuda / calcCudaWithLease)
//          leaves the result on the device (Frame::cuda_depth, cuda_color,
//          cuda_disparity); host input (calc) is uploaded, matched on the GPU
//          and returned on the host like the CPU path, so host callers keep working.
// Frame::depth_compute says which one produced a frame.
namespace detail { class SgbmCuda; }

class SgbmStereoBackend final : public ICalcDepth, public ICudaInputLease {
public:
    bool open(const StereoParams& params = {}) override;
    Status lastStatus() const override { return last_status_; }
    void close() override;
    bool isOpen() const override;
    // Matching runs on luma; toGray() would undo any colour we were handed.
    PixelFormat preferredInputFormat() const override { return PixelFormat::GRAY8; }

    bool calc(const ImageBuffer& left, const ImageBuffer& right, Frame& out) override;
    // True once open() has picked the CUDA path.
    bool supportsCudaInput() const override { return use_cuda_; }
    // A host pair stays a host pair: StereoPipeline rectifies it on the host
    // and calls calc(), which returns host depth even on the CUDA path.
    bool deviceOutputForHostInput() const override { return false; }
    bool calcCuda(const CudaImageBuffer& left, const CudaImageBuffer& right, Frame& out) override;
    bool calcCudaWithLease(const CudaImageBuffer& left, const CudaImageBuffer& right,
                           const std::shared_ptr<void>& lease, Frame& out) override;
    Intrinsics intrinsics() const override;
    void setThermalCompensation(double focal_scale, double disparity_shift_px) override;
    SgbmStereoBackend();
    ~SgbmStereoBackend() override;
    void setFilterParams(const StereoParams& params) override;  // Reconfigure filters at runtime

private:
    bool openImpl(const StereoParams& params);
    bool calcImpl(const ImageBuffer& left, const ImageBuffer& right, Frame& out);
    // Width of the invalid left band at full resolution for a compute scale sx,
    // clamped to the image; 0 when crop is off. Shared by both paths.
    int cropColumns(double sx, int full_width) const;
    bool       use_cuda_   = false;
    std::unique_ptr<detail::SgbmCuda> cuda_;
    Status last_status_ = Status::Ok();
    bool       is_open_    = false;
    int        width_      = 1280;
    int        height_     = 720;
    double     baseline_m_ = 0.06;
    double     downscale_  = 1.0;   // Compute downscale factor in (0,1], 1.0 = full resolution
    int        nd_         = 128;   // Actual num_disparities used, also for left invalid-band cropping
    int        min_disp_   = 0;
    bool       crop_       = false; // Crop the invalid disparity band on the left edge
    Intrinsics intr_;
    cv::Ptr<cv::StereoSGBM> sgbm_;

    // Optional post-processing at the disparity stage; it stays in this backend because it is matcher-coupled.
    enum class DispFilter { None, WLS };
    DispFilter                                disp_filter_ = DispFilter::None;
    double                                    conf_threshold_ = 0.0;  // WLS confidence masking in [0,1], 0 = off
    cv::Ptr<cv::StereoMatcher>                right_matcher_;         // Right matcher for WLS left-right consistency
    cv::Ptr<cv::ximgproc::DisparityWLSFilter> wls_;

    // Guard runtime filter updates between calc() on the worker thread and setFilterParams() from callbacks.
    // Matcher pointers are created once in open() and then remain immutable; only scalar filter controls need protection.
    std::mutex filter_mtx_;

    std::atomic<double> thermal_focal_scale_{1.0};
    std::atomic<double> thermal_dd_px_{0.0};
    uint64_t   seq_ = 0;
};

} // namespace cndcam
