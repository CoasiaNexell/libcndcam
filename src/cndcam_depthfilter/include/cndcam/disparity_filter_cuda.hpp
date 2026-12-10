// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Device versions of the disparity filters in disparity_filter.hpp.
//
// Same names, parameters and results as the host functions: integer-valued
// steps (masks, hole runs, block picks) match exactly, floating-point results
// within a few float ulps (summation order differs). The host versions are the
// reference; tests/test_disparity_filter_cuda checks the two against each
// other.
//
// Maps are cv::cuda::GpuMat of the same types as on the host (disparity
// CV_32FC1 px, depth CV_16UC1). Work is queued on
// `stream`; nothing is synchronised, so read results after the stream (or
// the default stream) has completed.
//
// A library built without CUDA (CNDCAM_WITH_CUDA=OFF) still has these
// functions; they return NotSupported. available() tells the two apart at run
// time, and also returns false when no CUDA device is present.
#include "cndcam/disparity_filter.hpp"

#include <opencv2/core/cuda.hpp>

#include <memory>
#include <string>

namespace cndcam::depthfilter::cuda {

bool available();

Status toDisparity(const cv::cuda::GpuMat& depth, double depth_scale, const DispScale& scale,
                   cv::cuda::GpuMat& disparity, cv::cuda::Stream& stream = cv::cuda::Stream::Null());
Status toDepth(const cv::cuda::GpuMat& disparity, const DispScale& scale, double depth_scale,
               cv::cuda::GpuMat& depth, cv::cuda::Stream& stream = cv::cuda::Stream::Null());

Status holeFill(cv::cuda::GpuMat& disparity, const HoleFillParams& params = {},
                cv::cuda::Stream& stream = cv::cuda::Stream::Null());
Status decimate(const cv::cuda::GpuMat& disparity, int factor, cv::cuda::GpuMat& out,
                cv::cuda::Stream& stream = cv::cuda::Stream::Null());
Status threshold(cv::cuda::GpuMat& disparity, const DispScale& scale, double min_m, double max_m,
                 cv::cuda::Stream& stream = cv::cuda::Stream::Null());
Status edgePreserving(cv::cuda::GpuMat& disparity, const EdgePreservingParams& params = {},
                      cv::cuda::Stream& stream = cv::cuda::Stream::Null());
Status subsample(const cv::cuda::GpuMat& disparity, int factor, cv::cuda::GpuMat& small,
                 cv::cuda::Stream& stream = cv::cuda::Stream::Null());
Status applySubsampled(cv::cuda::GpuMat& disparity, const cv::cuda::GpuMat& small, int factor,
                       const ApplySubsampledParams& params = {},
                       cv::cuda::Stream& stream = cv::cuda::Stream::Null());

// Device twin of depthfilter::TemporalFilter, with its history in device
// memory.
class TemporalFilter {
public:
    explicit TemporalFilter(const TemporalParams& params = {});
    ~TemporalFilter();
    TemporalFilter(TemporalFilter&&) noexcept;
    TemporalFilter& operator=(TemporalFilter&&) noexcept;
    TemporalFilter(const TemporalFilter&) = delete;
    TemporalFilter& operator=(const TemporalFilter&) = delete;

    Status process(cv::cuda::GpuMat& disparity, cv::cuda::Stream& stream = cv::cuda::Stream::Null());
    void reset();
    Status setParams(const TemporalParams& params);
    TemporalParams params() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cndcam::depthfilter::cuda
