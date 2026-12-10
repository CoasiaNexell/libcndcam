// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Internal-only helper, independent from the matching file in cndcam_depthcam.
// Internal headers are not shared across packages.
#include "cndcam/types.hpp"
#include <opencv2/core.hpp>
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
#include <opencv2/core/cuda.hpp>
#endif
#include <memory>
#include <utility>

namespace cndcam {
namespace detail {
// Package-scoped so the same type names in cndcam_depthcam and cndcam_calcdepth
// mangle differently. Without it both .so files export
// _Sp_counted_ptr_inplace<detail::MatPair>::_M_dispose as one weak symbol,
// the loader binds every holder to whichever library loaded first, and a
// Frame from one package is destroyed with the other's layout.
inline namespace calcdepth {

struct MatPair {
    cv::Mat color;
    cv::Mat depth;
    cv::Mat confidence;   // Optional GRAY8 confidence map. If empty, Frame.confidence also stays empty.
    cv::Mat disparity;
};

#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
struct CudaFramePair {
    std::shared_ptr<void> storage; // Optional lease on reusable output storage.
    std::shared_ptr<void> input_storage; // Borrowed color remains immutable.
    cv::cuda::GpuMat color;
    cv::cuda::GpuMat depth;
    cv::cuda::GpuMat confidence;
    cv::Mat disparity;
};

inline void wrapCudaFrame(Frame& f, cv::cuda::GpuMat color,
                          cv::cuda::GpuMat depth,
                          cv::cuda::GpuMat confidence,
                          cv::Mat disparity = {}, std::shared_ptr<void> storage = {},
                          std::shared_ptr<void> input_storage = {}) {
    auto p = std::make_shared<CudaFramePair>();
    p->storage = std::move(storage);
    p->input_storage = std::move(input_storage);
    p->color = std::move(color);
    p->depth = std::move(depth);
    p->confidence = std::move(confidence);
    p->disparity = std::move(disparity);
    f.holder = p;
    f.cuda_disparity = {};
    f.disparity_baseline_m = 0.0;
    f.color = {};
    f.depth = {};
    f.confidence = {};
    f.disparity = p->disparity.empty() ? ImageBuffer{} : ImageBuffer{
        p->disparity.data, p->disparity.cols, p->disparity.rows,
        static_cast<int>(p->disparity.step), PixelFormat::DISPARITY_F32};
    if (!p->color.empty())
        f.cuda_color = {p->color.data, p->color.cols, p->color.rows,
                        static_cast<int>(p->color.step), PixelFormat::BGR8, 0};
    if (!p->depth.empty())
        f.cuda_depth = {p->depth.data, p->depth.cols, p->depth.rows,
                        static_cast<int>(p->depth.step), PixelFormat::Z16, 0};
}
#endif

inline void wrapFrame(Frame& f,
                      cv::Mat color, PixelFormat color_fmt,
                      cv::Mat depth, PixelFormat depth_fmt,
                      cv::Mat confidence = cv::Mat(),
                      PixelFormat conf_fmt = PixelFormat::GRAY8,
                      cv::Mat disparity = cv::Mat()) {
    auto p = std::make_shared<MatPair>();
    p->color      = std::move(color);
    p->depth      = std::move(depth);
    p->confidence = std::move(confidence);
    p->disparity = std::move(disparity);
    f.holder = p;
    f.cuda_disparity = {};
    f.disparity_baseline_m = 0.0;

    if (!p->color.empty()) {
        f.color = { p->color.data, p->color.cols, p->color.rows,
                    static_cast<int>(p->color.step), color_fmt };
    } else {
        f.color = ImageBuffer{};
    }
    if (!p->depth.empty()) {
        f.depth = { p->depth.data, p->depth.cols, p->depth.rows,
                    static_cast<int>(p->depth.step), depth_fmt };
    } else {
        f.depth = ImageBuffer{};
    }
    if (!p->confidence.empty()) {
        f.confidence = { p->confidence.data, p->confidence.cols, p->confidence.rows,
                         static_cast<int>(p->confidence.step), conf_fmt };
    } else {
        f.confidence = ImageBuffer{};
    }
    f.disparity = p->disparity.empty() ? ImageBuffer{} : ImageBuffer{
        p->disparity.data, p->disparity.cols, p->disparity.rows,
        static_cast<int>(p->disparity.step), PixelFormat::DISPARITY_F32};
}

} // inline namespace calcdepth
} // namespace detail
} // namespace cndcam
