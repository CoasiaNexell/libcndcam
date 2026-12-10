// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "cndcam/image_buffer.hpp"
#include "cndcam/types.hpp"   // MemoryItem

#include <opencv2/core.hpp>

#include <memory>
#include <vector>

namespace cndcam {
namespace detail {

class CudaRectifyBackend {
public:
    virtual ~CudaRectifyBackend() = default;
    virtual bool ready() const = 0;
    virtual bool rectify(const cv::Mat& left, const cv::Mat& right,
                         cv::Mat* host_left, cv::Mat* host_right) = 0;
    // Same remap, but the input is already on the device -- a frame the
    // capture produced there. Skips the upload the overload above has to do.
    virtual bool rectifyDevice(const CudaImageBuffer& left,
                               const CudaImageBuffer& right) = 0;
    virtual CudaImageBuffer leftOutput(PixelFormat format) const = 0;
    virtual CudaImageBuffer rightOutput(PixelFormat format) const = 0;
    virtual std::shared_ptr<void> outputLease() const = 0;
    virtual std::vector<MemoryItem> memoryUsage() const = 0;
};

std::unique_ptr<CudaRectifyBackend> createCudaRectifyBackend(
    const cv::Mat& map1x, const cv::Mat& map1y,
    const cv::Mat& map2x, const cv::Mat& map2y);

} // namespace detail
} // namespace cndcam
