// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "cndcam/types.hpp"
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace cndcam {
namespace nsdnet {

inline bool validOutputSize(int width, int height) {
    return (width == 0 && height == 0) || (width > 0 && height > 0);
}

// Called only after validOutputSize(). Zero means preserve the input geometry.
inline cv::Size outputSize(cv::Size input, int width, int height) {
    return width > 0 ? cv::Size(width, height) : input;
}

inline Intrinsics outputIntrinsics(const Intrinsics& input, cv::Size source, cv::Size target) {
    Intrinsics out = input;
    out.width = target.width;
    out.height = target.height;
    if (source != target) {
        const double sx = static_cast<double>(target.width) / source.width;
        const double sy = static_cast<double>(target.height) / source.height;
        out.fx *= sx; out.fy *= sy;
        // OpenCV resize maps pixel centers, not pixel corners.
        out.cx = (input.cx + 0.5) * sx - 0.5;
        out.cy = (input.cy + 0.5) * sy - 0.5;
    }
    return out;
}

// Resize metric depth/confidence without interpolating invalid zeros or units.
inline cv::Mat resizeMetricPlane(const cv::Mat& input, cv::Rect valid, cv::Size target) {
    if (input.empty()) return {};
    cv::Mat out;
    if (valid.size() == target) out = input(valid).clone();
    else cv::resize(input(valid), out, target, 0, 0, cv::INTER_NEAREST);
    return out;
}

} // namespace nsdnet
} // namespace cndcam
