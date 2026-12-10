// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/disparity_filter.hpp"

#include "param_checks.hpp"

#include <cmath>
#include <cstdint>

namespace cndcam::depthfilter {

Status toDisparity(const cv::Mat& depth, double depth_scale, const DispScale& scale,
                   cv::Mat& disparity) {
    if (depth.empty() || depth.type() != CV_16UC1)
        return Status::Error(StatusCode::InvalidParam, "toDisparity: depth must be a non-empty CV_16UC1");
    if (Status st = detail::checkConvert(depth_scale, scale, "toDisparity"); !st) return st;

    // d = fB / Z, with Z in mm = raw * depth_scale * 1000.
    const double k = scale.fb_px_mm / (depth_scale * 1000.0);
    cv::Mat out(depth.size(), CV_32FC1);
    for (int y = 0; y < depth.rows; ++y) {
        const uint16_t* z = depth.ptr<uint16_t>(y);
        float* d = out.ptr<float>(y);
        for (int x = 0; x < depth.cols; ++x)
            d[x] = z[x] ? static_cast<float>(k / z[x]) : 0.0f;
    }
    disparity = out;
    return Status::Ok();
}

Status toDepth(const cv::Mat& disparity, const DispScale& scale, double depth_scale,
               cv::Mat& depth) {
    if (disparity.empty() || disparity.type() != CV_32FC1)
        return Status::Error(StatusCode::InvalidParam, "toDepth: disparity must be a non-empty CV_32FC1");
    if (Status st = detail::checkConvert(depth_scale, scale, "toDepth"); !st) return st;

    // raw = Z / (depth_scale * 1000) = fB / (d * depth_scale * 1000).
    const double k = scale.fb_px_mm / (depth_scale * 1000.0);
    cv::Mat out(disparity.size(), CV_16UC1);
    for (int y = 0; y < disparity.rows; ++y) {
        const float* d = disparity.ptr<float>(y);
        uint16_t* z = out.ptr<uint16_t>(y);
        for (int x = 0; x < disparity.cols; ++x) {
            const float v = d[x];
            uint16_t r = 0;
            if (v > 0.0f) {   // false for NaN as well
                const double raw = std::floor(k / v + 0.5);
                if (raw >= 1.0 && raw <= 65535.0) r = static_cast<uint16_t>(raw);
            }
            z[x] = r;
        }
    }
    depth = out;
    return Status::Ok();
}

} // namespace cndcam::depthfilter
