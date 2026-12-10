// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Stateless disparity filters: hole filling, decimation, range threshold. Behaviour notes for each are in disparity_filter.hpp.
#include "cndcam/disparity_filter.hpp"

#include "param_checks.hpp"

#include <cmath>
#include <string>

namespace cndcam::depthfilter {

namespace {

Status checkDisparity(const cv::Mat& d, const char* fn) {
    return detail::checkDisparityShape(d.empty(), d.type(), fn);
}

inline bool isValid(float v) { return v > 0.0f && std::isfinite(v); }

// Sets every invalid pixel to exactly 0.
void sanitize(cv::Mat& d) {
    for (int y = 0; y < d.rows; ++y) {
        float* p = d.ptr<float>(y);
        for (int x = 0; x < d.cols; ++x)
            if (!isValid(p[x])) p[x] = 0.0f;
    }
}

// One line of holeFill: `n` samples `step` floats apart. A run of holes with
// a valid sample at both ends and at most max_width long (0: any) is filled:
// a ramp between the ends when they differ by at most max_diff, else the
// farther (smaller) end. Runs touching either end of the line stay.
void fillHoleLine(float* d, int n, std::ptrdiff_t step, float max_diff, int max_width) {
    int i = 0;
    while (i < n) {
        if (d[i * step] != 0.0f) { ++i; continue; }
        const int start = i;
        while (i < n && d[i * step] == 0.0f) ++i;
        if (start == 0 || i == n) continue;
        const int width = i - start;
        if (max_width > 0 && width > max_width) continue;
        const float a = d[(start - 1) * step], b = d[i * step];
        if (std::fabs(a - b) <= max_diff) {
            const float span = static_cast<float>(width + 1);
            for (int k = 1; k <= width; ++k)
                d[(start + k - 1) * step] = a + (b - a) * (static_cast<float>(k) / span);
        } else {
            const float far = a < b ? a : b;
            for (int k = start; k < i; ++k) d[k * step] = far;
        }
    }
}

} // namespace

Status holeFill(cv::Mat& disparity, const HoleFillParams& p) {
    if (Status st = checkDisparity(disparity, "holeFill"); !st) return st;
    if (Status st = detail::checkHoleFill(p); !st) return st;

    sanitize(disparity);
    // Rows first, then columns over what the rows left. The CUDA version
    // (holeFillLineKernel) is the same loop, line for line.
    const std::ptrdiff_t step = static_cast<std::ptrdiff_t>(disparity.step / sizeof(float));
    for (int y = 0; y < disparity.rows; ++y)
        fillHoleLine(disparity.ptr<float>(y), disparity.cols, 1, p.max_diff_px, p.max_width);
    for (int x = 0; x < disparity.cols; ++x)
        fillHoleLine(disparity.ptr<float>(0) + x, disparity.rows, step, p.max_diff_px, p.max_width);
    return Status::Ok();
}

Status decimate(const cv::Mat& disparity, int factor, cv::Mat& out) {
    if (Status st = checkDisparity(disparity, "decimate"); !st) return st;
    if (Status st = detail::checkDecimate(disparity.cols, disparity.rows, factor); !st) return st;
    if (factor == 1) {
        out = disparity.clone();
        return Status::Ok();
    }
    const int ow = (disparity.cols / factor) & ~3;
    const int oh = (disparity.rows / factor) & ~3;

    cv::Mat result(oh, ow, CV_32FC1);
    const int off = factor / 2;
    for (int y = 0; y < oh; ++y) {
        const float* src = disparity.ptr<float>(y * factor + off);
        float* dst = result.ptr<float>(y);
        for (int x = 0; x < ow; ++x) {
            const float v = src[x * factor + off];
            dst[x] = isValid(v) ? v : 0.0f;
        }
    }
    out = result;
    return Status::Ok();
}

Status threshold(cv::Mat& disparity, const DispScale& scale, double min_m, double max_m) {
    if (Status st = checkDisparity(disparity, "threshold"); !st) return st;
    if (Status st = detail::checkThreshold(scale, min_m, max_m); !st) return st;

    // Z in [min, max] <=> d in [fB / max, fB / min].
    double d_lo = 0.0, d_hi = 0.0;
    detail::thresholdBand(scale, min_m, max_m, d_lo, d_hi);
    sanitize(disparity);
    for (int y = 0; y < disparity.rows; ++y) {
        float* d = disparity.ptr<float>(y);
        for (int x = 0; x < disparity.cols; ++x) {
            const double v = d[x];
            if (v == 0.0) continue;
            if ((d_lo > 0.0 && v < d_lo) || (d_hi > 0.0 && v > d_hi)) d[x] = 0.0f;
        }
    }
    return Status::Ok();
}

} // namespace cndcam::depthfilter
