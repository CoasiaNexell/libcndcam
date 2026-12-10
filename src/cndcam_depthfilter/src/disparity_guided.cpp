// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Edge-preserving diffusion. Behaviour notes are in disparity_filter.hpp.
#include "cndcam/disparity_filter.hpp"

#include "param_checks.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>

namespace cndcam::depthfilter {

namespace {

inline bool isValid(float v) { return v > 0.0f && std::isfinite(v); }

Status checkDisparity(const cv::Mat& d, const char* fn) {
    return detail::checkDisparityShape(d.empty(), d.type(), fn);
}

void zeroInvalid(cv::Mat& d) {
    for (int y = 0; y < d.rows; ++y) {
        float* p = d.ptr<float>(y);
        for (int x = 0; x < d.cols; ++x)
            if (!isValid(p[x])) p[x] = 0.0f;
    }
}

} // namespace

Status edgePreserving(cv::Mat& disparity, const EdgePreservingParams& p) {
    if (Status st = checkDisparity(disparity, "edgePreserving"); !st) return st;
    if (Status st = detail::checkEdgePreserving(p); !st) return st;

    zeroInvalid(disparity);
    const float inv_s2 = 1.0f / (p.sigma_px * p.sigma_px);
    const int rows = disparity.rows, cols = disparity.cols;
    cv::Mat prev;
    for (int it = 0; it < p.iterations; ++it) {
        disparity.copyTo(prev);
        for (int y = 0; y < rows; ++y) {
            const float* c = prev.ptr<float>(y);
            const float* up = y > 0 ? prev.ptr<float>(y - 1) : nullptr;
            const float* dn = y + 1 < rows ? prev.ptr<float>(y + 1) : nullptr;
            float* out = disparity.ptr<float>(y);
            for (int x = 0; x < cols; ++x) {
                const float v = c[x];
                if (v == 0.0f) continue;
                float flow = 0.0f;
                auto pull = [&](float n) {
                    if (n == 0.0f) return;
                    const float diff = n - v;
                    flow += std::exp(-diff * diff * inv_s2) * diff;
                };
                if (x > 0) pull(c[x - 1]);
                if (x + 1 < cols) pull(c[x + 1]);
                if (up) pull(up[x]);
                if (dn) pull(dn[x]);
                out[x] = v + p.lambda * flow;
            }
        }
    }
    return Status::Ok();
}

} // namespace cndcam::depthfilter
