// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Reduced-resolution processing (subsample / applySubsampled) and the
// temporal filter. Behaviour notes are in disparity_filter.hpp.
#include "cndcam/disparity_filter.hpp"

#include "param_checks.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace cndcam::depthfilter {

namespace {

inline bool isValid(float v) { return v > 0.0f && std::isfinite(v); }

Status checkDisparity(const cv::Mat& d, const char* fn) {
    return detail::checkDisparityShape(d.empty(), d.type(), fn);
}

} // namespace

// ------------------------------------------------------------- subsample --

Status subsample(const cv::Mat& disparity, int factor, cv::Mat& small) {
    if (Status st = checkDisparity(disparity, "subsample"); !st) return st;
    if (Status st = detail::checkSubsampleFactor(factor, "subsample"); !st) return st;
    const int sw = (disparity.cols + factor - 1) / factor;
    const int sh = (disparity.rows + factor - 1) / factor;
    cv::Mat out(sh, sw, CV_32FC1);
    std::vector<float> block;
    block.reserve(static_cast<size_t>(factor) * factor);
    for (int by = 0; by < sh; ++by) {
        const int y0 = by * factor, y1 = std::min(y0 + factor, disparity.rows);
        float* dst = out.ptr<float>(by);
        for (int bx = 0; bx < sw; ++bx) {
            const int x0 = bx * factor, x1 = std::min(x0 + factor, disparity.cols);
            block.clear();
            for (int y = y0; y < y1; ++y) {
                const float* src = disparity.ptr<float>(y);
                for (int x = x0; x < x1; ++x)
                    if (isValid(src[x])) block.push_back(src[x]);
            }
            if (block.empty()) { dst[bx] = 0.0f; continue; }
            // Upper median for an even count: a value that occurs in the block.
            auto mid = block.begin() + block.size() / 2;
            std::nth_element(block.begin(), mid, block.end());
            dst[bx] = *mid;
        }
    }
    small = out;
    return Status::Ok();
}

Status applySubsampled(cv::Mat& disparity, const cv::Mat& small, int factor,
                       const ApplySubsampledParams& p) {
    if (Status st = checkDisparity(disparity, "applySubsampled"); !st) return st;
    if (Status st = checkDisparity(small, "applySubsampled"); !st) return st;
    if (Status st = detail::checkApplySubsampled(disparity.cols, disparity.rows, small.cols, small.rows,
                                                 factor, p); !st)
        return st;

    const float inv = 1.0f / static_cast<float>(factor);
    const int sw = small.cols, sh = small.rows;
    for (int y = 0; y < disparity.rows; ++y) {
        // Position in small-map coordinates, block centres at integers.
        const float fy = (y + 0.5f) * inv - 0.5f;
        const int y0 = static_cast<int>(std::floor(fy));
        const float wy = fy - y0;
        float* d = disparity.ptr<float>(y);
        for (int x = 0; x < disparity.cols; ++x) {
            const float fx = (x + 0.5f) * inv - 0.5f;
            const int x0 = static_cast<int>(std::floor(fx));
            const float wx = fx - x0;
            // Bilinear over the valid corners only; clamp at the border.
            float acc = 0.0f, wsum = 0.0f;
            for (int j = 0; j < 2; ++j) {
                const int yy = std::clamp(y0 + j, 0, sh - 1);
                const float wyj = j ? wy : 1.0f - wy;
                const float* s = small.ptr<float>(yy);
                for (int i = 0; i < 2; ++i) {
                    const int xx = std::clamp(x0 + i, 0, sw - 1);
                    const float w = wyj * (i ? wx : 1.0f - wx);
                    const float v = s[xx];
                    if (w > 0.0f && isValid(v)) { acc += w * v; wsum += w; }
                }
            }
            if (wsum <= 0.0f) {
                if (!isValid(d[x])) d[x] = 0.0f;
                continue;
            }
            const float up = acc / wsum;
            if (isValid(d[x])) {
                if (std::fabs(d[x] - up) < p.threshold_px) d[x] = up;
            } else {
                d[x] = p.fill_holes ? up : 0.0f;
            }
        }
    }
    return Status::Ok();
}

// -------------------------------------------------------------- temporal --

struct TemporalFilter::Impl {
    TemporalParams params;
    Status param_status;
    cv::Mat prev;                  // CV_32FC1, last output; 0 = no history.
    std::vector<uint8_t> missed;   // Consecutive frames each pixel has been held.
};

TemporalFilter::TemporalFilter(const TemporalParams& params) : impl_(std::make_unique<Impl>()) {
    impl_->params = params;
    impl_->param_status = detail::checkTemporal(params);
}

TemporalFilter::~TemporalFilter() = default;
TemporalFilter::TemporalFilter(TemporalFilter&&) noexcept = default;
TemporalFilter& TemporalFilter::operator=(TemporalFilter&&) noexcept = default;

void TemporalFilter::reset() {
    impl_->prev.release();
    impl_->missed.clear();
}

Status TemporalFilter::setParams(const TemporalParams& params) {
    if (Status st = detail::checkTemporal(params); !st) return st;
    impl_->params = params;
    impl_->param_status = Status::Ok();
    return Status::Ok();
}

TemporalParams TemporalFilter::params() const { return impl_->params; }

Status TemporalFilter::process(cv::Mat& disparity) {
    if (!impl_->param_status) return impl_->param_status;
    if (Status st = checkDisparity(disparity, "TemporalFilter::process"); !st) return st;

    Impl& s = *impl_;
    if (s.prev.size() != disparity.size()) {
        s.prev = cv::Mat::zeros(disparity.size(), CV_32FC1);
        s.missed.assign(disparity.total(), 0);
    }
    const float a = s.params.alpha;
    const float reset = s.params.reset_threshold_px;
    const int persist = s.params.hole_persist_frames;
    for (int y = 0; y < disparity.rows; ++y) {
        float* d = disparity.ptr<float>(y);
        float* prev = s.prev.ptr<float>(y);
        uint8_t* miss = s.missed.data() + static_cast<size_t>(y) * disparity.cols;
        for (int x = 0; x < disparity.cols; ++x) {
            const float cur = d[x];
            if (isValid(cur)) {
                float out = cur;
                if (prev[x] > 0.0f && std::fabs(cur - prev[x]) < reset)
                    out = a * cur + (1.0f - a) * prev[x];
                d[x] = out;
                prev[x] = out;
                miss[x] = 0;
            } else if (prev[x] > 0.0f && miss[x] < persist) {
                d[x] = prev[x];
                ++miss[x];
            } else {
                d[x] = 0.0f;
                prev[x] = 0.0f;
                miss[x] = 0;
            }
        }
    }
    return Status::Ok();
}

} // namespace cndcam::depthfilter
