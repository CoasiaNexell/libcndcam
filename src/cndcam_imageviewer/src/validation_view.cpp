// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "validation_view.hpp"

#include <algorithm>
#include <cmath>
#if defined(CNDCAM_HAS_CUDA)
#  include <cuda_runtime.h>
#endif

namespace cndcam {
namespace viewer {
namespace detail {
namespace {

// Drops entries below the 0.5th and above the 99.5th percentile.
std::vector<double> trimOutliers(std::vector<double> v) {
    if (v.size() < 4) return v;
    std::sort(v.begin(), v.end());
    const size_t lo = static_cast<size_t>(v.size() * 0.005);
    size_t hi = static_cast<size_t>(v.size() * 0.995);
    hi = std::min(hi, v.size() - 1);
    if (lo >= hi) return v;
    return std::vector<double>(v.begin() + lo, v.begin() + hi + 1);
}

double rootMeanSquare(const std::vector<double>& v) {
    if (v.empty()) return 0.0;
    double s = 0.0;
    for (double x : v) s += x * x;
    return std::sqrt(s / v.size());
}

// v must be sorted.
double sortedMedian(const std::vector<double>& v) {
    if (v.empty()) return 0.0;
    const size_t n = v.size();
    return (n % 2 == 0) ? (v[n / 2 - 1] + v[n / 2]) / 2.0 : v[n / 2];
}

// Metres at (x, y); 0 when the pixel has no depth.
inline double depthAt(const ImageBuffer& d, int x, int y, double scale) {
    const uint8_t* row = d.data + static_cast<size_t>(y) * d.stride;
    if (d.format == PixelFormat::DEPTH_F32) {
        const double z = reinterpret_cast<const float*>(row)[x];
        return z > 0.0 ? z : 0.0;
    }
    const uint16_t raw = reinterpret_cast<const uint16_t*>(row)[x];
    return raw ? raw * scale : 0.0;
}

}  // namespace

LiveValidation::RoiSetting LiveValidation::roiSetting() const {
    std::lock_guard<std::mutex> lk(roi_mtx_);
    return roi_;
}

void LiveValidation::storeRoi(RoiSetting s) {
    // Half the box, as a fraction: the centre stays this far from each edge.
    const double half = s.pct / 200.0;
    s.cx = std::clamp(s.cx, half, 1.0 - half);
    s.cy = std::clamp(s.cy, half, 1.0 - half);
    bool changed;
    {
        std::lock_guard<std::mutex> lk(roi_mtx_);
        changed = s.pct != roi_.pct || s.cx != roi_.cx || s.cy != roi_.cy;
        roi_ = s;
    }
    if (changed) reset();
}

void LiveValidation::setRoiPercent(int pct) {
    RoiSetting s = roiSetting();
    s.pct = pct;
    storeRoi(s);
}

void LiveValidation::setRoiCenter(double fx, double fy) {
    RoiSetting s = roiSetting();
    s.cx = fx;
    s.cy = fy;
    storeRoi(s);
}

int LiveValidation::roiPercent() const { return roiSetting().pct; }

// The ROI in a w x h frame's pixels: even-sized, at least 4 px a side, held
// inside the frame (validation_tool's computeRoiOfSize). Sized and placed from
// fractions, so a new resolution gets the same ratio and place. The centre
// truncates, so the default 0.5 is w / 2 as before.
bool LiveValidation::roiRectOf(const RoiSetting& s, int w, int h,
                               int& x, int& y, int& rw, int& rh) {
    if (w <= 0 || h <= 0) return false;
    const double ratio = s.pct / 100.0;
    rw = std::max(4, static_cast<int>(std::lround(w * ratio)));
    rh = std::max(4, static_cast<int>(std::lround(h * ratio)));
    rw = std::min(w, (rw / 2) * 2);
    rh = std::min(h, (rh / 2) * 2);
    const int cx = static_cast<int>(w * s.cx);
    const int cy = static_cast<int>(h * s.cy);
    x = std::clamp(cx - rw / 2, 0, std::max(0, w - rw));
    y = std::clamp(cy - rh / 2, 0, std::max(0, h - rh));
    return rw > 0 && rh > 0;
}

bool LiveValidation::roiRect(int w, int h, int& x, int& y, int& rw, int& rh) const {
    return roiRectOf(roiSetting(), w, h, x, y, rw, rh);
}

bool LiveValidation::roiCentred() const {
    const RoiSetting s = roiSetting();
    return s.cx == 0.5 && s.cy == 0.5;
}

LiveValidationResult LiveValidation::result() const {
    if (reset_) return LiveValidationResult{};
    std::lock_guard<std::mutex> lk(mtx_);
    return result_;
}

void LiveValidation::feed(const Frame& f) {
    const double scale = f.intrinsics.depth_scale > 0.0 ? f.intrinsics.depth_scale : 0.001;
    // The producer's depth as delivered: the library applies no filter, so
    // this measures the device or engine itself.
    if (!f.depth.empty()) return feedDepth(f.depth, scale);
#if defined(CNDCAM_HAS_CUDA)
    const CudaImageBuffer& c = f.cuda_depth;
    if (c.empty()) return;
    const bool f32 = c.format == PixelFormat::DEPTH_F32;
    const size_t bpp = f32 ? 4 : 2;
    std::vector<uint8_t> host(static_cast<size_t>(c.width) * c.height * bpp);
    if (cudaMemcpy2D(host.data(), c.width * bpp, c.data, c.stride, c.width * bpp, c.height,
                     cudaMemcpyDeviceToHost) != cudaSuccess)
        return;
    ImageBuffer h;
    h.data = host.data();
    h.width = c.width;
    h.height = c.height;
    h.stride = static_cast<int>(c.width * bpp);
    h.format = c.format;
    feedDepth(h, scale);
#endif
}

void LiveValidation::feedDepth(const ImageBuffer& depth, double scale) {
    if (depth.format != PixelFormat::DEPTH_F32 && depth.format != PixelFormat::Z16) return;
    if (reset_.exchange(false)) {
        std::lock_guard<std::mutex> lk(mtx_);
        result_ = LiveValidationResult{};
        t_w_ = t_h_ = -1;
        t_frames_.clear();
    }

    const RoiSetting roi_set = roiSetting();
    int rx, ry, rw, rh;
    if (!roiRectOf(roi_set, depth.width, depth.height, rx, ry, rw, rh)) return;

    const double gt = gt_m_.load();
    std::vector<float> roi(static_cast<size_t>(rw) * rh, 0.0f);
    std::vector<double> errors;
    errors.reserve(roi.size());
    size_t valid = 0;
    for (int y = 0; y < rh; ++y) {
        for (int x = 0; x < rw; ++x) {
            const double z = depthAt(depth, rx + x, ry + y, scale);
            roi[static_cast<size_t>(y) * rw + x] = static_cast<float>(z);
            if (z <= 0.0) continue;
            ++valid;
            if (gt > 0.0) errors.push_back(z - gt);
        }
    }
    const double fill = static_cast<double>(valid) / roi.size();

    LiveValidationResult r;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        r = result_;
    }
    r.valid = true;
    r.frame_w = depth.width;
    r.frame_h = depth.height;
    r.roi_x = rx; r.roi_y = ry; r.roi_w = rw; r.roi_h = rh;
    r.roi_percent = roi_set.pct;
    r.roi_centred = roi_set.cx == 0.5 && roi_set.cy == 0.5;
    r.fill_rate = fill;
    r.z_accuracy_pct = 0.0;
    r.z_accuracy_mae_pct = 0.0;
    r.spatial_pct = 0.0;
    if (gt > 0.0 && !errors.empty()) {
        const std::vector<double> e = trimOutliers(std::move(errors));
        r.z_accuracy_pct = 100.0 * sortedMedian(e) / gt;
        if (!e.empty()) {
            double abs_sum = 0.0;
            for (double v : e) abs_sum += std::fabs(v);
            r.z_accuracy_mae_pct = 100.0 * (abs_sum / e.size()) / gt;
        }
        if (fill >= kNoiseMinFill) r.spatial_pct = 100.0 * rootMeanSquare(e) / gt;
    }

    std::lock_guard<std::mutex> lk(mtx_);
    // Temporal: a block of frames, each pixel against its own mean.
    if (t_w_ != rw || t_h_ != rh) {
        t_w_ = rw;
        t_h_ = rh;
        t_frames_.clear();
        t_sums_.assign(roi.size(), 0.0);
        t_counts_.assign(roi.size(), 0);
    }
    for (size_t i = 0; i < roi.size(); ++i) {
        if (roi[i] > 0.0f) {
            t_sums_[i] += roi[i];
            ++t_counts_[i];
        }
    }
    t_frames_.push_back(std::move(roi));
    if (static_cast<int>(t_frames_.size()) >= kTemporalFrames) {
        const size_t n = t_frames_.size();
        double pct = 0.0;
        if (fill >= kNoiseMinFill && gt > 0.0) {
            std::vector<double> residuals;
            for (size_t i = 0; i < t_sums_.size(); ++i) {
                if (t_counts_[i] != static_cast<int>(n)) continue;   // valid in every frame
                const double mean = t_sums_[i] / static_cast<double>(n);
                for (const auto& fr : t_frames_) residuals.push_back(fr[i] - mean);
            }
            if (!residuals.empty()) pct = 100.0 * rootMeanSquare(trimOutliers(std::move(residuals))) / gt;
        }
        r.temporal_pct = pct;
        r.temporal_frames = static_cast<int>(n);
        t_frames_.clear();
        std::fill(t_sums_.begin(), t_sums_.end(), 0.0);
        std::fill(t_counts_.begin(), t_counts_.end(), 0);
    }
    result_ = r;
}

}  // namespace detail
}  // namespace viewer
}  // namespace cndcam
