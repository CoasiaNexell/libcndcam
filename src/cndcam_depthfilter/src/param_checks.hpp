// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Parameter validation shared by the host and device filters, so both reject
// exactly the same inputs with the same messages.
#include "cndcam/disparity_filter.hpp"

#include <string>

namespace cndcam::depthfilter::detail {

inline Status checkDisparityShape(bool empty, int type, const char* fn) {
    if (empty || type != CV_32FC1)
        return Status::Error(StatusCode::InvalidParam,
                             std::string(fn) + ": disparity must be a non-empty CV_32FC1");
    return Status::Ok();
}

inline Status checkConvert(double depth_scale, const DispScale& scale, const char* fn) {
    if (!(depth_scale > 0.0) || !scale.valid())
        return Status::Error(StatusCode::InvalidParam,
                             std::string(fn) + ": depth_scale and f*B must be positive");
    return Status::Ok();
}

inline Status checkHoleFill(const HoleFillParams& p) {
    if (!(p.max_diff_px >= 0.0f))
        return Status::Error(StatusCode::InvalidParam, "holeFill: max_diff_px must be >= 0");
    if (p.max_width < 0)
        return Status::Error(StatusCode::InvalidParam, "holeFill: max_width must be >= 0");
    return Status::Ok();
}

inline Status checkDecimate(int cols, int rows, int factor) {
    if (factor < 1 || factor > 8)
        return Status::Error(StatusCode::InvalidParam, "decimate: factor must be 1..8");
    if (factor > 1 && (((cols / factor) & ~3) <= 0 || ((rows / factor) & ~3) <= 0))
        return Status::Error(StatusCode::InvalidParam, "decimate: image too small for this factor");
    return Status::Ok();
}

inline Status checkThreshold(const DispScale& scale, double min_m, double max_m) {
    if (!scale.valid())
        return Status::Error(StatusCode::InvalidParam, "threshold: f*B must be positive");
    if (!(min_m >= 0.0) || !(max_m >= 0.0) || (max_m > 0.0 && max_m < min_m))
        return Status::Error(StatusCode::InvalidParam, "threshold: need 0 <= min_m <= max_m (0 = no limit)");
    return Status::Ok();
}

// The disparity band [lo, hi] that threshold() keeps; 0 means unbounded. The
// bounds are widened by one part in a million so a pixel exactly at a limit,
// stored as float, is kept.
inline void thresholdBand(const DispScale& scale, double min_m, double max_m, double& lo, double& hi) {
    lo = max_m > 0.0 ? scale.fb_px_mm / (max_m * 1000.0) * (1.0 - 1e-6) : 0.0;
    hi = min_m > 0.0 ? scale.fb_px_mm / (min_m * 1000.0) * (1.0 + 1e-6) : 0.0;
}

inline Status checkEdgePreserving(const EdgePreservingParams& p) {
    if (p.iterations < 1 || p.iterations > 10)
        return Status::Error(StatusCode::InvalidParam, "edgePreserving: iterations must be 1..10");
    if (!(p.sigma_px > 0.0f))
        return Status::Error(StatusCode::InvalidParam, "edgePreserving: sigma_px must be > 0");
    if (!(p.lambda > 0.0f && p.lambda <= 0.25f))
        return Status::Error(StatusCode::InvalidParam, "edgePreserving: lambda must be in (0, 0.25]");
    return Status::Ok();
}

inline Status checkSubsampleFactor(int factor, const char* fn) {
    if (factor < 2 || factor > 8)
        return Status::Error(StatusCode::InvalidParam, std::string(fn) + ": factor must be 2..8");
    return Status::Ok();
}

inline Status checkApplySubsampled(int cols, int rows, int scols, int srows, int factor,
                                   const ApplySubsampledParams& p) {
    if (Status st = checkSubsampleFactor(factor, "applySubsampled"); !st) return st;
    if (scols != (cols + factor - 1) / factor || srows != (rows + factor - 1) / factor)
        return Status::Error(StatusCode::InvalidParam,
                             "applySubsampled: small map does not match subsample(disparity, factor)");
    if (!(p.threshold_px > 0.0f))
        return Status::Error(StatusCode::InvalidParam, "applySubsampled: threshold_px must be > 0");
    return Status::Ok();
}

inline Status checkTemporal(const TemporalParams& p) {
    if (!(p.alpha > 0.0f && p.alpha <= 1.0f))
        return Status::Error(StatusCode::InvalidParam, "TemporalFilter: alpha must be in (0, 1]");
    if (!(p.reset_threshold_px > 0.0f))
        return Status::Error(StatusCode::InvalidParam, "TemporalFilter: reset_threshold_px must be > 0");
    if (p.hole_persist_frames < 0 || p.hole_persist_frames > 8)
        return Status::Error(StatusCode::InvalidParam, "TemporalFilter: hole_persist_frames must be 0..8");
    return Status::Ok();
}

} // namespace cndcam::depthfilter::detail
