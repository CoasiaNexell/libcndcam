// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/image_buffer.hpp"
#include <cstdint>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>

// Quantitative metrics for deciding whether a depth frame is valid.
// Header-only and dependency-free, reusable across platforms and validation applications.
namespace cndcam {

struct DepthMetrics {
    uint64_t total_pixels = 0;
    uint64_t valid_pixels = 0;   // Nonzero and within the plausible range.
    double   valid_ratio  = 0.0; // valid / total
    double   min_m   = 0.0;
    double   max_m   = 0.0;
    double   mean_m  = 0.0;
    double   median_m= 0.0;
    double   stddev_m= 0.0;
    double   p01_m   = 0.0; // First percentile, a robust lower bound.
    double   p99_m   = 0.0; // 99th percentile, a robust upper bound.
};

// Validity criteria.
struct ValidationCriteria {
    double min_valid_ratio = 0.30;  // Minimum fraction of valid pixels.
    double plausible_min_m = 0.10;  // Physically plausible minimum distance based on p01.
    double plausible_max_m = 16.0;  // Maximum distance based on p99, ignoring a few distant pixels.
    // Optional known planar-target check: when positive, verify mean_m is within target_distance_m +/- tolerance.
    double expected_distance_m = 0.0;
    double distance_tolerance_m = 0.05;
};

struct Verdict {
    bool                     pass = false;
    std::vector<std::string> reasons; // Failure reasons; empty when pass is true.
};

// Compute metrics for one depth frame. depth_scale converts raw Z16 units to meters.
inline DepthMetrics computeDepthMetrics(const ImageBuffer& depth, double depth_scale) {
    DepthMetrics m;
    if (depth.empty()) return m;

    const bool is_f32 = (depth.format == PixelFormat::DEPTH_F32);
    std::vector<double> vals;
    vals.reserve(static_cast<size_t>(depth.width) * depth.height);

    double sum = 0.0;
    for (int y = 0; y < depth.height; ++y) {
        const uint8_t* row = depth.data + static_cast<size_t>(y) * depth.stride;
        for (int x = 0; x < depth.width; ++x) {
            double d_m;
            if (is_f32) {
                d_m = static_cast<double>(reinterpret_cast<const float*>(row)[x]);
            } else { // Assume Z16.
                uint16_t raw = reinterpret_cast<const uint16_t*>(row)[x];
                if (raw == 0) { ++m.total_pixels; continue; } // 0 is invalid.
                d_m = raw * depth_scale;
            }
            ++m.total_pixels;
            if (d_m <= 0.0) continue;
            vals.push_back(d_m);
            sum += d_m;
        }
    }

    m.valid_pixels = vals.size();
    if (m.total_pixels > 0)
        m.valid_ratio = static_cast<double>(m.valid_pixels) / m.total_pixels;
    if (vals.empty()) return m;

    m.mean_m = sum / vals.size();
    auto [mn, mx] = std::minmax_element(vals.begin(), vals.end());
    m.min_m = *mn; m.max_m = *mx;

    double acc = 0.0;
    for (double v : vals) { double e = v - m.mean_m; acc += e * e; }
    m.stddev_m = std::sqrt(acc / vals.size());

    // Percentiles use nth_element partial sorting and are more robust than absolute min/max.
    auto percentile = [&vals](double q) -> double {
        size_t idx = static_cast<size_t>(q * (vals.size() - 1));
        std::nth_element(vals.begin(), vals.begin() + idx, vals.end());
        return vals[idx];
    };
    m.median_m = percentile(0.50);
    m.p01_m    = percentile(0.01);
    m.p99_m    = percentile(0.99);
    return m;
}

// Compare metrics with criteria to determine PASS or FAIL.
inline Verdict evaluate(const DepthMetrics& m, const ValidationCriteria& c) {
    Verdict v; v.pass = true;
    if (m.total_pixels == 0) {
        v.pass = false; v.reasons.push_back("depth frame empty");
        return v;
    }
    if (m.valid_ratio < c.min_valid_ratio) {
        v.pass = false;
        v.reasons.push_back("valid_ratio " + std::to_string(m.valid_ratio) +
                            " < " + std::to_string(c.min_valid_ratio));
    }
    if (m.valid_pixels > 0) {
        // Use p01/p99 instead of absolute min/max so a few distant/noisy outliers do not cause failure.
        if (m.p01_m < c.plausible_min_m)
            { v.pass = false; v.reasons.push_back("p01 depth below plausible range"); }
        if (m.p99_m > c.plausible_max_m)
            { v.pass = false; v.reasons.push_back("p99 depth above plausible range"); }
    }
    if (c.expected_distance_m > 0.0 &&
        std::fabs(m.mean_m - c.expected_distance_m) > c.distance_tolerance_m) {
        v.pass = false;
        v.reasons.push_back("mean depth " + std::to_string(m.mean_m) +
                            "m off expected " + std::to_string(c.expected_distance_m) + "m");
    }
    return v;
}

} // namespace cndcam
