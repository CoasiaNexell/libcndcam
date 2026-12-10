// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// The viewer's depth post-processing chain: a user of cndcam_depthfilter like
// any application. Depth (Z16) is turned into disparity with the frame's f * B,
// filtered in pixels of disparity, and turned back for display.
//
// Fixed order, after the vendor's: decimation, threshold,
// spatial (edge-preserving) smoothing, hole fill, temporal.
// The same settings drive the host path here and the device path in
// cuda_depth_filters.cu.
#include "cndcam/disparity_filter.hpp"
#include "cndcam/types.hpp"

#include <opencv2/core.hpp>


namespace cndcam {
namespace viewer {
namespace detail {

struct DispFilterSettings {
    bool decimation = false;
    int decimation_magnitude = 2;   // 2..4
    bool threshold = false;
    float threshold_min_m = 0.1f;
    float threshold_max_m = 6.0f;
    bool edge = false;
    depthfilter::EdgePreservingParams edge_params{};
    bool hole_fill = false;
    // Set by the application (ImageViewer::setHoleFillUnavailable) for a depth
    // source hole fill has nothing to do on; the chain then skips it whatever
    // hole_fill says, and the panel greys the box out.
    bool hole_fill_unavailable = false;
    depthfilter::HoleFillParams hole{};
    bool temporal = false;
    depthfilter::TemporalParams temporal_params{};

    bool any() const {
        return decimation || threshold || edge || holeFillOn() || temporal;
    }
    bool holeFillOn() const { return hole_fill && !hole_fill_unavailable; }
};

// f * B for a frame's depth grid `grid_w` wide: intrinsics.fx, brought to that
// width when the intrinsics describe another one (a host stereo engine's depth
// grid can be smaller than the rectified image), times the baseline the
// producer published. Invalid (fb 0) when either is unknown, and then no
// filter runs.
inline depthfilter::DispScale frameDispScale(const Frame& f, int grid_w) {
    if (!(f.intrinsics.fx > 0.0) || !(f.disparity_baseline_m > 0.0)) return {};
    double fx = f.intrinsics.fx;
    if (f.intrinsics.width > 0 && grid_w > 0) fx *= static_cast<double>(grid_w) / f.intrinsics.width;
    return depthfilter::DispScale::fromCalibration(fx, f.disparity_baseline_m);
}

// Intrinsics for the depth the chain put out. Two steps, the same for every
// source:
//  1. onto the source depth grid (src_w x src_h) when the intrinsics describe
//     another size, scaling about pixel centres: c' = (c + 0.5) * s - 0.5;
//  2. when decimation ran (`decimation` > 1 and the size changed), onto the
//     decimated grid: output pixel u is input pixel u * f + f / 2, so
//     f' = f_px / f and c' = (c - f / 2) / f.
inline Intrinsics chainIntrinsics(Intrinsics K, int src_w, int src_h, int out_w, int out_h,
                                  int decimation) {
    if (K.width > 0 && K.height > 0 && (K.width != src_w || K.height != src_h)) {
        const double sx = static_cast<double>(src_w) / K.width;
        const double sy = static_cast<double>(src_h) / K.height;
        K.fx *= sx; K.fy *= sy;
        K.cx = (K.cx + 0.5) * sx - 0.5;
        K.cy = (K.cy + 0.5) * sy - 0.5;
    }
    if (decimation > 1 && (out_w != src_w || out_h != src_h)) {
        const double f = decimation, half = decimation / 2;
        K.fx /= f; K.fy /= f;
        K.cx = (K.cx - half) / f;
        K.cy = (K.cy - half) / f;
    }
    K.width = out_w; K.height = out_h;
    return K;
}

// Runs the chain on host Z16 depth. `out` is
// Z16, smaller than the input when decimation is on. `temporal` keeps the
// history of this stream.
Status applyDispChainHost(const cv::Mat& z16, double depth_scale, const depthfilter::DispScale& scale,
                          const DispFilterSettings& s,
                          depthfilter::TemporalFilter& temporal, cv::Mat& out);

} // namespace detail
} // namespace viewer
} // namespace cndcam
