// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "disparity_chain.hpp"

namespace cndcam {
namespace viewer {
namespace detail {

namespace df = cndcam::depthfilter;

Status applyDispChainHost(const cv::Mat& z16, double depth_scale, const df::DispScale& scale,
                          const DispFilterSettings& s,
                          df::TemporalFilter& temporal, cv::Mat& out) {
    cv::Mat d;
    if (Status st = df::toDisparity(z16, depth_scale, scale, d); !st) return st;

    if (s.decimation && s.decimation_magnitude > 1) {
        cv::Mat small;
        if (Status st = df::decimate(d, s.decimation_magnitude, small); !st) return st;
        d = small;
    }
    if (s.threshold) {
        if (Status st = df::threshold(d, scale, s.threshold_min_m, s.threshold_max_m); !st) return st;
    }
    if (s.edge) {
        if (Status st = df::edgePreserving(d, s.edge_params); !st) return st;
    }
    if (s.holeFillOn()) {
        if (Status st = df::holeFill(d, s.hole); !st) return st;
    }
    if (s.temporal) {
        if (Status st = temporal.setParams(s.temporal_params); !st) return st;
        if (Status st = temporal.process(d); !st) return st;
    }
    return df::toDepth(d, scale, depth_scale, out);
}

} // namespace detail
} // namespace viewer
} // namespace cndcam
