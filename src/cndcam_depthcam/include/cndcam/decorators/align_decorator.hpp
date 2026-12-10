// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/idepth_camera.hpp"
#include "cndcam/export.hpp"   // CNDCAM_API exports symbols from hidden-visibility shared builds.
#include <memory>
#include <utility>

namespace cndcam {

// Depth-to-color alignment parameters: target color-camera intrinsics/resolution
// and depth-to-color extrinsics (R,t). Obtain them from runtime calibration tools
// or the vendor SDK. A nonpositive color_intrinsics.width disables alignment.
struct AlignParams {
    Intrinsics color_intrinsics{};                 // Target K, width/height, and depth_scale.
    double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};     // Row-major 3x3 depth-to-color rotation.
    double t[3] = {0, 0, 0};                       // Depth-to-color translation in meters.
};

namespace detail {
// Reproject depth into the color frame (deproject, transform, project), retaining
// the nearest sample with a z-buffer. Replace f.depth/f.intrinsics with aligned
// results while holder retains original color/confidence memory. Defined in a
// cndcam_depthcam source file to preserve the public ABI boundary and exported because
// inline AlignDecorator::grab() calls it from consumer code.
CNDCAM_API void alignDepthToColor(Frame& f, const AlignParams& params);
}  // namespace detail

// Decorator that aligns grab() depth to the color frame without changing the interface.
// Delegating queryCapability() preserves inner-camera features. Missing AlignParams
// produce a lossless pass-through for backward compatibility.
class AlignDecorator final : public IDepthCamera {
public:
    explicit AlignDecorator(std::shared_ptr<IDepthCamera> inner, AlignParams params = {})
        : inner_(std::move(inner)), params_(params) {}

    bool open(const OpenParams& p) override { return inner_->open(p); }
    Status lastStatus() const override { return inner_->lastStatus(); }
    void close() override { inner_->close(); }
    bool isOpen() const override { return inner_->isOpen(); }

    // Report color intrinsics when alignment places depth in the color frame.
    Intrinsics intrinsics() const override {
        return params_.color_intrinsics.width > 0 ? params_.color_intrinsics : inner_->intrinsics();
    }

    bool grab(Frame& out) override {
        if (!inner_->grab(out)) return false;
        detail::alignDepthToColor(out, params_);   // Perform alignment; no-op without a target.
        return true;
    }

    void* queryCapability(std::string_view id) override {
        return inner_->queryCapability(id);
    }

private:
    std::shared_ptr<IDepthCamera> inner_;
    AlignParams                   params_;
};

} // namespace cndcam
