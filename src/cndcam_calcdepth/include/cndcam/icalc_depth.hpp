// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/status.hpp"
#include "cndcam/types.hpp"
#include "cndcam/stereo_params.hpp"
#include <vector>
#include <memory>

namespace cndcam {

// Common interface for stereo depth computation.
// Input: a left/right stereo image pair (ImageBuffer).
// Output: Frame (color=left image, depth=computed depth, intrinsics=left camera).
//
// Difference from cndcam_depthcam interfaces:
//   IDepthCamera::grab()     captures directly from a camera that already produces hardware depth.
//   IStereoRawSource::grab() captures a synchronized left/right pair without computing depth.
//   ICalcDepth::calc()       computes software depth from an already captured stereo pair (such as GMSL).
class ICalcDepth {
public:
    virtual ~ICalcDepth() = default;

    // Legacy bool entry points: false means failure and lastStatus() holds the reason.
    // New code should call openEngine()/calcFrame(), which return it directly.
    virtual bool open(const StereoParams& params = {}) = 0;
    virtual void close() = 0;
    virtual bool isOpen() const = 0;

    // Convert rectified left/right images into a Frame. Empty input fails.
    virtual bool calc(const ImageBuffer& left, const ImageBuffer& right, Frame& out) = 0;

    // Pixel format this backend actually consumes. A hint, not a requirement:
    // a source is free to ignore it, so every backend must still accept BGR8.
    virtual PixelFormat preferredInputFormat() const { return PixelFormat::BGR8; }

    virtual bool supportsCudaInput() const { return false; }
    // Whether StereoPipeline may move a HOST input pair to the device (CUDA
    // rectification) and hand it to calcCuda(), so the Frame comes back with
    // device output only. True by default (NSDNet); a backend that answers
    // false keeps host input on calc() and its host output. A pair the source
    // already captured on the device takes the device path either way.
    virtual bool deviceOutputForHostInput() const { return true; }
    virtual bool calcCuda(const CudaImageBuffer& left,
                          const CudaImageBuffer& right,
                          Frame& out) {
        (void)left; (void)right; (void)out;
        return false;
    }

    virtual Intrinsics intrinsics() const = 0;

    // Update runtime thermal scale applied to left/right intrinsics (`fx`/`fy` * focal_scale)
    // and static/thermal disparity offset subtracted from raw disparity (`d_true = d - dd_px`).
    // Default no-op for backends that do not adjust metric scaling dynamically.
    virtual void setThermalCompensation(double focal_scale, double disparity_shift_px) {
        (void)focal_scale;
        (void)disparity_shift_px;
    }

    // Why the last open()/calc()/calcCuda() returned false; Ok after a success.
    virtual Status lastStatus() const { return Status::Ok(); }
    // open()/calc() with the reason as the result. A failure is never reported as
    // Ok, even by a backend that does not implement lastStatus().
    virtual Status openEngine(const StereoParams& params = {}) {
        if (open(params)) return Status::Ok();
        const Status s = lastStatus();
        return s.ok() ? Status::Error(StatusCode::BackendError, "open failed (backend gave no reason)") : s;
    }
    virtual Status calcFrame(const ImageBuffer& left, const ImageBuffer& right, Frame& out) {
        if (calc(left, right, out)) return Status::Ok();
        const Status s = lastStatus();
        return s.ok() ? Status::Error(StatusCode::BackendError, "depth computation failed (backend gave no reason)") : s;
    }
    // calcCuda() with the reason as the result. A backend without CUDA input says
    // NotSupported rather than a bare failure.
    virtual Status calcCudaFrame(const CudaImageBuffer& left, const CudaImageBuffer& right, Frame& out) {
        if (calcCuda(left, right, out)) return Status::Ok();
        const Status s = lastStatus();
        if (!s.ok()) return s;
        return supportsCudaInput()
            ? Status::Error(StatusCode::BackendError, "CUDA depth computation failed (backend gave no reason)")
            : Status::Error(StatusCode::NotSupported, "this backend does not take CUDA input");
    }

    // Reconfigure disparity-stage filters at runtime without reopening, so
    // filter modes can be toggled and compared as in realsense-viewer.
    // Typical runtime fields are disp_filter, WLS parameters and
    // conf_threshold. Expensive
    // parameters that require recreating the matcher, such as fx,
    // num_disparities, and downscale, are excluded. The default is a no-op;
    // backends without runtime adjustment support need not override it.
    virtual void setFilterParams(const StereoParams& params) { (void)params; }

    // What this backend has allocated for itself, host and device; buffers it
    // reads from the rectifier are the rectifier's. A backend that does not
    // say reports nothing, which is not the same as holding nothing.
    virtual std::vector<MemoryItem> memoryUsage() const { return {}; }
};

// Optional capability for producers that lease immutable CUDA input storage.
// The lease must keep BOTH images alive and prevent writes/recycling until it
// is released. Existing calcCuda callers remain valid and use owned outputs.
class ICudaInputLease {
public:
    virtual ~ICudaInputLease() = default;
    virtual bool calcCudaWithLease(const CudaImageBuffer& left,
                                  const CudaImageBuffer& right,
                                  const std::shared_ptr<void>& lease, Frame& out) = 0;
};

} // namespace cndcam
