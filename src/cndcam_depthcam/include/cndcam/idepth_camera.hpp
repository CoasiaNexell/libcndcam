// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/types.hpp"
#include <string_view>

namespace cndcam {

// Common hardware-depth-camera interface.
// Every camera must provide open, grab, and intrinsics for already computed color/depth output.
// Raw stereo sources should implement IStereoRawSource instead.
// Query camera-specific features through queryCapability() instead of adding them here.
class IDepthCamera {
public:
    virtual ~IDepthCamera() = default;

    // --- Common operations ---
    // Legacy bool entry points: false means failure, and lastStatus() then holds
    // the reason. New code should call openDevice()/grabFrame().
    virtual bool       open(const OpenParams& params = {}) = 0;
    virtual void       close() = 0;
    virtual bool       isOpen() const = 0;
    virtual bool       grab(Frame& out) = 0;       // One color/depth pair.
    virtual Intrinsics intrinsics() const = 0;
    virtual Status     lastStatus() const { return Status::Ok(); }
    // Preferred over open()/grab(): the same operation, but the result says why it
    // failed. A false from open()/grab() is never reported as Ok, even by a
    // backend that does not implement lastStatus().
    virtual Status     openDevice(const OpenParams& params = {}) {
        if (open(params)) return Status::Ok();
        const Status s = lastStatus();
        return s.ok() ? Status::Error(StatusCode::BackendError, "open failed (backend gave no reason)") : s;
    }
    virtual Status     grabFrame(Frame& out) {
        if (grab(out)) return Status::Ok();
        const Status s = lastStatus();
        return s.ok() ? Status::Error(StatusCode::Timeout, "no frame delivered (backend gave no reason)") : s;
    }

    // --- Capability entry point ---
    // Return the corresponding interface for a supported capability, otherwise nullptr.
    // Decorators delegate this call to their inner camera so wrapped capabilities remain visible.
    virtual void* queryCapability(std::string_view id) = 0;

    // Type-safe helper, used as cam->as<IExposureControl>().
    template <class Cap>
    Cap* as() {
        return static_cast<Cap*>(queryCapability(Cap::kId));
    }
};

} // namespace cndcam
