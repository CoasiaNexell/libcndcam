// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/types.hpp"
#include <string>
#include <string_view>

namespace cndcam {

// Common interface for stereo raw-image sources.
// Implementations capture synchronized left/right images and metadata, but do
// not compute depth. That responsibility belongs to cndcam_rectify + cndcam_calcdepth.
class IStereoRawSource {
public:
    virtual ~IStereoRawSource() = default;

    virtual bool             open(const StereoOpenParams& params) = 0;
    virtual void             close() = 0;
    virtual bool             isOpen() const = 0;
    virtual bool             grab(StereoFrame& out) = 0;    // One synchronized left/right pair.
    virtual StereoIntrinsics intrinsics() const = 0;
    virtual Status           lastStatus() const { return Status::Ok(); }
    // Preferred over open()/grab(); see IDepthCamera::openDevice().
    virtual Status           openDevice(const StereoOpenParams& params) {
        if (open(params)) return Status::Ok();
        const Status s = lastStatus();
        return s.ok() ? Status::Error(StatusCode::BackendError, "open failed (backend gave no reason)") : s;
    }
    virtual Status           grabFrame(StereoFrame& out) {
        if (grab(out)) return Status::Ok();
        const Status s = lastStatus();
        return s.ok() ? Status::Error(StatusCode::Timeout, "no frame delivered (backend gave no reason)") : s;
    }

    // Capability lookup for stereo-source-specific features such as hardware sync,
    // trigger control, or per-sensor tuning. Unsupported capabilities return nullptr.
    virtual void* queryCapability(std::string_view id) = 0;

    // What this source opens with when the caller has no preference: its ISP
    // stages and loops as the product ships them. Start from these and change
    // what you mean to, so a stage added later is on for you too. A source
    // with nothing to tune gives StereoOpenParams{}.
    virtual StereoOpenParams defaultOpenParams() const { return StereoOpenParams{}; }
    // The same with a module profile of your own
    // (StereoOpenParams::module_profile; empty: the installed one, as
    // defaultOpenParams()) and a usage profile over it (view, depth, ...;
    // empty: the module's). `isp` holds their isp_config over the built-in
    // values, and the paths are set so open() reads their tuning. A source
    // without profiles only sets the paths.
    virtual StereoOpenParams defaultOpenParamsFor(const std::string& module_profile,
                                                  const std::string& usage_profile = std::string()) const {
        StereoOpenParams p = defaultOpenParams();
        p.module_profile = module_profile;
        if (!usage_profile.empty()) p.usage_profile = usage_profile;
        return p;
    }

    template <class Cap>
    Cap* as() {
        return static_cast<Cap*>(queryCapability(Cap::kId));
    }
};

} // namespace cndcam
