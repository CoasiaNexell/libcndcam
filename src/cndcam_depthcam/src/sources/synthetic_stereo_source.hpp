// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/istereo_raw_source.hpp"
#include <cstdint>

namespace cndcam {

// Animated synthetic stereo source for demos and smoke tests.
class SyntheticStereoSource final : public IStereoRawSource {
public:
    SyntheticStereoSource();
    ~SyntheticStereoSource() override;

    bool             open(const StereoOpenParams& params) override;
    void             close() override;
    bool             isOpen() const override;
    bool             grab(StereoFrame& out) override;
    StereoIntrinsics intrinsics() const override;
    Status           lastStatus() const override { return last_status_; }
    void*            queryCapability(std::string_view id) override { (void)id; return nullptr; }

private:
    bool             is_open_ = false;
    int              width_ = 1280;
    int              height_ = 960;
    uint64_t         seq_ = 0;
    StereoIntrinsics intr_{};
    Status           last_status_ = Status::Ok();
};

} // namespace cndcam
