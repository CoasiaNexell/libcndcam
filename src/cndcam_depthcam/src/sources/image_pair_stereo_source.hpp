// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/istereo_raw_source.hpp"
#include <opencv2/core.hpp>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace cndcam {

// Stereo raw source backed by one static image pair or a directory of pairs.
// A directory in left_serial with empty right_serial replays matching
// left_*.png/right_*.png files in sorted order.
class ImagePairStereoSource final : public IStereoRawSource {
public:
    ImagePairStereoSource();
    ~ImagePairStereoSource() override;

    bool             open(const StereoOpenParams& params) override;
    void             close() override;
    bool             isOpen() const override;
    bool             grab(StereoFrame& out) override;
    StereoIntrinsics intrinsics() const override;
    void*            queryCapability(std::string_view id) override { (void)id; return nullptr; }
    Status           lastStatus() const override { return last_status_; }

private:
    bool             openImpl(const StereoOpenParams& params);
    Status           last_status_ = Status::Ok();
    mutable std::mutex mutex_;
    cv::Mat           left_;
    cv::Mat           right_;
    std::vector<std::pair<std::string, std::string>> pairs_;
    std::size_t       pair_index_ = 0;
    std::chrono::steady_clock::time_point next_frame_{};
    std::chrono::steady_clock::duration frame_period_{};
    bool             is_open_ = false;
    bool             swap_lr_ = false;
    uint64_t         seq_ = 0;
    StereoIntrinsics intr_{};
};

} // namespace cndcam
