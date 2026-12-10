// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "synthetic_stereo_source.hpp"
#include "../frame_internal.hpp"

#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cmath>

namespace cndcam {

namespace {

void fillDefaultIntrinsics(StereoIntrinsics& intr, int width, int height) {
    intr.left.width = width;
    intr.left.height = height;
    intr.left.fx = 500.0;
    intr.left.fy = 500.0;
    intr.left.cx = width / 2.0;
    intr.left.cy = height / 2.0;
    intr.left.depth_scale = 0.001;
    intr.right = intr.left;
    intr.baseline_m = 0.07;
}

void createAnimatedSyntheticStereoPair(uint64_t frame_idx, int width, int height,
                                       cv::Mat& left_img, cv::Mat& right_img) {
    left_img = cv::Mat(height, width, CV_8UC3, cv::Scalar(30, 30, 30));
    right_img = cv::Mat(height, width, CV_8UC3, cv::Scalar(30, 30, 30));

    for (int y = 0; y < height; y += 20) {
        for (int x = 0; x < width; x += 20) {
            int v = ((x / 20) + (y / 20)) % 2 == 0 ? 220 : 60;
            cv::rectangle(left_img, cv::Rect(x, y, 20, 20), cv::Scalar(v, v, v), -1);
            cv::rectangle(right_img, cv::Rect(x, y, 20, 20), cv::Scalar(v, v, v), -1);
        }
    }

    int cx = (width / 2) + static_cast<int>(60.0 * std::sin(frame_idx * 0.05));
    int cy = height / 2;
    int shift = 28;

    cv::circle(left_img, cv::Point(cx, cy), 70, cv::Scalar(0, 165, 255), -1);
    cv::circle(right_img, cv::Point(cx - shift, cy), 70, cv::Scalar(0, 165, 255), -1);

    cv::putText(left_img, "Synthetic Mode (No Physical Cam)", cv::Point(20, 40),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);
    cv::putText(right_img, "Synthetic Mode (No Physical Cam)", cv::Point(20, 40),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);
}

} // namespace

SyntheticStereoSource::SyntheticStereoSource() = default;
SyntheticStereoSource::~SyntheticStereoSource() = default;

bool SyntheticStereoSource::open(const StereoOpenParams& params) {
    const StereoOpenParams resolved = resolveStereoOpenParams(params);
    const auto& profile = getProductProfile(resolved.model);
    width_ = resolved.width;
    height_ = resolved.height;
    fillDefaultIntrinsics(intr_, width_, height_);
    intr_.baseline_m = profile.baseline_m;
    is_open_ = true;
    seq_ = 0;
    last_status_ = Status::Ok();
    return true;
}

void SyntheticStereoSource::close() {
    is_open_ = false;
    seq_ = 0;
    intr_ = StereoIntrinsics{};
}

bool SyntheticStereoSource::isOpen() const { return is_open_; }

bool SyntheticStereoSource::grab(StereoFrame& out) {
    if (!is_open_) {
        last_status_ = Status::Error(StatusCode::Disconnected, "source is not open");
        return false;
    }

    cv::Mat left;
    cv::Mat right;
    createAnimatedSyntheticStereoPair(seq_, width_, height_, left, right);
    detail::wrapStereoFrame(out, std::move(left), PixelFormat::BGR8,
                                 std::move(right), PixelFormat::BGR8);
    out.intrinsics = intr_;
    out.setCaptureMeta(
        static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()),
        seq_++);
    return true;
}

StereoIntrinsics SyntheticStereoSource::intrinsics() const { return intr_; }

} // namespace cndcam
