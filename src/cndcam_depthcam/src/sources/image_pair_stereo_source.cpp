// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "image_pair_stereo_source.hpp"
#include "../frame_internal.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <map>
#include <thread>

namespace cndcam {

namespace {

void fillDefaultIntrinsics(StereoIntrinsics& intr, int width, int height) {
    intr.left.width = width;
    intr.left.height = height;
    intr.left.fx = static_cast<double>(width) * 0.8;
    intr.left.fy = intr.left.fx;
    intr.left.cx = width / 2.0 - 0.5;
    intr.left.cy = height / 2.0 - 0.5;
    intr.left.depth_scale = 0.001;
    intr.right = intr.left;
    intr.baseline_m = 0.0;
}

} // namespace

ImagePairStereoSource::ImagePairStereoSource() = default;
ImagePairStereoSource::~ImagePairStereoSource() = default;

bool ImagePairStereoSource::open(const StereoOpenParams& params) {
    beginOperation();
    const bool ok = openImpl(params);
    last_status_ = ok ? Status::Ok() : takeFailure(StatusCode::IoError, "failed to open image pair");
    return ok;
}

bool ImagePairStereoSource::openImpl(const StereoOpenParams& params) {
    close();
    std::lock_guard<std::mutex> lock(mutex_);
    const StereoOpenParams resolved = resolveStereoOpenParams(params);
    const auto& profile = getProductProfile(resolved.model);
    const std::filesystem::path input(resolved.left_serial);
    std::error_code ec;
    const bool directory = std::filesystem::is_directory(input, ec);
    if (resolved.left_serial.empty() || (!directory && resolved.right_serial.empty())) {
        CNDCAM_LOG_WARN("ImagePairStereoSource", "both image paths or an input directory are required");
        return false;
    }

    if (directory) {
        if (!resolved.right_serial.empty()) {
            CNDCAM_LOG_WARN("ImagePairStereoSource", "directory input cannot have a right image path");
            return false;
        }
        std::map<std::string, std::string> left_files, right_files;
        for (std::filesystem::directory_iterator it(input, ec), end; !ec && it != end;
             it.increment(ec)) {
            if (!it->is_regular_file()) continue;
            const std::string name = it->path().filename().string();
            if (it->path().extension() != ".png") continue;
            if (name.rfind("left_", 0) == 0)
                left_files[name.substr(5)] = it->path().string();
            else if (name.rfind("right_", 0) == 0)
                right_files[name.substr(6)] = it->path().string();
        }
        if (ec) {
            CNDCAM_LOG_WARN("ImagePairStereoSource", "cannot list '" << input << "': " << ec.message());
            return false;
        }
        for (const auto& [suffix, left_path] : left_files) {
            const auto right = right_files.find(suffix);
            if (right == right_files.end()) {
                CNDCAM_LOG_WARN("ImagePairStereoSource", "missing right_" << suffix);
                return false;
            }
            pairs_.emplace_back(left_path, right->second);
        }
        if (pairs_.empty() || pairs_.size() != right_files.size()) {
            CNDCAM_LOG_WARN("ImagePairStereoSource", "expected matched left_*.png/right_*.png pairs in '"
                      << input << "'");
            return false;
        }
        // Numeric suffixes are frame indices: left_2 follows left_1, not left_10.
        std::sort(pairs_.begin(), pairs_.end(), [](const auto& a, const auto& b) {
            const auto suffix = [](const std::string& path) {
                return std::filesystem::path(path).stem().string().substr(5);
            };
            const std::string x = suffix(a.first), y = suffix(b.first);
            const auto digits = [](const std::string& s) {
                return !s.empty() && s.find_first_not_of("0123456789") == std::string::npos;
            };
            if (digits(x) && digits(y)) {
                const std::string xn = x.substr(std::min(x.find_first_not_of('0'), x.size() - 1));
                const std::string yn = y.substr(std::min(y.find_first_not_of('0'), y.size() - 1));
                if (xn.size() != yn.size()) return xn.size() < yn.size();
                if (xn != yn) return xn < yn;
            }
            return x < y;
        });
        std::cout << "[ImagePairStereoSource] replaying " << pairs_.size()
                  << " image pair(s) from " << input << '\n';
    }

    const std::string& left_path = directory ? pairs_.front().first : resolved.left_serial;
    const std::string& right_path = directory ? pairs_.front().second : resolved.right_serial;
    cv::Mat left = cv::imread(left_path, cv::IMREAD_COLOR);
    cv::Mat right = cv::imread(right_path, cv::IMREAD_COLOR);
    if (left.empty() || right.empty()) {
        CNDCAM_LOG_WARN("ImagePairStereoSource", "failed to load image pair");
        return false;
    }

    const int width = resolved.width > 0 ? resolved.width : left.cols;
    const int height = resolved.height > 0 ? resolved.height : left.rows;
    if (left.size() != cv::Size(width, height)) cv::resize(left, left, cv::Size(width, height));
    if (right.size() != cv::Size(width, height)) cv::resize(right, right, cv::Size(width, height));

    left_ = std::move(left);
    right_ = std::move(right);
    fillDefaultIntrinsics(intr_, width, height);
    intr_.baseline_m = profile.baseline_m;
    swap_lr_ = resolved.swap_lr;
    is_open_ = true;
    seq_ = 0;
    if (directory) {
        const int fps = resolved.fps > 0 ? resolved.fps : 30;
        frame_period_ = std::chrono::nanoseconds(1000000000LL / fps);
        next_frame_ = std::chrono::steady_clock::now();
    }
    return true;
}

void ImagePairStereoSource::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    left_.release();
    right_.release();
    pairs_.clear();
    pair_index_ = 0;
    frame_period_ = {};
    is_open_ = false;
    swap_lr_ = false;
    seq_ = 0;
    intr_ = StereoIntrinsics{};
}

bool ImagePairStereoSource::isOpen() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return is_open_;
}

bool ImagePairStereoSource::grab(StereoFrame& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!is_open_) return false;
    cv::Mat left, right;
    if (!pairs_.empty()) {
        std::this_thread::sleep_until(next_frame_);
        next_frame_ = std::chrono::steady_clock::now() + frame_period_;
        const auto& pair = pairs_[pair_index_];
        left = cv::imread(pair.first, cv::IMREAD_COLOR);
        right = cv::imread(pair.second, cv::IMREAD_COLOR);
        if (left.empty() || right.empty()) {
            CNDCAM_LOG_WARN("ImagePairStereoSource", "failed to load " << pair.first
                      << " / " << pair.second);
            return false;
        }
        const cv::Size size(intr_.left.width, intr_.left.height);
        if (left.size() != size) cv::resize(left, left, size);
        if (right.size() != size) cv::resize(right, right, size);
        pair_index_ = (pair_index_ + 1) % pairs_.size();
    } else {
        left = left_.clone();
        right = right_.clone();
    }
    if (swap_lr_) std::swap(left, right);
    detail::wrapStereoFrame(out, std::move(left), PixelFormat::BGR8,
                                 std::move(right), PixelFormat::BGR8);
    out.intrinsics = intr_;
    out.setCaptureMeta(
        static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()),
        seq_++);
    return true;
}

StereoIntrinsics ImagePairStereoSource::intrinsics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return intr_;
}

} // namespace cndcam
