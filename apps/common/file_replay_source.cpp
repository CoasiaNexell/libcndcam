// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "file_replay_source.hpp"
#include <cndcam/factory.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>

#ifdef CNDCAM_DEMO_RAW_REPLAY
#include "cndcam_isp.hpp"
#include <opencv2/core/cuda.hpp>
#endif

namespace {
// A failure that already knows its StatusCode, so the caller can report why.
struct ReplayError : std::runtime_error {
    ReplayError(cndcam::StatusCode c, const std::string& m) : std::runtime_error(m), code(c) {}
    cndcam::StatusCode code;
};

void require(bool ok, const std::string& message,
             cndcam::StatusCode code = cndcam::StatusCode::InvalidParam) {
    if (!ok) throw ReplayError(code, message);
}

#ifdef CNDCAM_DEMO_RAW_REPLAY
cv::Mat loadRaw(const std::string& path, int width, int height) {
    const auto bytes = static_cast<uintmax_t>(width) * height * sizeof(uint16_t);
    require(std::filesystem::file_size(path) == bytes,
            path + ": expected tightly packed little-endian Bayer16 (width * height * 2 bytes)");
    cv::Mat raw(height, width, CV_16UC1);
    std::ifstream file(path, std::ios::binary);
    require(bool(file.read(reinterpret_cast<char*>(raw.data), static_cast<std::streamsize>(bytes))),
            "cannot read " + path, cndcam::StatusCode::IoError);
    const uint16_t endian = 1;
    if (*reinterpret_cast<const uint8_t*>(&endian) != 1) {
        for (int y = 0; y < height; ++y) {
            auto* row = raw.ptr<uint16_t>(y);
            for (int x = 0; x < width; ++x)
                row[x] = static_cast<uint16_t>((row[x] >> 8) | (row[x] << 8));
        }
    }
    return raw;
}
#endif

class FileReplaySource final : public cndcam::IStereoRawSource {
public:
    FileReplaySource(bool raw, std::string config) : raw_(raw), config_(std::move(config)) {}
    bool open(const cndcam::StereoOpenParams& p) override {
        close();
        try {
            require(p.width > 0 && p.height > 0, "positive replay dimensions required");
            if (raw_) {
#ifdef CNDCAM_DEMO_RAW_REPLAY
                left_ = loadRaw(p.left_serial, p.width, p.height);
                right_ = loadRaw(p.right_serial, p.width, p.height);
                cv::FileStorage json;
                if (config_.empty())
                    json.open("{}", cv::FileStorage::READ | cv::FileStorage::MEMORY |
                                    cv::FileStorage::FORMAT_JSON);
                else
                    json.open(config_, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
                require(json.isOpened(), "cannot open ISP JSON: " + config_, cndcam::StatusCode::IoError);
                std::string pattern = "GRBG";
                if (!json["raw_bayer_pattern"].empty()) json["raw_bayer_pattern"] >> pattern;
                if (pattern == "GRBG") pattern_ = cndcam::BayerPattern::GRBG;
                else if (pattern == "RGGB") pattern_ = cndcam::BayerPattern::RGGB;
                else if (pattern == "GBRG") pattern_ = cndcam::BayerPattern::GBRG;
                else if (pattern == "BGGR") pattern_ = cndcam::BayerPattern::BGGR;
                else throw ReplayError(cndcam::StatusCode::InvalidParam, "invalid raw_bayer_pattern: " + pattern);
                int enabled = config_.empty() ? 0 : 1;
                if (!json["cndcam_isp_en"].empty()) json["cndcam_isp_en"] >> enabled;
                require(enabled == 0 || enabled == 1, "cndcam_isp_en must be 0 or 1");
                std::string awb;
                if (!json["white_balance_calibration"].empty())
                    json["white_balance_calibration"] >> awb;
                if (!awb.empty())
                    awb = (std::filesystem::path(config_).parent_path() / awb).lexically_normal().string();
                if (config_.empty())
                    std::cout << "[FileReplay] No ISP JSON: minimal ISP (GRBG); use --isp-config "
                                 "to match tutorial replay settings.\n";
                if (enabled)
                    isp_ = std::make_unique<CndCamIsp>(json,
                        cndcam::defaultStereoOpenParams(cndcam::DeviceFamily::CNS),
                        p.width, p.height, p.sensor_mode, awb);
                else
                    direct_isp_ = std::make_unique<DirectIsp>(json, p.width, p.height);
#else
                throw ReplayError(cndcam::StatusCode::NotSupported,
                    "before_isp requires a Linux build with "
                    "CNDCAM_WITH_JETSON_CAPTURE=ON and CNDCAM_WITH_GMSL_STEREO=ON");
#endif
            } else {
                left_ = cv::imread(p.left_serial, cv::IMREAD_COLOR);
                right_ = cv::imread(p.right_serial, cv::IMREAD_COLOR);
                require(!left_.empty() && !right_.empty(),
                        "cannot load image pair: " + p.left_serial + ", " + p.right_serial,
                        cndcam::StatusCode::IoError);
                require(left_.size() == cv::Size(p.width, p.height) && right_.size() == left_.size(),
                        "image sizes must match replay/calibration dimensions; automatic resizing is disabled");
            }
            intr_ = {};
            intr_.left.width = p.width; intr_.left.height = p.height;
            intr_.right = intr_.left;
            swap_ = p.swap_lr;
            period_ = std::chrono::nanoseconds(1000000000LL / (p.fps > 0 ? p.fps : 30));
            next_ = std::chrono::steady_clock::now();
            opened_ = true;
            last_status_ = cndcam::Status::Ok();
            return true;
        } catch (...) {
            fail();
            close();
            return false;
        }
    }
    cndcam::Status lastStatus() const override { return last_status_; }
    void close() override {
        opened_ = false;
        left_.release(); right_.release();
        seq_ = 0;
#ifdef CNDCAM_DEMO_RAW_REPLAY
        isp_.reset(); direct_isp_.reset();
#endif
    }
    bool isOpen() const override { return opened_; }
    bool grab(cndcam::StereoFrame& out) override {
        if (!opened_) {
            last_status_ = cndcam::Status::Error(cndcam::StatusCode::Disconnected, "source is not open");
            return false;
        }
        try {
            std::this_thread::sleep_until(next_);
            next_ = std::chrono::steady_clock::now() + period_;
            struct Pair { cv::Mat left, right; };
            auto pair = std::make_shared<Pair>();
            out = {};
            if (raw_) {
#ifdef CNDCAM_DEMO_RAW_REPLAY
                if (isp_) isp_->process(left_, right_, pattern_, out.cuda_left, out.cuda_right);
                else direct_isp_->process(left_, right_, pattern_, out.cuda_left, out.cuda_right);
                // Preserve a host pair for Preview/Save and engines needing host input.
                // This copy is charged to grab(), not to rectification or inference.
                const auto download = [](const cndcam::CudaImageBuffer& b, cv::Mat& host) {
                    cv::cuda::GpuMat(b.height, b.width, CV_8UC3,
                                    const_cast<void*>(b.data), b.stride).download(host);
                };
                download(out.cuda_left, pair->left);
                download(out.cuda_right, pair->right);
#endif
            } else {
                pair->left = left_; pair->right = right_;
            }
            if (swap_) {
                std::swap(pair->left, pair->right);
                std::swap(out.cuda_left, out.cuda_right);
            }
            const auto image = [](const cv::Mat& m) -> cndcam::ImageBuffer {
                return {m.data, m.cols, m.rows, static_cast<int>(m.step), cndcam::PixelFormat::BGR8};
            };
            out.left = image(pair->left); out.right = image(pair->right);
            out.holder = pair;
            out.intrinsics = intr_;
            out.setCaptureMeta(static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count()), seq_++);
            last_status_ = cndcam::Status::Ok();
            return true;
        } catch (...) {
            fail();
            return false;
        }
    }
    cndcam::StereoIntrinsics intrinsics() const override { return intr_; }
    void* queryCapability(std::string_view) override { return nullptr; }

private:
    // Records the exception being handled as the last status (and logs it once).
    void fail() {
        using cndcam::StatusCode;
        StatusCode code = StatusCode::InternalError;
        std::string what = "unknown error";
        try { throw; }
        catch (const ReplayError& e) { code = e.code; what = e.what(); }
        catch (const std::filesystem::filesystem_error& e) { code = StatusCode::IoError; what = e.what(); }
        catch (const std::exception& e) { what = e.what(); }
        catch (...) {}
        last_status_ = CNDCAM_MAKE_ERROR(code, "FileReplay", what);
    }

    cndcam::Status last_status_ = cndcam::Status::Ok();
    bool raw_, opened_ = false, swap_ = false;
    std::string config_;
    cv::Mat left_, right_;
    cndcam::StereoIntrinsics intr_;
    uint64_t seq_ = 0;
    std::chrono::nanoseconds period_{};
    std::chrono::steady_clock::time_point next_;
#ifdef CNDCAM_DEMO_RAW_REPLAY
    cndcam::BayerPattern pattern_ = cndcam::BayerPattern::GRBG;
    std::unique_ptr<CndCamIsp> isp_;
    std::unique_ptr<DirectIsp> direct_isp_;
#endif
};
} // namespace

std::shared_ptr<cndcam::IStereoRawSource> makeFileReplaySource(
    bool before_isp, const std::string& isp_config) {
    return std::make_shared<FileReplaySource>(before_isp, isp_config);
}
