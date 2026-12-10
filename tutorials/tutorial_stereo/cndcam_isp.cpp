// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam_isp.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace sw = nexell::swisp;

namespace {
using Clock = std::chrono::steady_clock;
double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
void require(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error("cndcam_isp: " + message);
}
template<class T>
T get(const cv::FileNode& node, const char* key, T fallback) {
    if (!node.empty() && !node[key].empty()) node[key] >> fallback;
    return fallback;
}
bool flag(const cv::FileNode& node, const char* key, bool fallback) {
    return get(node, key, fallback ? 1 : 0) != 0;
}
// The session's device output as the pipeline's view. Neither copies pixels
// nor transfers ownership: the slot belongs to the session's output ring.
cndcam::CudaImageBuffer deviceImage(const sw::Buffer& b) {
    require(b.kind == sw::Buffer::Kind::Native && b.native != nullptr, "ISP returned no device image");
    require(b.pitch <= static_cast<size_t>(std::numeric_limits<int>::max()), "invalid ISP device pitch");
    cndcam::CudaImageBuffer out;
    out.data = b.native;
    out.width = b.width;
    out.height = b.height;
    out.stride = static_cast<int>(b.pitch);
    out.format = cndcam::PixelFormat::BGR8;
    return out;
}
void setInput(sw::RawFrame& in, const cv::Mat& left, const cv::Mat& right, int width, int height) {
    const cv::Mat* raw[] = {&left, &right};
    for (int e = 0; e < 2; ++e) {
        require(raw[e]->type() == CV_16UC1 && raw[e]->size() == cv::Size(width, height),
                "Bayer16 dimensions/type mismatch");
        in.raw[e] = sw::Buffer::fromHost(raw[e]->data, width, height, raw[e]->step);
    }
}
// Keys the earlier direct-ISP replay read. The SW ISP takes the black level,
// gains and white level from the camera profile now, never from the caller.
void warnRetired(const cv::FileStorage& json) {
    for (const char* key : {"raw_black_level", "raw_white_level", "raw_gamma", "raw_gain_r",
                            "raw_gain_g", "raw_gain_b"}) {
        if (!json[key].empty())
            std::printf("[tutorial] %s is ignored: the SW ISP takes it from the camera profile\n", key);
    }
}
} // namespace

DirectIsp::DirectIsp(const cv::FileStorage& json, int width, int height, nexell::swisp::BayerPattern pattern,
                     const sw::ProfileParams& profile)
    : width_(width), height_(height) {
    warnRetired(json);
    sw::RawParams p;
    p.width = width;
    p.height = height;
    p.pattern = pattern;
    p.profile = profile;
    p.isp = sw::IspSession::defaultConfig(p.profile);
    p.isp.ae.enabled = false;
    p.isp.awb.enabled = false;
    p.isp.ccm.mode = sw::CcmMode::Off;
    p.isp.chroma_nr.enabled = false;
    p.isp.luma_nr.enabled = false;
    p.isp.sharpen.profile = sw::SharpenProfile::Off;
    // sensor_mode -1 with no corner field: no shading.
    sw::Status status;
    isp_ = sw::IspSession::openRaw(p, status);
    require(isp_ != nullptr, "SW ISP session: " + status.toString());
    std::printf("[tutorial] direct SW ISP: demosaic, profile black level, tone curve\n");
}

void DirectIsp::process(const cv::Mat& left_raw, const cv::Mat& right_raw,
                        cndcam::CudaImageBuffer& left, cndcam::CudaImageBuffer& right) {
    setInput(in_, left_raw, right_raw, width_, height_);
    sw::Frame out;
    const sw::Status s = isp_->process(in_, out);
    require(s.ok(), "direct ISP conversion: " + s.toString());
    left = deviceImage(out.image[0]);
    right = deviceImage(out.image[1]);
}

CndCamIsp::CndCamIsp(const cv::FileStorage& json, int width, int height, int sensor_mode,
                     nexell::swisp::BayerPattern pattern, const sw::ProfileParams& profile)
    : width_(width), height_(height) {
    warnRetired(json);
    // Capture-time metadata for a fixed snapshot, not commands sent to a
    // sensor.
    const auto cfg = json["cndcam_isp"];
    require(cfg.empty() || cfg.isMap(), "cndcam_isp must be an object");
    const int exposure = get(cfg, "exposure_us", 16667);
    // S5K3LU driver units, not a multiplier: 100 = x1, 1600 = x16.
    const int gain_units = get(cfg, "sensor_gain", 100);
    require(exposure > 0 && exposure <= 1000000, "exposure_us must be 1..1000000");
    require(gain_units >= 100 && gain_units <= 6400, "sensor_gain must be 100..6400 (100 = x1)");
    // WB is per eye in sensor register units (256 = unity); exposure and gain
    // are shared by the stereo pair, as in the paired exposure controller.
    const auto wb = cfg.empty() ? cv::FileNode() : cfg["white_balance"];
    require(wb.empty() || wb.isMap(), "white_balance must be an object");
    for (int e = 0; e < 2; ++e) {
        const auto eye = wb.empty() ? cv::FileNode() : wb[e == 0 ? "left" : "right"];
        require(eye.empty() || eye.isMap(), "white_balance eyes must be objects");
        sw::SensorState& s = in_.sensor[e];
        s.exposure_us = exposure;
        s.gain = gain_units;
        s.red_balance = get(eye, "red", 256);
        s.blue_balance = get(eye, "blue", 256);
        require(s.red_balance > 0 && s.red_balance <= 65535 && s.blue_balance > 0 &&
                s.blue_balance <= 65535, "white balance must be 1..65535 (256 = x1)");
    }

    // The CNS module's shipped settings, then the replay's overrides.
    sw::RawParams p;
    p.width = width;
    p.height = height;
    p.pattern = pattern;
    p.sensor_mode = sensor_mode;
    p.profile = profile;
    p.isp = sw::IspSession::defaultConfig(p.profile);
    sw::IspConfig& isp = p.isp;
    // No sensor, so no loop: a recording cannot be re-exposed.
    if (!cfg.empty() && (!cfg["auto_exposure"].empty() || !cfg["auto_white_balance"].empty()))
        std::printf("[cndcam_isp] auto_exposure/auto_white_balance ignored: the loops run only"
                    " on a live camera\n");
    if (!flag(cfg, "ccm", isp.ccm.mode != sw::CcmMode::Off)) isp.ccm.mode = sw::CcmMode::Off;
    const bool denoise_on = flag(cfg, "denoise", isp.chroma_nr.enabled);
    isp.chroma_nr.enabled = denoise_on;
    isp.luma_nr.enabled = flag(cfg, "luma_denoise", denoise_on && isp.luma_nr.enabled);
    const auto curve = get(cfg, "tone_curve",
                           std::string(isp.tone.curve == sw::ToneCurve::Srgb ? "srgb" : "gamma"));
    require(curve == "srgb" || curve == "gamma", "tone_curve must be srgb or gamma");
    isp.tone.curve = curve == "srgb" ? sw::ToneCurve::Srgb : sw::ToneCurve::Gamma;
    // Shading follows the sensor mode's readout window; a recording made in a
    // mode the profile does not describe gives the window directly.
    if (flag(cfg, "shading", true)) {
        p.shading_corner_field = get(cfg, "shading_corner_field", 0.0f);
        require(std::isfinite(p.shading_corner_field) && p.shading_corner_field >= 0 &&
                p.shading_corner_field <= 1, "invalid shading_corner_field");
    } else {
        p.sensor_mode = -1;
        p.shading_corner_field = 0.0f;
    }
    sw::Status status;
    isp_ = sw::IspSession::openRaw(p, status);
    require(isp_ != nullptr, "SW ISP session: " + status.toString());
    std::printf("[cndcam_isp] fixed snapshot: exposure=%dus gain=%d WB L=%d/%d R=%d/%d\n",
                exposure, gain_units, in_.sensor[0].red_balance, in_.sensor[0].blue_balance,
                in_.sensor[1].red_balance, in_.sensor[1].blue_balance);
    std::printf("[cndcam_isp] CCM=%d denoise=%d; Nexell SW ISP, no 3A loops (no sensor)\n",
                isp.ccm.mode != sw::CcmMode::Off, denoise_on);
}

void CndCamIsp::process(const cv::Mat& left_raw, const cv::Mat& right_raw,
                        cndcam::CudaImageBuffer& left, cndcam::CudaImageBuffer& right) {
    setInput(in_, left_raw, right_raw, width_, height_);
    const auto start = Clock::now();
    const sw::Status s = isp_->process(in_, last_);
    require(s.ok(), "ISP conversion: " + s.toString());
    isp_ms_ = elapsed(start);
    left = deviceImage(last_.image[0]);
    right = deviceImage(last_.image[1]);
}

bool CndCamIsp::reportFrame(double compute_ms) {
    // main calls this after the measured fourth pair. Guard against accidental
    // duplicate reports; printing is outside the timed processing blocks.
    if (reported_) return false;
    reported_ = true;
    std::printf("[cndcam_isp timing] measured pair: ISP (raw upload, both eyes) "
                "%.3f ms, compute %.3f ms; excludes file IO, GUI\n",
                isp_ms_, compute_ms);
    return true;
}
