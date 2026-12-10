// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "cndcam/image_buffer.hpp"
#include "nexell/swisp/session.hpp"
#include <opencv2/core.hpp>
#include <memory>
#include <string>

// Both classes run RAW-file replay through the Nexell SW ISP's public API: a
// RAW-mode nexell::swisp::IspSession. process() returns non-owning device
// views into the session's output ring; consume both eyes before the next
// process() call. No host BGR allocation or download occurs.

// Minimal ISP path: demosaic, the profile's black level and the tone curve;
// denoise, sharpen, shading, colour matrix and the 3A loops off.
class DirectIsp {
public:
    DirectIsp(const cv::FileStorage& json, int width, int height, nexell::swisp::BayerPattern pattern,
              const nexell::swisp::ProfileParams& profile);
    void process(const cv::Mat& left_raw, const cv::Mat& right_raw,
                 cndcam::CudaImageBuffer& left, cndcam::CudaImageBuffer& right);
private:
    std::unique_ptr<nexell::swisp::IspSession> isp_;
    nexell::swisp::RawFrame in_;
    int width_, height_;
};

// Fixed raw replay: the camera's full ISP at the sensor state the snapshot was
// shot at. The exposure and white balance loops do not run -- there is no
// sensor for them to move -- and the colour matrix is the calibration's for
// the recorded balance.
class CndCamIsp {
public:
    // The profile paths are already resolved relative to config.json.
    // Construction performs no frame timing.
    CndCamIsp(const cv::FileStorage& json, int width, int height, int sensor_mode,
              nexell::swisp::BayerPattern pattern, const nexell::swisp::ProfileParams& profile);
    void process(const cv::Mat& left_raw, const cv::Mat& right_raw,
                 cndcam::CudaImageBuffer& left, cndcam::CudaImageBuffer& right);
    // Print the most recently processed pair once; return false on later calls.
    bool reportFrame(double compute_ms);

private:
    std::unique_ptr<nexell::swisp::IspSession> isp_;
    nexell::swisp::RawFrame in_;   // The capture-time sensor state, fixed.
    nexell::swisp::Frame last_;
    int width_ = 0, height_ = 0;
    bool reported_ = false;
    double isp_ms_ = 0;   // Both eyes, raw upload to GPU completion, plus the loops.
};
