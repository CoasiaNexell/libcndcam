// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/status.hpp"
#include <opencv2/core.hpp>
#include <string>

namespace cndcam_viewer {
struct CnsStartupConfig {
    int left_camera = 101;
    int right_camera = 100;
    std::string depth_engine = "nsdnet";
    float depth_threshold = 0.5f;
    // -1 (auto): the CNS session picks the mode matching width/height/fps from
    // the driver's list when it opens the camera. A number must be that mode.
    int sensor_mode = -1;
    int width = 1920;
    int height = 1080;
    int fps = 30;
    bool auto_apply = true;
};
struct ViewerStartupConfig {
    std::string session = "cns";
    CnsStartupConfig cns;
};

// cndcam_config.yaml, the first of: cli_path (--config), $CNDCAM_CONFIG, beside
// the executable, <prefix>/etc/cndcam/ of an installed viewer, the source
// tree's for a viewer run from the build tree. Empty when there is none.
std::string findViewerConfig(const std::string& cli_path = {});
// Omitted startup keys use built-in defaults. Failure leaves out unchanged and
// returns InvalidParam (bad content) or IoError (unreadable file) with the reason.
cndcam::Status parseViewerStartup(const cv::FileNode& root, ViewerStartupConfig& out);
cndcam::Status loadViewerStartup(const std::string& path, ViewerStartupConfig& out);
} // namespace cndcam_viewer
