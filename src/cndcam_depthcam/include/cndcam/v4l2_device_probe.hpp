// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/export.hpp"
#include <string>
#include <vector>

namespace cndcam {

// One V4L2 video-capture node currently present on the system.
struct V4l2DeviceInfo {
    int         index = -1;  // e.g. 0 for /dev/video0
    std::string path;        // "/dev/video0"
    std::string driver;      // v4l2_capability.driver
    std::string card;        // v4l2_capability.card
};

// Enumerates /dev/video* nodes that support V4L2 video capture + streaming.
// Linux only, and deliberately so: GMSL cameras attach to the target board,
// so this path only ever has to work there. Returns an empty list elsewhere.
//
// GMSL/CSI cameras carry no USB VID:PID (see probeUsbDevices() for the USB
// case), so this is the closest equivalent available for them: it confirms a
// node exists and looks like a capture device, but not which physical camera
// model is attached, nor which node is "left" vs "right" -- that still needs
// a human to pick, or a fixed CSI-slot mapping once one exists.
CNDCAM_API std::vector<V4l2DeviceInfo> probeV4l2CaptureDevices();

} // namespace cndcam
