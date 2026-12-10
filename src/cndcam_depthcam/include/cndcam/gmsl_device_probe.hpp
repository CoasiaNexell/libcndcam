// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/export.hpp"
#include "cndcam/stereo_capabilities.hpp"
#include <string>
#include <vector>

namespace cndcam {
// GMSL (CNS) device queries: what a CNS node offers, asked of its driver
// without opening a stereo source. The GMSL counterpart of usb_device_probe.hpp
// (CND); v4l2_device_probe.hpp lists capture nodes of any kind.

// The s5k3lu sensor modes a CNS node offers, read from its driver
// (VIDIOC_ENUM_FRAMESIZES and VIDIOC_ENUM_FRAMEINTERVALS), so the sizes and
// rates follow the driver's support list rather than a copy of it. The node is
// only queried, not opened for capture, so this works before a mode is chosen.
//
// The frame-size order is taken as the sensor_mode index; the s5k3lu driver
// lists its modes in that order. The window origins (read_x, read_y) are not
// in what V4L2 reports and come from a measured table matched by size; a size
// that table does not know gets -1.
//
// Empty when the node cannot be opened, has no sensor_mode control (a UVC
// camera), lists no discrete sizes, or the build is not Linux.
CNDCAM_API std::vector<StereoSensorMode> queryCnsSensorModes(const std::string& device);

// The one mode in `modes` with this size and rate, or nullptr when none or
// more than one matches.
CNDCAM_API const StereoSensorMode* findSensorMode(const std::vector<StereoSensorMode>& modes,
                                                  int width, int height, int fps);
} // namespace cndcam
