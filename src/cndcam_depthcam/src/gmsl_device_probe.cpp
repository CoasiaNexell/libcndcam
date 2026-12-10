// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/gmsl_device_probe.hpp"

#include <algorithm>

#if defined(__linux__)
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace cndcam {
namespace {
#if defined(__linux__)
constexpr __u32 kCtrlSensorMode = 0x009a2008;   // Tegra camera framework's sensor_mode
#endif

// Where each window sits in the binned 2000x1500 frame. Every mode is a pure
// crop of it (scale 1.000). Driver 1.6.2 centres every window -- MEASURED
// 2026-10-22, both eyes, four frames each, within 0.1 px. The older driver
// read 1920x1440 at 40,14, 1280x960 at 360,262, 1280x720 at 360,382 and
// 640x480 at 684,502; a calibration still naming those windows is refused at
// open rather than rectifying a frame offset by up to 16 px. 4000x3000 is the
// full-resolution readout, a different scale, so it has no origin in that
// frame. Calibration files name the same windows; see CALIBRATION_FORMAT.md.
struct Window { int width, height, x, y; };
constexpr Window kS5k3luWindows[] = {
    {2000, 1500,   0,   0},
    {1920, 1440,  40,  30},
    {1920, 1080,  40, 210},
    {1280,  960, 360, 270},
    {1280,  720, 360, 390},
    { 640,  480, 680, 510},
};
} // namespace

std::vector<StereoSensorMode> queryCnsSensorModes(const std::string& device) {
    std::vector<StereoSensorMode> modes;
#if defined(__linux__)
    const int fd = ::open(device.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) return modes;
    // Only a node with the Tegra sensor_mode control has modes. A UVC camera
    // also lists sizes, but takes them from VIDIOC_S_FMT; listing those here
    // would have a caller pick a "mode" for it.
    v4l2_query_ext_ctrl control{};
    control.id = kCtrlSensorMode;
    if (::ioctl(fd, VIDIOC_QUERY_EXT_CTRL, &control) != 0) {
        ::close(fd);
        return modes;
    }
    // The s5k3lu node advertises one Bayer format; its sizes are the modes.
    v4l2_fmtdesc format{};
    format.index = 0;
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (::ioctl(fd, VIDIOC_ENUM_FMT, &format) == 0) {
        for (__u32 i = 0;; ++i) {
            v4l2_frmsizeenum size{};
            size.index = i;
            size.pixel_format = format.pixelformat;
            if (::ioctl(fd, VIDIOC_ENUM_FRAMESIZES, &size) < 0) break;
            // Index i must stay the sensor_mode; a non-discrete entry would
            // mean this is not the driver this reads, so stop rather than
            // number the rest wrongly.
            if (size.type != V4L2_FRMSIZE_TYPE_DISCRETE) { modes.clear(); break; }
            StereoSensorMode mode;
            mode.index = static_cast<int>(i);
            mode.width = static_cast<int>(size.discrete.width);
            mode.height = static_cast<int>(size.discrete.height);
            for (__u32 j = 0;; ++j) {
                v4l2_frmivalenum interval{};
                interval.index = j;
                interval.pixel_format = format.pixelformat;
                interval.width = size.discrete.width;
                interval.height = size.discrete.height;
                if (::ioctl(fd, VIDIOC_ENUM_FRAMEINTERVALS, &interval) < 0) break;
                if (interval.type != V4L2_FRMIVAL_TYPE_DISCRETE) break;
                const __u32 n = interval.discrete.numerator;
                if (n == 0) continue;
                mode.fps.push_back(static_cast<int>((interval.discrete.denominator + n / 2) / n));
            }
            std::sort(mode.fps.begin(), mode.fps.end());
            mode.fps.erase(std::unique(mode.fps.begin(), mode.fps.end()), mode.fps.end());
            for (const Window& w : kS5k3luWindows) {
                if (w.width != mode.width || w.height != mode.height) continue;
                mode.read_x = w.x;
                mode.read_y = w.y;
            }
            modes.push_back(std::move(mode));
        }
    }
    ::close(fd);
#else
    (void)device;
#endif
    return modes;
}

const StereoSensorMode* findSensorMode(const std::vector<StereoSensorMode>& modes,
                                       int width, int height, int fps) {
    const StereoSensorMode* found = nullptr;
    for (const auto& mode : modes) {
        if (mode.width != width || mode.height != height ||
            std::find(mode.fps.begin(), mode.fps.end(), fps) == mode.fps.end()) continue;
        if (found) return nullptr;
        found = &mode;
    }
    return found;
}
} // namespace cndcam
