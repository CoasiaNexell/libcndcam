// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/v4l2_device_probe.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdlib>

#if defined(__linux__)
#include <dirent.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace cndcam {

std::vector<V4l2DeviceInfo> probeV4l2CaptureDevices() {
    std::vector<V4l2DeviceInfo> result;
#if defined(__linux__)
    DIR* dir = opendir("/dev");
    if (!dir) return result;

    while (dirent* entry = readdir(dir)) {
        const std::string name = entry->d_name;
        if (name.rfind("video", 0) != 0) continue;
        const std::string index_str = name.substr(5);
        const bool all_digits = !index_str.empty() &&
            std::all_of(index_str.begin(), index_str.end(),
                        [](unsigned char c) { return std::isdigit(c); });
        if (!all_digits) continue;

        const std::string path = "/dev/" + name;
        const int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK);
        if (fd < 0) continue;

        v4l2_capability cap{};
        const bool queried = ::ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0;
        ::close(fd);
        if (!queried) continue;

        const uint32_t caps = cap.device_caps != 0 ? cap.device_caps : cap.capabilities;
        if ((caps & V4L2_CAP_VIDEO_CAPTURE) == 0 || (caps & V4L2_CAP_STREAMING) == 0) continue;

        V4l2DeviceInfo info;
        info.index = std::strtol(index_str.c_str(), nullptr, 10);
        info.path = path;
        info.driver = reinterpret_cast<const char*>(cap.driver);
        info.card = reinterpret_cast<const char*>(cap.card);
        result.push_back(std::move(info));
    }
    closedir(dir);

    std::sort(result.begin(), result.end(),
              [](const V4l2DeviceInfo& a, const V4l2DeviceInfo& b) { return a.index < b.index; });
#endif
    return result;
}

} // namespace cndcam
