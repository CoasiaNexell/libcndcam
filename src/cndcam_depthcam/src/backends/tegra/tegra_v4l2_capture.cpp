// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "tegra_v4l2_capture.hpp"

#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <string>
#include <vector>

namespace cndcam {
namespace {

int xioctl(int fd, unsigned long request, void* argument) {
    int result;
    do {
        result = ioctl(fd, request, argument);
    } while (result < 0 && errno == EINTR);
    return result;
}

uint64_t timestampNs(const timeval& timestamp) {
    return static_cast<uint64_t>(timestamp.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(timestamp.tv_usec) * 1000ULL;
}

uint64_t steadyNowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count());
}

// Best-effort control write. Sensors that do not implement a control are the
// normal case for the UYVY capture cards this class was written for, so a
// failure here is not an error -- only Tegra VI sensors need these.
bool setControl(int fd, uint32_t id, int64_t value) {
    v4l2_control control{};
    control.id = id;
    control.value = static_cast<int32_t>(value);
    if (xioctl(fd, VIDIOC_S_CTRL, &control) == 0) return true;
    // 64-bit controls (sensor_mode, frame_rate) reject VIDIOC_S_CTRL.
    v4l2_ext_control ext{};
    ext.id = id;
    ext.value64 = value;
    v4l2_ext_controls exts{};
    exts.ctrl_class = V4L2_CTRL_ID2CLASS(id);
    exts.count = 1;
    exts.controls = &ext;
    return xioctl(fd, VIDIOC_S_EXT_CTRLS, &exts) == 0;
}

bool getControl(int fd, uint32_t id, int64_t& value) {
    v4l2_control control{};
    control.id = id;
    if (xioctl(fd, VIDIOC_G_CTRL, &control) == 0) {
        value = control.value;
        return true;
    }
    v4l2_ext_control ext{};
    ext.id = id;
    v4l2_ext_controls exts{};
    exts.ctrl_class = V4L2_CTRL_ID2CLASS(id);
    exts.count = 1;
    exts.controls = &ext;
    if (xioctl(fd, VIDIOC_G_EXT_CTRLS, &exts) != 0) return false;
    value = ext.value64;
    return true;
}

// Reads a control's advertised range. Returns false when the driver has no
// such control, which is the only reliable way to tell a Tegra VI node from a
// UVC one.
//
// VIDIOC_QUERY_EXT_CTRL rather than VIDIOC_QUERYCTRL: sensor_mode is a 64-bit
// control, and the older ioctl zeroes minimum/maximum for those instead of
// filling them in, which would report a single mode on a device that has many.
bool queryControlRange(int fd, uint32_t id, TegraControlRange& range) {
    v4l2_query_ext_ctrl query{};
    query.id = id;
    if (xioctl(fd, VIDIOC_QUERY_EXT_CTRL, &query) < 0) return false;
    if (query.flags & V4L2_CTRL_FLAG_DISABLED) return false;
    range.min = query.minimum;
    range.max = query.maximum;
    range.step = static_cast<int64_t>(query.step);
    range.def = query.default_value;
    return range.max >= range.min;
}

// Tegra camera controls, from tegra-v4l2-camera.h. Declared here so this file
// keeps building against kernel headers that do not ship it.
constexpr uint32_t kCtrlSensorMode  = 0x009a2008;
constexpr uint32_t kCtrlGain        = 0x009a2009;
constexpr uint32_t kCtrlExposure    = 0x009a200a;   // microseconds
constexpr uint32_t kCtrlFrameRate   = 0x009a200b;
constexpr uint32_t kCtrlBypassMode  = 0x009a2064;
// Manual gain/exposure are ignored until this is set: with it clear the
// sensor driver keeps applying the mode's own values and a write to gain or
// exposure reads back fine while changing nothing on screen. It also resets
// to 0 on every boot, so it has to be set again per session.
constexpr uint32_t kCtrlOverrideEnable = 0x009a2065;
// The camera board's temperature sensor, milli-degrees Celsius, read from the sensor
// on each get (a volatile control). CS boards only, and on one node.
constexpr uint32_t kCtrlBoardTemperature = 0x009a2200;

constexpr float msbAlignedWhite(uint32_t bits) {
    return static_cast<float>(((1u << bits) - 1u) << (16u - bits));
}

constexpr TegraRawFormat bayer16(uint32_t bits, TegraRawFormat::Cfa cfa) {
    return TegraRawFormat{true, static_cast<int>(bits), msbAlignedWhite(bits), cfa};
}

TegraRawFormat describeRawFormat(uint32_t fourcc) {
    using Cfa = TegraRawFormat::Cfa;
    switch (fourcc) {
    case V4L2_PIX_FMT_SGBRG10: return bayer16(10, Cfa::GBRG);
    case V4L2_PIX_FMT_SBGGR10: return bayer16(10, Cfa::BGGR);
    case V4L2_PIX_FMT_SRGGB10: return bayer16(10, Cfa::RGGB);
    case V4L2_PIX_FMT_SGRBG10: return bayer16(10, Cfa::GRBG);
    case V4L2_PIX_FMT_SGBRG12: return bayer16(12, Cfa::GBRG);
    case V4L2_PIX_FMT_SBGGR12: return bayer16(12, Cfa::BGGR);
    case V4L2_PIX_FMT_SRGGB12: return bayer16(12, Cfa::RGGB);
    case V4L2_PIX_FMT_SGRBG12: return bayer16(12, Cfa::GRBG);
    case V4L2_PIX_FMT_SGBRG16: return bayer16(16, Cfa::GBRG);
    case V4L2_PIX_FMT_SBGGR16: return bayer16(16, Cfa::BGGR);
    case V4L2_PIX_FMT_SRGGB16: return bayer16(16, Cfa::RGGB);
    case V4L2_PIX_FMT_SGRBG16: return bayer16(16, Cfa::GRBG);
    default: return TegraRawFormat{};
    }
    // 8-bit Bayer is deliberately absent: consumers read samples as uint16_t,
    // so a one-byte format would come out shifted by half a pixel.
}

std::string sysfsName(const std::string& node) {
    std::ifstream f("/sys/class/video4linux/" + node + "/name");
    std::string name;
    std::getline(f, name);
    return name;
}

// The Tegra VI names its node "vi-output, <sensor>", and the sensor's subdev
// carries exactly that <sensor> name ("s5k3lu 9-0011"): bus plus address,
// stable across reboots, unlike the subdev's number. The balance controls are
// only on the subdev -- the VI copied the control handler before the driver
// added them.
int openSensorSubdev(const std::string& video_path) {
    const std::string video = video_path.substr(video_path.find_last_of('/') + 1);
    const std::string vi = sysfsName(video);
    const size_t comma = vi.find(", ");
    if (comma == std::string::npos) return -1;
    const std::string sensor = vi.substr(comma + 2);
    DIR* dir = opendir("/sys/class/video4linux");
    if (!dir) return -1;
    int fd = -1;
    while (dirent* e = readdir(dir)) {
        const std::string node = e->d_name;
        if (node.rfind("v4l-subdev", 0) != 0 || sysfsName(node) != sensor) continue;
        fd = ::open(("/dev/" + node).c_str(), O_RDWR);
        break;
    }
    closedir(dir);
    return fd;
}

uint32_t sensorControlId(TegraV4l2Capture::SensorControl which) {
    return which == TegraV4l2Capture::SensorControl::Gain ? kCtrlGain : kCtrlExposure;
}

} // namespace

struct TegraV4l2Capture::Impl {
    struct Mapping {
        void* data = MAP_FAILED;
        size_t size = 0;
        int dmabuf_fd = -1;   // VIDIOC_EXPBUF, open(..., export_dmabuf).
    };

    int fd = -1;
    bool streaming = false;
    int width = 0;
    int height = 0;
    int bytes_per_line = 0;
    uint32_t pixel_format = 0;
    TegraRawFormat raw_format{};   // Filled from pixel_format once, at open().
    double actual_fps = 0.0;
    int requested_fps = 0;      // open()'s fps; start() writes it again.
    int sensor_mode_min = 0;
    int sensor_mode_max = -1;   // max < min means the control is not there.
    int sensor_mode = -1;       // What the driver reports after open().
    bool override_enabled = false;   // Whether this session turned override_enable on.
    int warmup_frames = 2;
    int warmup_remaining = 0;
    // Buffers dequeued and not yet given back. The driver refills only what
    // it holds, so this is capped well below the queue depth -- see maxHeld().
    // Atomic because dequeue() and release() may sit on different threads.
    std::atomic<int> held_count{0};
    // The sensor subdev, where the per-colour balance lives. Found and opened
    // on first use; -2 until then, -1 when there is none.
    std::string video_path;
    int subdev_fd = -2;
    std::vector<Mapping> mappings;
    std::string error;

    bool fail(const char* operation) {
        error = std::string(operation) + ": " + std::strerror(errno);
        return false;
    }
    int subdev() {
        if (subdev_fd == -2) subdev_fd = openSensorSubdev(video_path);
        return subdev_fd;
    }
};

TegraV4l2Capture::TegraV4l2Capture() : impl_(std::make_unique<Impl>()) {}
TegraV4l2Capture::~TegraV4l2Capture() { close(); }

bool TegraV4l2Capture::open(const std::string& path, int width, int height, int fps,
                             int sensor_mode, int warmup_frames, bool export_dmabuf) {
    close();
    impl_->warmup_frames = warmup_frames > 0 ? warmup_frames : 0;
    impl_->error.clear();
    impl_->video_path = path;
    impl_->fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK);
    if (impl_->fd < 0) return impl_->fail("open");

    v4l2_capability capability{};
    if (xioctl(impl_->fd, VIDIOC_QUERYCAP, &capability) < 0) {
        impl_->fail("VIDIOC_QUERYCAP");
        close();
        return false;
    }
    const uint32_t caps = capability.device_caps != 0
                              ? capability.device_caps
                              : capability.capabilities;
    if ((caps & V4L2_CAP_VIDEO_CAPTURE) == 0 ||
        (caps & V4L2_CAP_STREAMING) == 0) {
        errno = ENOTSUP;
        impl_->fail("unsupported V4L2 capability");
        close();
        return false;
    }

    // Order matters on Tegra VI: the sensor mode fixes the geometry, and
    // VIDIOC_S_FMT afterwards only confirms it. Setting the format first
    // succeeds and then reports the mode's resolution instead of the requested
    // one. bypass_mode has to be cleared too -- Argus leaves it set, and a
    // sensor left in bypass streams nothing through the VI capture nodes.
    TegraControlRange mode_range;
    if (queryControlRange(impl_->fd, kCtrlSensorMode, mode_range)) {
        impl_->sensor_mode_min = static_cast<int>(mode_range.min);
        impl_->sensor_mode_max = static_cast<int>(mode_range.max);
    }
    if (sensor_mode >= 0) setControl(impl_->fd, kCtrlSensorMode, sensor_mode);
    int64_t active_mode = 0;
    if (getControl(impl_->fd, kCtrlSensorMode, active_mode)) {
        impl_->sensor_mode = static_cast<int>(active_mode);
    }
    setControl(impl_->fd, kCtrlBypassMode, 0);
    // Written here for the control's own sake -- it is what a caller reading
    // it back expects -- but it does not reach the sensor; see start().
    if (fps > 0) setControl(impl_->fd, kCtrlFrameRate, static_cast<int64_t>(fps) * 1000000);
    impl_->requested_fps = fps;

    // Pick from what the device advertises, not from what VIDIOC_S_FMT accepts.
    // The Tegra VI driver stores an unsupported fourcc and reports it back
    // unchanged, so trusting S_FMT's echo silently selects a format the sensor
    // never produces -- Bayer data then gets read as YUYV, which is how this
    // first showed up: a green picture and no error anywhere.
    std::vector<uint32_t> supported;
    for (uint32_t index = 0;; ++index) {
        v4l2_fmtdesc description{};
        description.index = index;
        description.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(impl_->fd, VIDIOC_ENUM_FMT, &description) < 0) break;
        supported.push_back(description.pixelformat);
    }
    const auto advertised = [&supported](uint32_t fourcc) {
        return std::find(supported.begin(), supported.end(), fourcc) != supported.end();
    };

    // Formats a consumer can be handed, most preferred first.
    static const uint32_t kCandidates[] = {
        V4L2_PIX_FMT_UYVY,     V4L2_PIX_FMT_YUYV,
        V4L2_PIX_FMT_SGBRG10,  V4L2_PIX_FMT_SBGGR10,
        V4L2_PIX_FMT_SRGGB10,  V4L2_PIX_FMT_SGRBG10,
        V4L2_PIX_FMT_SGBRG12,  V4L2_PIX_FMT_SBGGR12,
        V4L2_PIX_FMT_SRGGB12,  V4L2_PIX_FMT_SGRBG12,
        V4L2_PIX_FMT_SGBRG16,  V4L2_PIX_FMT_SBGGR16,
        V4L2_PIX_FMT_SRGGB16,  V4L2_PIX_FMT_SGRBG16,
    };
    v4l2_format format{};
    bool negotiated = false;
    bool busy = false;   // S_FMT refused with EBUSY: another process is streaming
    for (const uint32_t candidate : kCandidates) {
        if (!supported.empty() && !advertised(candidate)) continue;
        v4l2_format attempt{};
        attempt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        attempt.fmt.pix.width = width;
        attempt.fmt.pix.height = height;
        attempt.fmt.pix.pixelformat = candidate;
        attempt.fmt.pix.field = V4L2_FIELD_NONE;
        if (xioctl(impl_->fd, VIDIOC_S_FMT, &attempt) < 0) {
            busy = busy || errno == EBUSY;
            continue;
        }
        if (attempt.fmt.pix.pixelformat != candidate) continue;
        format = attempt;
        negotiated = true;
        break;
    }
    if (!negotiated) {
        // A node another process is streaming from refuses every format with
        // EBUSY; say so rather than blame the format.
        errno = busy ? EBUSY : ENOTSUP;
        impl_->fail(busy ? "set format (is another process using the camera?)"
                         : "unsupported pixel format");
        close();
        return false;
    }
    impl_->width = static_cast<int>(format.fmt.pix.width);
    impl_->height = static_cast<int>(format.fmt.pix.height);
    impl_->bytes_per_line = static_cast<int>(format.fmt.pix.bytesperline);
    impl_->pixel_format = format.fmt.pix.pixelformat;
    impl_->raw_format = describeRawFormat(impl_->pixel_format);

    v4l2_streamparm stream_params{};
    stream_params.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    stream_params.parm.capture.timeperframe.numerator = 1;
    stream_params.parm.capture.timeperframe.denominator = fps > 0 ? fps : 30;
    if (xioctl(impl_->fd, VIDIOC_S_PARM, &stream_params) < 0) {
        impl_->fail("VIDIOC_S_PARM");
        close();
        return false;
    }
    if (xioctl(impl_->fd, VIDIOC_G_PARM, &stream_params) == 0) {
        const auto& timeperframe = stream_params.parm.capture.timeperframe;
        if (timeperframe.numerator != 0) {
            impl_->actual_fps = static_cast<double>(timeperframe.denominator) /
                                static_cast<double>(timeperframe.numerator);
        }
    }

    v4l2_requestbuffers request{};
    request.count = 4;
    request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    request.memory = V4L2_MEMORY_MMAP;
    if (xioctl(impl_->fd, VIDIOC_REQBUFS, &request) < 0 || request.count < 2) {
        impl_->fail("VIDIOC_REQBUFS");
        close();
        return false;
    }

    impl_->mappings.resize(request.count);
    for (uint32_t index = 0; index < request.count; ++index) {
        v4l2_buffer buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = index;
        if (xioctl(impl_->fd, VIDIOC_QUERYBUF, &buffer) < 0) {
            impl_->fail("VIDIOC_QUERYBUF");
            close();
            return false;
        }
        Impl::Mapping& mapping = impl_->mappings[index];
        mapping.size = buffer.length;
        mapping.data = mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE,
                            MAP_SHARED, impl_->fd, buffer.m.offset);
        if (mapping.data == MAP_FAILED) {
            impl_->fail("mmap");
            close();
            return false;
        }
        // For a consumer that reads the buffer through its dma_buf rather than
        // the mapping. Read-write, or CUDA will not register the import.
        if (export_dmabuf && impl_->raw_format.valid) {
            v4l2_exportbuffer exported{};
            exported.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            exported.index = index;
            exported.flags = O_RDWR | O_CLOEXEC;
            if (xioctl(impl_->fd, VIDIOC_EXPBUF, &exported) == 0) mapping.dmabuf_fd = exported.fd;
        }
        if (xioctl(impl_->fd, VIDIOC_QBUF, &buffer) < 0) {
            impl_->fail("VIDIOC_QBUF");
            close();
            return false;
        }
    }
    return true;
}

bool TegraV4l2Capture::start() {
    if (impl_->fd < 0) return false;
    if (impl_->streaming) return true;
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(impl_->fd, VIDIOC_STREAMON, &type) < 0) {
        return impl_->fail("VIDIOC_STREAMON");
    }
    impl_->streaming = true;
    impl_->warmup_remaining = impl_->warmup_frames;
    // The Tegra sensor driver programs the mode's own frame length on
    // STREAMON, so a frame_rate written before it -- open() writes one -- is
    // overwritten and the mode runs at its full rate whatever was asked.
    // MEASURED on the s5k3lu: mode 3 (1920x1080) with frame_rate 15 streamed at 30.01 fps;
    // the same write made while streaming took effect within two frames. So
    // it goes out again now, by way of a neighbour: the control framework
    // skips a value equal to the one it holds, and it holds open()'s.
    if (impl_->requested_fps > 0) {
        const int64_t rate = static_cast<int64_t>(impl_->requested_fps) * 1000000;
        TegraControlRange range;
        if (queryControlRange(impl_->fd, kCtrlFrameRate, range)) {
            setControl(impl_->fd, kCtrlFrameRate, rate + 1 <= range.max ? rate + 1 : rate - 1);
            setControl(impl_->fd, kCtrlFrameRate, rate);
        }
    }
    return true;
}

void TegraV4l2Capture::stop() {
    if (impl_->streaming && impl_->fd >= 0) {
        v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        xioctl(impl_->fd, VIDIOC_STREAMOFF, &type);
    }
    impl_->streaming = false;
}

int TegraV4l2Capture::maxHeld() const {
    // All but one.
    //
    // A pipeline that hands a buffer between stages has three out per device at
    // a time: one published and waiting to be paired, one a stage is working
    // on, and one arriving. Half the queue allowed two, and the third hold
    // failed with EBUSY -- intermittently, because it depends on how far the
    // stages have drifted apart.
    //
    // Leaving the driver one is enough to keep it filling, and deliberately
    // not more: raising the queue instead (six buffers, three held) let the
    // driver get far enough ahead that the two eyes paired a whole frame
    // apart, which is the thing the pairing stage exists to prevent.
    const int total = impl_ ? static_cast<int>(impl_->mappings.size()) : 0;
    return total > 1 ? total - 1 : 0;
}

int TegraV4l2Capture::held() const { return impl_ ? impl_->held_count.load() : 0; }

bool TegraV4l2Capture::dequeue(TegraV4l2Held& held, int timeout_ms) {
    held = TegraV4l2Held{};
    if (!impl_->streaming) return false;
    if (impl_->held_count >= maxHeld()) {
        errno = EBUSY;
        return impl_->fail("all the V4L2 buffers this may hold are already out");
    }
    held.wait_started_ns = steadyNowNs();

    // Dequeue one buffer, or fail. Split out because the loop below needs to
    // do it both blocking (waiting for the next frame) and not (checking
    // whether another one is already sitting in the queue).
    const auto dq = [&](v4l2_buffer& buffer, int wait_ms) {
        pollfd poll_fd{impl_->fd, POLLIN, 0};
        const int poll_result = poll(&poll_fd, 1, wait_ms);
        if (poll_result <= 0) {
            if (poll_result == 0) errno = ETIMEDOUT;
            return false;
        }
        buffer = v4l2_buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buffer.memory = V4L2_MEMORY_MMAP;
        return xioctl(impl_->fd, VIDIOC_DQBUF, &buffer) == 0;
    };
    const auto rq = [&](v4l2_buffer& buffer) {
        return xioctl(impl_->fd, VIDIOC_QBUF, &buffer) == 0;
    };

    v4l2_buffer buffer{};
    if (!dq(buffer, timeout_ms)) return impl_->fail("VIDIOC_DQBUF");

    // Two reasons to drop a buffer and take the next one, and neither is worth
    // a conversion pass:
    //
    //   * The VI flags the first frame of every stream, and around half the
    //     time that frame is also shifted by one line, which inverts the Bayer
    //     phase and turns the picture magenta.
    //   * V4L2 dequeues oldest-first, so a consumer that fell behind would
    //     otherwise read a frame as stale as its own backlog. Draining to the
    //     newest is what keeps latency independent of consumer speed.
    //
    // The bound is the queue depth: there is nothing older than that to drop,
    // and it stops a device that reports ready without ever emptying from
    // spinning here.
    const int max_drops = static_cast<int>(impl_->mappings.size()) + impl_->warmup_frames;
    int dropped = 0;
    for (; dropped < max_drops; ++dropped) {
        const bool unusable = impl_->warmup_remaining > 0 ||
                              (buffer.flags & V4L2_BUF_FLAG_ERROR) != 0;
        if (!unusable) {
            // Keep this one unless a newer one is already waiting.
            v4l2_buffer newer{};
            if (!dq(newer, 0)) break;
            if (!rq(buffer)) return impl_->fail("VIDIOC_QBUF");
            buffer = newer;
            continue;
        }
        if (impl_->warmup_remaining > 0) --impl_->warmup_remaining;
        v4l2_buffer next{};
        const bool have_next = dq(next, timeout_ms);
        if (!rq(buffer)) return impl_->fail("VIDIOC_QBUF");
        if (!have_next) return impl_->fail("VIDIOC_DQBUF");
        buffer = next;
    }

    if (buffer.index >= impl_->mappings.size()) {
        errno = EIO;
        return impl_->fail("invalid V4L2 buffer index");
    }

    held.index = static_cast<int>(buffer.index);
    held.dropped = dropped;
    held.dequeued_ns = steadyNowNs();
    held.timestamp_ns = timestampNs(buffer.timestamp);
    held.sequence = buffer.sequence;
    held.monotonic_timestamp =
        (buffer.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) ==
        V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
    ++impl_->held_count;
    return true;
}

void TegraV4l2Capture::release(TegraV4l2Held& held) {
    if (!impl_ || !held.valid()) return;
    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    buffer.index = static_cast<uint32_t>(held.index);
    // A failed requeue loses the buffer for the session, so it is reported --
    // but there is nothing to do about it here, and refusing to clear the
    // handle would only lose it twice.
    if (xioctl(impl_->fd, VIDIOC_QBUF, &buffer) != 0) impl_->fail("VIDIOC_QBUF");
    if (impl_->held_count > 0) --impl_->held_count;
    held = TegraV4l2Held{};
}

TegraV4l2Buffer TegraV4l2Capture::buffer(int index) const {
    TegraV4l2Buffer out;
    if (index < 0 || static_cast<size_t>(index) >= impl_->mappings.size()) return out;
    const Impl::Mapping& m = impl_->mappings[index];
    if (m.data == MAP_FAILED) return out;
    out.data = m.data;
    out.size = m.size;
    out.dmabuf_fd = m.dmabuf_fd;
    return out;
}

int TegraV4l2Capture::bufferCount() const { return static_cast<int>(impl_->mappings.size()); }

bool probeSensorMode(const std::string& path, int& mode) {
    const int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) return false;
    std::int64_t value = 0;
    const bool ok = getControl(fd, kCtrlSensorMode, value);
    if (ok) mode = static_cast<int>(value);
    ::close(fd);
    return ok;
}

std::vector<TegraSensorModeInfo> querySensorModes(const std::string& path) {
    std::vector<TegraSensorModeInfo> modes;
    const int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) return modes;
    v4l2_query_ext_ctrl control{};
    control.id = kCtrlSensorMode;
    v4l2_fmtdesc format{};
    format.index = 0;
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (::ioctl(fd, VIDIOC_QUERY_EXT_CTRL, &control) == 0 &&
        ::ioctl(fd, VIDIOC_ENUM_FMT, &format) == 0) {
        for (__u32 i = 0;; ++i) {
            v4l2_frmsizeenum size{};
            size.index = i;
            size.pixel_format = format.pixelformat;
            if (::ioctl(fd, VIDIOC_ENUM_FRAMESIZES, &size) < 0) break;
            // Index i has to stay the sensor_mode; a non-discrete entry means
            // this is not the driver this reads, so number nothing.
            if (size.type != V4L2_FRMSIZE_TYPE_DISCRETE) { modes.clear(); break; }
            TegraSensorModeInfo mode;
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
            modes.push_back(std::move(mode));
        }
    }
    ::close(fd);
    return modes;
}

void TegraV4l2Capture::close() {
    if (!impl_) return;
    stop();
    for (const Impl::Mapping& mapping : impl_->mappings) {
        if (mapping.dmabuf_fd >= 0) ::close(mapping.dmabuf_fd);
        if (mapping.data != MAP_FAILED) munmap(mapping.data, mapping.size);
    }
    impl_->mappings.clear();
    // Hand the sensor back the way it was found. override_enable is sticky
    // until reboot, so leaving it set would make the next run -- or another
    // process -- inherit this session's manual gain and exposure.
    if (impl_->override_enabled && impl_->fd >= 0) {
        setControl(impl_->fd, kCtrlOverrideEnable, 0);
    }
    impl_->override_enabled = false;
    impl_->sensor_mode_min = 0;
    impl_->sensor_mode_max = -1;
    impl_->sensor_mode = -1;
    if (impl_->subdev_fd >= 0) ::close(impl_->subdev_fd);
    impl_->subdev_fd = -2;
    if (impl_->fd >= 0) ::close(impl_->fd);
    impl_->fd = -1;
}

bool TegraV4l2Capture::isOpen() const { return impl_->fd >= 0 && impl_->streaming; }

int TegraV4l2Capture::width() const { return impl_ ? impl_->width : 0; }
int TegraV4l2Capture::height() const { return impl_ ? impl_->height : 0; }
int TegraV4l2Capture::bytesPerLine() const { return impl_ ? impl_->bytes_per_line : 0; }
uint32_t TegraV4l2Capture::pixelFormat() const { return impl_ ? impl_->pixel_format : 0; }
const TegraRawFormat& TegraV4l2Capture::rawFormat() const { return impl_->raw_format; }
double TegraV4l2Capture::actualFps() const { return impl_->actual_fps; }

std::string TegraV4l2Capture::pixelFormatName() const {
    if (!impl_ || impl_->pixel_format == 0) return {};
    const uint32_t f = impl_->pixel_format;
    if (impl_->raw_format.valid) {
        using Cfa = TegraRawFormat::Cfa;
        const Cfa p = impl_->raw_format.cfa;
        const char* cfa = p == Cfa::RGGB ? "RGGB"
                        : p == Cfa::GRBG ? "GRBG"
                        : p == Cfa::GBRG ? "GBRG"
                                         : "BGGR";
        return std::string(cfa) + " " + std::to_string(impl_->raw_format.bits) + "-bit";
    }
    const char fourcc[] = {static_cast<char>(f & 0xff), static_cast<char>((f >> 8) & 0xff),
                           static_cast<char>((f >> 16) & 0xff),
                           static_cast<char>((f >> 24) & 0xff), '\0'};
    return fourcc;
}

bool TegraV4l2Capture::sensorControl(SensorControl which, int& value) const {
    if (impl_->fd < 0) return false;
    int64_t raw = 0;
    if (!getControl(impl_->fd, sensorControlId(which), raw)) return false;
    value = static_cast<int>(raw);
    return true;
}

bool TegraV4l2Capture::sensorControlRange(SensorControl which, TegraControlRange& range) const {
    if (impl_->fd < 0) return false;
    return queryControlRange(impl_->fd, sensorControlId(which), range);
}

bool TegraV4l2Capture::hasBoardTemperature() const {
    if (impl_->fd < 0) return false;
    v4l2_query_ext_ctrl query{};
    query.id = kCtrlBoardTemperature;
    return xioctl(impl_->fd, VIDIOC_QUERY_EXT_CTRL, &query) == 0 &&
           !(query.flags & V4L2_CTRL_FLAG_DISABLED);
}

int TegraV4l2Capture::boardTemperature(int& millicelsius) const {
    if (impl_->fd < 0) return ENODEV;
    // Not getControl(): it drops the errno, which tells a missing sensor from
    // a failed read, and its fallback reads value64, which leaves a 32-bit
    // control's negative reading unsigned.
    v4l2_ext_control ext{};
    ext.id = kCtrlBoardTemperature;
    v4l2_ext_controls exts{};
    exts.ctrl_class = V4L2_CTRL_ID2CLASS(kCtrlBoardTemperature);
    exts.count = 1;
    exts.controls = &ext;
    if (xioctl(impl_->fd, VIDIOC_G_EXT_CTRLS, &exts) != 0) return errno != 0 ? errno : EIO;
    millicelsius = ext.value;
    return 0;
}

bool TegraV4l2Capture::setSensorControl(SensorControl which, int value) {
    if (impl_->fd < 0) return false;
    // Without override_enable the write succeeds and reads back, but the
    // sensor keeps running on the mode's own values, so turn it on before the
    // first manual write rather than leaving a slider that does nothing.
    if (!impl_->override_enabled) {
        impl_->override_enabled = setControl(impl_->fd, kCtrlOverrideEnable, 1);
    }
    // The V4L2 control framework does not call the driver for a value equal
    // to the one it holds, and the one it holds need not be on the sensor: a
    // write made while override_enable was off -- by v4l2-ctl, or by a
    // previous session before its close() -- is stored and never applied.
    // Measured: exposure preset to 33000 that way, then 33000 written here,
    // and the frame stayed on the mode's 8334 us default for as long as it
    // ran. So an unchanged value goes out by way of its neighbour, which the
    // framework cannot skip; one step of exposure is one microsecond.
    const uint32_t id = sensorControlId(which);
    int64_t held = 0;
    TegraControlRange range;
    if (getControl(impl_->fd, id, held) && held == value &&
        queryControlRange(impl_->fd, id, range)) {
        const int64_t step = std::max<int64_t>(1, range.step);
        const int64_t neighbour = value + step <= range.max ? value + step : value - step;
        setControl(impl_->fd, id, neighbour);
    }
    return setControl(impl_->fd, id, value);
}

bool TegraV4l2Capture::sensorMode(int& mode) const {
    if (impl_->sensor_mode < 0) return false;
    mode = impl_->sensor_mode;
    return true;
}

bool TegraV4l2Capture::sensorModeRange(int& min, int& max) const {
    if (impl_->sensor_mode_max < impl_->sensor_mode_min) return false;
    min = impl_->sensor_mode_min;
    max = impl_->sensor_mode_max;
    return true;
}

bool TegraV4l2Capture::setSensorBalance(int red, int blue) {
    if (!impl_ || impl_->fd < 0) return false;
    const int fd = impl_->subdev();
    return fd >= 0 && setControl(fd, V4L2_CID_RED_BALANCE, red) &&
           setControl(fd, V4L2_CID_BLUE_BALANCE, blue);
}

bool TegraV4l2Capture::sensorBalance(int& red, int& blue) {
    if (!impl_ || impl_->fd < 0) return false;
    const int fd = impl_->subdev();
    if (fd < 0) return false;
    int64_t r = 0, b = 0;
    if (!getControl(fd, V4L2_CID_RED_BALANCE, r) || !getControl(fd, V4L2_CID_BLUE_BALANCE, b))
        return false;
    red = static_cast<int>(r);
    blue = static_cast<int>(b);
    return true;
}

bool TegraV4l2Capture::sensorSubdevControl(uint32_t id, int& value) {
    if (!impl_ || impl_->fd < 0) return false;
    const int fd = impl_->subdev();
    int64_t v = 0;
    if (fd < 0 || !getControl(fd, id, v)) return false;
    value = static_cast<int>(v);
    return true;
}

bool TegraV4l2Capture::setSensorSubdevControl(uint32_t id, int value) {
    if (!impl_ || impl_->fd < 0) return false;
    const int fd = impl_->subdev();
    return fd >= 0 && setControl(fd, id, value);
}

const std::string& TegraV4l2Capture::lastError() const { return impl_->error; }

size_t TegraV4l2Capture::bufferBytes() const {
    size_t bytes = 0;
    for (const auto& mapping : impl_->mappings)
        if (mapping.data != MAP_FAILED) bytes += mapping.size;
    return bytes;
}

} // namespace cndcam
