// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "cnd_usb_adapter.hpp"

#include "esp876/esp876_capture_win.hpp"
#include "esp876/esp876_controls_win.hpp"
#include "esp876/esp876_depth.hpp"
#include "esp876/esp876_flash.hpp"
#include "esp876/esp876_thermal_comp.hpp"
#include "esp876/esp876_xu.hpp"
#include "frame_internal.hpp"

#include "cndcam/device_calibration.hpp"
#include "cndcam/detail/portable_crt.hpp"
#include "cndcam/stereo_calibration.hpp"

#include <opencv2/imgcodecs.hpp>   // imdecode, for the MJPEG colour pin
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#if defined(__linux__)
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace cndcam {
namespace {

#if defined(__linux__) || defined(_WIN32)

#if defined(__linux__)
constexpr int kBufferCount = 4;
#endif
// Frames to look at before giving up on matching the two pins' counters. The
// pins start independently, and the gap is not always small: measured at 9 in an
// interleaved session, which the old bound of 8 could not close, so pairing gave
// up and grab() failed on a device that was streaming perfectly well.
constexpr int kSyncSearchFrames = 24;

#if defined(__linux__)
// One mmap'd V4L2 capture node.
class CaptureNode {
public:
    ~CaptureNode() { close(); }

    bool open(const std::string& path, int width, int height, int fps, bool mjpeg = false) {
        close();
        fd_ = ::open(path.c_str(), O_RDWR);
        if (fd_ < 0) {
            CNDCAM_MAKE_ERRNO(errno, "CndUsbAdapter", "open(" << path << "): " << std::strerror(errno));
            return false;
        }
        path_ = path;

        v4l2_format fmt{};
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = static_cast<__u32>(width);
        fmt.fmt.pix.height = static_cast<__u32>(height);
        // A YUYV label says nothing about content: UVC has no depth format
        // here, and the depth pin's 2 bytes per pixel happen to match, so the
        // payload is raw Z14/D11 carried under a YUYV label. MJPEG is the other
        // case -- a real JPEG stream, which only the colour pin ever offers, and
        // on a USB 2.0 link it is the only thing the colour pin offers.
        fmt.fmt.pix.pixelformat = mjpeg ? V4L2_PIX_FMT_MJPEG : V4L2_PIX_FMT_YUYV;
        fmt.fmt.pix.field = V4L2_FIELD_NONE;
        if (::ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "S_FMT " << width << "x" << height << " on " << path
                      << ": " << std::strerror(errno));
            close();
            return false;
        }
        width_ = static_cast<int>(fmt.fmt.pix.width);
        height_ = static_cast<int>(fmt.fmt.pix.height);
        // A silent downscale would move both the field of view and fx away from
        // whatever calibration the caller is using, so refuse it rather than let
        // plausible-looking depth come out of the wrong geometry.
        if (width_ != width || height_ != height) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "asked for " << width << "x" << height
                      << ", device chose " << width_ << "x" << height_ << "; refusing");
            close();
            return false;
        }
        if (width_ != width || height_ != height) {
            CNDCAM_LOG_WARN("CndUsbAdapter", path << " gave " << width_ << "x" << height_
                      << " for a requested " << width << "x" << height);
            close();
            return false;
        }

        mjpeg_ = mjpeg;

        // S_PARM is advisory: the driver may hold whatever rate the geometry
        // allows and report success anyway. So read it back and keep what the
        // link actually negotiated, because a caller that is told 30 and given 5
        // has no way to tell the difference from a stall.
        if (fps > 0) {
            v4l2_streamparm parm{};
            parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            parm.parm.capture.timeperframe.numerator = 1;
            parm.parm.capture.timeperframe.denominator = static_cast<__u32>(fps);
            ::ioctl(fd_, VIDIOC_S_PARM, &parm);
        }
        fps_ = fps;
        {
            v4l2_streamparm parm{};
            parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            if (::ioctl(fd_, VIDIOC_G_PARM, &parm) == 0) {
                const auto& tpf = parm.parm.capture.timeperframe;
                if (tpf.numerator > 0 && tpf.denominator > 0)
                    fps_ = static_cast<int>(tpf.denominator / tpf.numerator);
            }
        }
        if (fps > 0 && fps_ != fps) {
            CNDCAM_LOG_INFO("CndUsbAdapter", path << " asked for " << fps << " fps, negotiated "
                      << fps_);
        }

        v4l2_requestbuffers req{};
        req.count = kBufferCount;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (::ioctl(fd_, VIDIOC_REQBUFS, &req) < 0) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "REQBUFS on " << path << ": " << std::strerror(errno));
            close();
            return false;
        }
        maps_.assign(req.count, nullptr);
        lens_.assign(req.count, 0);
        for (unsigned i = 0; i < req.count; ++i) {
            v4l2_buffer b{};
            b.type = req.type;
            b.memory = req.memory;
            b.index = i;
            if (::ioctl(fd_, VIDIOC_QUERYBUF, &b) < 0) { close(); return false; }
            lens_[i] = b.length;
            maps_[i] = ::mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_,
                              static_cast<off_t>(b.m.offset));
            if (maps_[i] == MAP_FAILED) { maps_[i] = nullptr; close(); return false; }
            if (::ioctl(fd_, VIDIOC_QBUF, &b) < 0) { close(); return false; }
        }
        return true;
    }

    bool streamOn() {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (::ioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
            // The two failures mean different things and deserve different
            // words. ENOSPC is the host refusing the isochronous bandwidth --
            // instant, and a firm no for that size and rate together, which is
            // what a pair-plus-depth mode hits at the higher rates. ETIMEDOUT is
            // the device accepting the request and then never delivering, which
            // costs 16.5 s in the kernel's URB timeout.
            const int e = errno;
            CNDCAM_LOG_WARN("CndUsbAdapter", "STREAMON on " << path_ << ": " << std::strerror(e)
                      << (e == ENOSPC ? "  (not enough USB bandwidth for this size and rate)" : ""));
            return false;
        }
        streaming_ = true;
        first_frame_pending_ = true;
        return true;
    }

    // Blocks for one buffer. Returns its index, or -1.
    // `timestamp_ns`, when given, receives the buffer's V4L2 monotonic capture
    // time. The depth path pairs its two pins by the embedded frame counter and
    // does not need it; the stereo path publishes it as StereoCaptureMeta.
    int dequeue(const std::uint8_t*& data, std::size_t& bytes,
                std::uint64_t* timestamp_ns = nullptr, bool* incomplete = nullptr) {
        // Wait with a bound rather than blocking in DQBUF forever.
        //
        // A pin can be started successfully and then deliver nothing: the
        // configuration passes STREAMON and the isochronous bandwidth only runs
        // out once both pins actually stream, which is what a pair-plus-depth
        // mode does on a USB 2.0 link. DQBUF then never returns, and a caller
        // that drives a window from this thread simply stops. Reporting no frame
        // lets it stay alive and say so.
        //
        // Generous on purpose -- five frame intervals, and never under a second
        // -- because this is meant to catch a pin that is dead, not one that
        // hiccuped.
        //
        // The first frame after STREAMON gets longer. The module takes ~3.8 s
        // from STREAMON to its first payload (measured on a CND110 through the
        // uvcvideo trace: the kernel has its URBs submitted within 10 ms, and
        // then nothing arrives), so the steady-state bound would call every
        // healthy start dead.
        {
            const int rate = fps_ > 0 ? fps_ : 30;
            int timeout_ms = 5000 / rate;
            if (timeout_ms < 1000) timeout_ms = 1000;
            if (first_frame_pending_ && timeout_ms < kFirstFrameTimeoutMs)
                timeout_ms = kFirstFrameTimeoutMs;
            pollfd pfd{};
            pfd.fd = fd_;
            pfd.events = POLLIN;
            const int ready = ::poll(&pfd, 1, timeout_ms);
            if (ready == 0) {
                if (!warned_timeout_) {
                    warned_timeout_ = true;
                    CNDCAM_LOG_WARN("CndUsbAdapter", path_ << " delivered no frame within "
                              << timeout_ms
                              << " ms; this size and rate does not stream on this link");
                }
                return -1;
            }
            if (ready < 0) { noteDequeueFailure(errno); return -1; }
            // A node whose device was unplugged polls as an error/hang-up with no data.
            if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) && !(pfd.revents & POLLIN)) {
                noteDequeueFailure(ENODEV);
                return -1;
            }
        }
        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        if (::ioctl(fd_, VIDIOC_DQBUF, &b) < 0) { noteDequeueFailure(errno); return -1; }
        first_frame_pending_ = false;
        data = static_cast<const std::uint8_t*>(maps_[b.index]);
        bytes = b.bytesused;
        if (timestamp_ns) {
            *timestamp_ns = static_cast<std::uint64_t>(b.timestamp.tv_sec) * 1000000000ull +
                            static_cast<std::uint64_t>(b.timestamp.tv_usec) * 1000ull;
        }
        // uvcvideo flags a buffer whose payload arrived with data missing and
        // still hands it over, with bytesused set to however much got through.
        // On an uncompressed pin that is a few corrupt rows; on MJPEG it is a
        // JPEG with no end of image, which no decoder will take. Either way the
        // caller has to be told, because the buffer looks plausible: the SOI is
        // intact and the length is close to a whole frame.
        if (incomplete) *incomplete = (b.flags & V4L2_BUF_FLAG_ERROR) != 0;
        return static_cast<int>(b.index);
    }

    // True once a dequeue failed because the device is gone (unplugged), as opposed
    // to a frame that was merely late. lostErrno() says what the kernel reported.
    bool lost() const { return lost_; }
    int lostErrno() const { return lost_errno_; }
    const std::string& path() const { return path_; }
    std::string lostReason() const { return path_ + ": " + std::strerror(lost_errno_); }
    StatusCode lostCode() const { return StatusCode::Disconnected; }

    void requeue(int index) {
        if (index < 0) return;
        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = static_cast<unsigned>(index);
        ::ioctl(fd_, VIDIOC_QBUF, &b);
    }

    void close() {
        if (fd_ >= 0) {
            if (streaming_) {
                int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                ::ioctl(fd_, VIDIOC_STREAMOFF, &type);
            }
            for (std::size_t i = 0; i < maps_.size(); ++i)
                if (maps_[i]) ::munmap(maps_[i], lens_[i]);
            ::close(fd_);
        }
        fd_ = -1;
        streaming_ = false;
        first_frame_pending_ = false;
        maps_.clear();
        lens_.clear();
        width_ = height_ = 0;
        fps_ = 0;
        mjpeg_ = false;
        warned_timeout_ = false;
        lost_ = false;
        lost_errno_ = 0;
    }

    bool isOpen() const { return fd_ >= 0; }
    int width() const { return width_; }
    int height() const { return height_; }
    // The rate the driver reported after the format was committed, not the one
    // that was asked for.
    int fps() const { return fps_; }
    bool isMjpeg() const { return mjpeg_; }
    // A V4L2 control on this node; false when it is closed or has none.
    bool ctrlGet(std::uint32_t id, int& value) const {
        if (fd_ < 0) return false;
        v4l2_control c{};
        c.id = id;
        if (::ioctl(fd_, VIDIOC_G_CTRL, &c) < 0) return false;
        value = c.value;
        return true;
    }

private:
    // Bound on the wait for the first frame after STREAMON; see dequeue().
    // ~1.6x the 3.8 s the module was measured to take.
    static constexpr int kFirstFrameTimeoutMs = 6000;

    int fd_ = -1;
    bool streaming_ = false;
    bool first_frame_pending_ = false;
    std::string path_;
    std::vector<void*> maps_;
    std::vector<std::size_t> lens_;
    int width_ = 0, height_ = 0;
    int fps_ = 0;
    bool mjpeg_ = false;
    bool warned_timeout_ = false;
    bool lost_ = false;
    int lost_errno_ = 0;

    void noteDequeueFailure(int e) {
        if (e == ENODEV || e == ESHUTDOWN || e == EPIPE || e == ENOENT) {
            lost_ = true;
            lost_errno_ = e;
        }
    }
};

#elif defined(_WIN32)
// Match the V4L2 node contract while the two Windows pins share one reader.
class CaptureNode {
public:
    bool open(const std::string& path, int width, int height, int fps, bool mjpeg = false) {
        close();
        path_ = path;
        return pin_.open(path, width, height, fps, mjpeg);
    }
    bool streamOn() {
        if (!pin_.streamOn()) return false;
        first_frame_pending_ = true;
        return true;
    }
    int dequeue(const std::uint8_t*& data, std::size_t& bytes,
                std::uint64_t* timestamp_ns = nullptr, bool* incomplete = nullptr) {
        if (incomplete) *incomplete = false;  // MF currently supplies no incomplete flag.
        const int rate = fps() > 0 ? fps() : 30;
        const int timeout_ms = std::max(first_frame_pending_ ? 6000 : 1000, 5000 / rate);
        bool timed_out = false;
        const int slot = pin_.dequeue(timeout_ms, data, bytes, timestamp_ns, &timed_out);
        if (slot >= 0 && !isMjpeg() &&
            bytes < static_cast<std::size_t>(width()) * height() * 2) {
            pin_.requeue(slot);
            return -1;
        }
        if (slot >= 0) first_frame_pending_ = false;
        else if (timed_out && !warned_timeout_) {
            warned_timeout_ = true;
            CNDCAM_LOG_WARN("CndUsbAdapter", path_ << " delivered no frame within "
                      << timeout_ms << " ms");
        }
        return slot;
    }
    void requeue(int slot) { pin_.requeue(slot); }
    void close() {
        pin_.close();
        first_frame_pending_ = warned_timeout_ = false;
        path_.clear();
    }
    bool isOpen() const { return pin_.isOpen(); }
    int width() const { return pin_.width(); }
    int height() const { return pin_.height(); }
    int fps() const { return pin_.fps(); }
    bool isMjpeg() const { return pin_.isMjpeg(); }
    bool ctrlGet(std::uint32_t, int&) const { return false; }
    // The same contract as the V4L2 node's: true once the stream has ended in
    // an error. Media Foundation reports an unplug that way, and a failed
    // source reader does not deliver again until it is reopened, so either
    // way the owner has to close and reopen. lostErrno() is the HRESULT.
    bool lost() const { return pin_.streamError() != 0; }
    int lostErrno() const { return static_cast<int>(pin_.streamError()); }
    const std::string& path() const { return path_; }
    std::string lostReason() const {
        char hr[32];
        std::snprintf(hr, sizeof hr, "0x%08lx", static_cast<unsigned long>(pin_.streamError()));
        return path_ + ": Media Foundation stream error " + hr;
    }
    // Media Foundation lets a second application open a camera that is already
    // streaming; its stream then fails to start with MF_E_HW_MFT_FAILED_START_STREAMING.
    // Seen on a CND100 with another program streaming it: that is a busy device, not an unplug.
    StatusCode lostCode() const {
        return pin_.streamError() == static_cast<long>(0xC00D3704L) ? StatusCode::DeviceBusy
                                                                     : StatusCode::Disconnected;
    }
private:
    esp876::win::CapturePin pin_;
    std::string path_;
    bool first_frame_pending_ = false;
    bool warned_timeout_ = false;
};
#endif

// Sizes a node advertises, so modes are enumerated from the device rather than
// from the vendor's mode table. The table is not shipped -- it is vendor data --
// and the device is authoritative about what it can deliver anyway. The one
// thing the device cannot tell us is the depth-format byte, and that comes from the
// documented DepthMode values.
struct SizeOption {
    int width = 0, height = 0;
    std::vector<int> fps;
    // Which fourcc advertised this entry. The colour pin is not always
    // uncompressed: on a USB 2.0 link the eSP876 offers the colour pin as MJPEG
    // ONLY, so a YUYV-only enumeration comes back empty and every mode degrades
    // to depth-only. On USB 3 the same is true of the two 3840-wide pair modes.
    // Measured on a CND110 at 480 Mb/s: colour pin MJPG 1280x960@2, 1280x720@5,
    // 640x480@15, 1280x480@15, 2560x720@5, 3840x1440@3, and no YUYV at all.
    bool mjpeg = false;
};

// Both fourccs, uncompressed first so a "first match wins" search prefers it.
//
// The depth pin only ever advertises YUYV -- the label is a carrier for raw
// Z14/D11, not a statement about content -- so the MJPEG pass simply finds
// nothing there and costs two ioctls.
#if defined(__linux__)
std::vector<SizeOption> enumerateSizes(const std::string& path) {
    std::vector<SizeOption> out;
    const int fd = ::open(path.c_str(), O_RDWR);
    if (fd < 0) return out;
    const struct { __u32 fourcc; bool mjpeg; } formats[] = {
        {V4L2_PIX_FMT_YUYV, false},
        {V4L2_PIX_FMT_MJPEG, true},
    };
    for (const auto& f : formats) {
        for (__u32 i = 0;; ++i) {
            v4l2_frmsizeenum fs{};
            fs.index = i;
            fs.pixel_format = f.fourcc;
            if (::ioctl(fd, VIDIOC_ENUM_FRAMESIZES, &fs) < 0) break;
            if (fs.type != V4L2_FRMSIZE_TYPE_DISCRETE) continue;
            SizeOption s;
            s.width = static_cast<int>(fs.discrete.width);
            s.height = static_cast<int>(fs.discrete.height);
            s.mjpeg = f.mjpeg;
            for (__u32 j = 0;; ++j) {
                v4l2_frmivalenum fi{};
                fi.index = j;
                fi.pixel_format = f.fourcc;
                fi.width = fs.discrete.width;
                fi.height = fs.discrete.height;
                if (::ioctl(fd, VIDIOC_ENUM_FRAMEINTERVALS, &fi) < 0) break;
                if (fi.type != V4L2_FRMIVAL_TYPE_DISCRETE) continue;
                if (fi.discrete.numerator == 0) continue;
                s.fps.push_back(static_cast<int>(fi.discrete.denominator / fi.discrete.numerator));
            }
            std::sort(s.fps.begin(), s.fps.end(), std::greater<int>());
            out.push_back(std::move(s));
        }
    }
    ::close(fd);
    return out;
}

#elif defined(_WIN32)
std::vector<SizeOption> enumerateSizes(const std::string& path) {
    std::vector<SizeOption> out;
    for (const auto& f : esp876::win::listFormats(path)) {
        auto it = std::find_if(out.begin(), out.end(), [&](const SizeOption& s) {
            return s.width == f.width && s.height == f.height && s.mjpeg == f.mjpeg;
        });
        if (it == out.end()) {
            out.push_back({f.width, f.height, {}, f.mjpeg});
            it = out.end() - 1;
        }
        if (f.fps > 0 && std::find(it->fps.begin(), it->fps.end(), f.fps) == it->fps.end())
            it->fps.push_back(f.fps);
    }
    for (auto& s : out) std::sort(s.fps.begin(), s.fps.end(), std::greater<int>());
    std::stable_sort(out.begin(), out.end(), [](const SizeOption& a, const SizeOption& b) {
        return a.mjpeg < b.mjpeg;
    });
    return out;
}
#endif

// Does this (geometry, rate) exist in an uncompressed entry? Used to drop the
// MJPEG duplicate of a mode that is also available as YUYV, so the mode list
// never offers the same thing twice with only a decode cost between them.
bool offeredUncompressed(const std::vector<SizeOption>& sizes, int width, int height, int fps) {
    return std::any_of(sizes.begin(), sizes.end(), [&](const SizeOption& s) {
        return !s.mjpeg && s.width == width && s.height == height &&
               std::find(s.fps.begin(), s.fps.end(), fps) != s.fps.end();
    });
}

#endif  // __linux__

// Geometries that actually stream as a two-pin colour+depth pair, per module.
//
// Not every size both pins advertise can be streamed together. Measured on a
// G100+ (3438:0181) in the Z14-rectified mode, four frames per attempt, over a hub
// port and a root-hub port (identical results):
//
//   1280x720   60 30 20 15 10   streams
//   640x480    60 30 20 15 10   streams
//   640x360    60 30 20 15 10   streams
//   480x270          30         UNRELIABLE -- succeeds on every other attempt
//   480x270    60    20 15 10   times out at STREAMON
//   424x240    60 30 20 15 10   times out at STREAMON, 0 of 19 attempts
//
// The 15 that stream did so 30 for 30 across two randomised-order passes, so
// they do not depend on what ran before. 480x270 at 30 fps does: run on its own
// it alternates FAIL, OK, FAIL, OK exactly, 4 of 10, which is a device toggle
// rather than a capability. It is excluded -- a mode that fails half the time
// is worse in a viewer than a mode that is not offered.
//
// This cannot be discovered by probing at open(): a rejected configuration
// fails in the kernel's URB timeout, measured at 16.5 s, so trying the ten bad
// combinations would cost nearly three minutes.
//
// Neither source of truth gets this right alone, which is why it is measured:
//   * The device over-reports. Both pins advertise 424x240 at five rates and
//     none of them stream.
//   * The vendor mode table (ModeConfig 80362) under-reports. It lists USB3
//     640x480 and 640x360 only as interleaved modes, yet both stream as two
//     pins at every rate, and it has no colour+depth row for 1280x720 at 20 or
//     15 fps though both work. Of the 15 that stream, the table sanctions 3.
//
// The likely mechanism for the timeouts is in the kernel log at enumeration:
// all 20 isochronous altsettings (12 on the colour pin, 8 on the depth pin)
// declare an illegal wMaxPacketSize -- 15360 up to 64512, i.e. USB2-style
// bytes-per-interval where SuperSpeed requires exactly 1024 with the burst in
// the companion descriptor -- and the kernel clamps every one of them to 1024.
// uvcvideo then picks an altsetting on wrong bandwidth figures. Identical on a
// hub port and a root-hub port, so it is the descriptor, not the topology.
//
// A module this table does not cover keeps the old behaviour -- everything both
// pins advertise -- because a wrong exclusion is worse than an untested mode
// there.
struct VerifiedGeometry {
    std::uint16_t product_id;
    int width;
    int height;
    int fps;        // 0 = every rate the device advertises at this size
};

constexpr VerifiedGeometry kVerifiedGeometries[] = {
    {0x0181, 1280, 720, 0},
    {0x0181,  640, 480, 0},
    {0x0181,  640, 360, 0},
};

bool haveVerifiedList(std::uint16_t product_id) {
    for (const auto& v : kVerifiedGeometries)
        if (v.product_id == product_id) return true;
    return false;
}

bool isVerifiedGeometry(std::uint16_t product_id, int width, int height, int fps) {
    for (const auto& v : kVerifiedGeometries) {
        if (v.product_id != product_id) continue;
        if (v.width != width || v.height != height) continue;
        if (v.fps == 0 || v.fps == fps) return true;
    }
    return false;
}

// Modes a product's own specification sheet lists.
//
// Where a product has one, it is the list. Not what the device advertises,
// which over-reports, and not every combination this backend could assemble
// from that: the CND110 streams a 640x480 pair with depth and raw pairs with
// depth, neither of which its sheet offers, and a mode outside the sheet is
// one nobody has committed to supporting. A row is offered when it is here AND
// the device advertises it on this link, so the USB 2.0 rows appear only on a
// USB 2.0 link.
//
//   kColourDepth  L'+D     rectified colour and depth, same size
//   kPairDepth    L'+R'+D  rectified pair, width counting both eyes, and depth
//                          for one eye
//   kPair         L+R      raw pair, no depth
//
// Depth is offered as Z14 and as D11 on every depth row, and no row is
// interleaved. Depth-only modes are not rows of their own: an L'+D row with the
// colour pin left closed is the same firmware mode, so each yields one.
//
// `slot` is the calibration slot the chip rectifies the row with -- the
// RECTIFY_FILE_INDEX column of the vendor's mode table. It is what ties a slot
// to the frame it describes: a slot's own log does not always say, and on a
// CND110 slot 0 records 1920x1440 per eye while the chip emits 1280x960 from
// it, scaled outside anything the log describes.
enum class SpecKind { kColourDepth, kPairDepth, kPair };

struct SpecMode {
    SpecKind kind;
    int width, height;     // the colour pin's frame
    int fps;
    bool mjpeg;            // the colour pin is compressed
    int slot;              // calibration slot; -1 for a raw pair
};

// The CoAsia products' "Video Output" sheet, modes 1-26 in order. The vendor's
// own mode tables for the CND100 ("Coco") and the CND110 ("Coco2") are this
// same table row for row, slot column included -- mode 24's rate aside, which
// follows the newer vendor tables -- and measurement on a CND110
// agrees with it: each slot's log describes the size its rows stream.
constexpr SpecMode kCocoModes[] = {
    {SpecKind::kColourDepth, 1280,  960,  20, false,  0},
    {SpecKind::kColourDepth, 1280,  960,  15, false,  0},
    {SpecKind::kColourDepth, 1280,  960,  10, false,  0},
    {SpecKind::kColourDepth, 1280,  720,  60, false,  1},
    {SpecKind::kColourDepth, 1280,  720,  30, false,  1},
    {SpecKind::kColourDepth, 1280,  720,  15, false,  1},
    {SpecKind::kPairDepth,   2560,  960,  20, false,  0},
    {SpecKind::kPairDepth,   2560,  960,  15, false,  0},
    {SpecKind::kPairDepth,   2560,  960,  10, false,  0},
    {SpecKind::kPairDepth,   2560,  720,  30, false,  1},
    {SpecKind::kPairDepth,   2560,  720,  15, false,  1},
    {SpecKind::kPairDepth,   2560,  720,  10, false,  1},
    {SpecKind::kColourDepth,  640,  480, 120, false,  2},
    {SpecKind::kColourDepth,  640,  480,  60, false,  2},
    {SpecKind::kColourDepth,  640,  480,  30, false,  2},
    {SpecKind::kColourDepth,  640,  480,  15, false,  2},
    // No L'+R'+D at 640x480, on purpose. The module advertises the pair on the
    // colour pin (1280x480 @120 and @60) beside 640x480 depth, and it does
    // stream -- at 59.3 fps for both rates -- but the specification does not
    // list that combination: 640x480 is an L'+D size only. A mode the device
    // merely advertises is not a supported one, so it stays off the list.
    {SpecKind::kPair,        3840, 1440,  20, false, -1},
    {SpecKind::kPair,        3840, 1080,  25, false, -1},
    {SpecKind::kPair,        3840, 1440,  20, true,  -1},
    {SpecKind::kPair,        3840, 1080,  25, true,  -1},
    {SpecKind::kPair,        1280,  480, 120, false, -1},   // for calibration
    {SpecKind::kPair,        2560,  720,  30, false, -1},   // for calibration
    {SpecKind::kPair,        2560,  960,  20, false, -1},   // for calibration
    // 3, not the sheet's 2: the vendor's mode tables say 3 from Linux SDK
    // 5.1.0.9 and Windows SDK 1.5.8.12 on, and this follows them. A unit whose
    // firmware still advertises 2 (one measured below, in SizeOption) does not
    // get this row, because a row is offered only when the device advertises it.
    {SpecKind::kColourDepth, 1280,  960,   3, true,   0},   // USB 2.0
    {SpecKind::kColourDepth, 1280,  720,   5, true,   1},   // USB 2.0
    {SpecKind::kColourDepth,  640,  480,  15, true,   2},   // USB 2.0
};

struct SpecSheet {
    std::uint16_t product_id;
    const SpecMode* rows;
    std::size_t count;
};

// Both measured: every row streams, and each slot's log describes the size its
// rows stream (on a CND100 and a CND110).
constexpr SpecSheet kSpecSheets[] = {
    {0xd100, kCocoModes, sizeof(kCocoModes) / sizeof(kCocoModes[0])},
    {0xd110, kCocoModes, sizeof(kCocoModes) / sizeof(kCocoModes[0])},
};

const SpecSheet* specSheetFor(std::uint16_t product_id) {
    for (const auto& s : kSpecSheets)
        if (s.product_id == product_id) return &s;
    return nullptr;
}

// The depth frame a calibration slot describes, per the sheet.
bool specSlotFrame(const SpecSheet& sheet, int slot, int& width, int& height) {
    for (std::size_t i = 0; i < sheet.count; ++i) {
        const SpecMode& r = sheet.rows[i];
        if (r.kind == SpecKind::kPair || r.slot != slot) continue;
        width = r.kind == SpecKind::kPairDepth ? r.width / 2 : r.width;
        height = r.height;
        return true;
    }
    return false;
}

// The slot a depth frame of this size is rectified with, per the sheet.
bool specSlotForFrame(const SpecSheet& sheet, int width, int height, int& slot) {
    for (std::size_t i = 0; i < sheet.count; ++i) {
        const SpecMode& r = sheet.rows[i];
        if (r.kind == SpecKind::kPair) continue;
        const int dw = r.kind == SpecKind::kPairDepth ? r.width / 2 : r.width;
        if (dw == width && r.height == height) {
            slot = r.slot;
            return true;
        }
    }
    return false;
}

#if defined(__linux__) || defined(_WIN32)
// Whether a pin advertises exactly this geometry, rate and compression.
bool advertises(const std::vector<SizeOption>& sizes, int width, int height, int fps, bool mjpeg) {
    for (const auto& s : sizes) {
        if (s.width != width || s.height != height || s.mjpeg != mjpeg) continue;
        if (std::find(s.fps.begin(), s.fps.end(), fps) != s.fps.end()) return true;
    }
    return false;
}
#endif

constexpr int kDefaultEyeWidth = 1280;
constexpr int kDefaultEyeHeight = 720;
constexpr int kDefaultFps = 30;

// The two colour-only modes this source can use. See the header for why raw is
// the default: it is the one a calibration describes.
//
// Bring-up override, like CNDCAM_CND_USB_CALIB. It names a
// mode rather than carrying the wire byte, which stays in the layout module.
esp876::DepthMode resolveStereoMode() {
    const std::string v = detail::environmentVariable("CNDCAM_CND_USB_STEREO_MODE");
    if (v.empty()) return esp876::DepthMode::kColorOnlyRaw;
    if (v == "raw" || v == "0") return esp876::DepthMode::kColorOnlyRaw;
    if (v == "rectified" || v == "5") return esp876::DepthMode::kColorOnlyRectified;
    CNDCAM_LOG_INFO("CndUsbStereoSource", "CNDCAM_CND_USB_STEREO_MODE=" << v
              << " is not one of raw|rectified; using raw");
    return esp876::DepthMode::kColorOnlyRaw;
}


} // namespace

CndUsbAdapter::CndUsbAdapter()  = default;
CndUsbAdapter::~CndUsbAdapter() { close(); }

#if defined(__linux__) || defined(_WIN32)
namespace {
bool readModuleTemperature(const esp876::XuDevice& xu, double& celsius);

ThermalEnclosure parseEnvThermalEnclosure() {
    const std::string raw = detail::environmentVariable("CNDCAM_THERMAL_ENCLOSURE");
    if (raw.empty()) return ThermalEnclosure::Cased;
    std::string lower;
    lower.reserve(raw.size());
    for (unsigned char c : raw)
        lower.push_back(static_cast<char>(std::tolower(c)));
    if (lower == "bare" || lower == "bare_module" || lower == "caseless" ||
        lower == "module" || lower == "openframe" || lower == "open_frame") {
        return ThermalEnclosure::BareModule;
    }
    return ThermalEnclosure::Cased;
}

// IChipRectification for the running mode: its slot as stored, and how the
// chip's right-eye homography registers encode it.
//
// The registers are written relative to the table: what goes in is the table's
// value plus the change the encoding rule predicts, so the slot's own rounding
// is kept and the slot's own R2 writes the table back
// exactly. That needs the rule to reproduce the table in the first place, which
// is what `valid` says -- checked per slot when the mode is chosen. On a CND110
// slots 1 and 2 reproduce to within 1 LSB; slot 0's log describes a 1920x1440
// frame the chip scales from, and it is refused.
#if defined(_WIN32)
using ChipRegisterValue = std::int64_t;
using ChipRegisterBits = std::uint64_t;
#else
using ChipRegisterValue = long;
using ChipRegisterBits = unsigned long;
#endif

struct ChipRectState {
    bool valid = false;
    StereoRectifyParams params;            // the slot: R1, R2, P1, P2, size
    int slot = -1;
    esp876::layout::RectifierHomography h;
    std::vector<std::uint8_t> table_right; // the right eye's registers, as stored
    ChipRegisterValue table_value[9] = {};              // decoded
    ChipRegisterValue table_predicted[9] = {};          // the rule applied to the slot's R2
    double ratio = 0.0;
    // Per stream: the live registers have been compared with the table.
    bool live_checked = false;
    // What the right eye's registers hold now, once live_checked: the table,
    // or the last value written and read back.
    std::vector<std::uint8_t> live_right;

    // IChipCorrectionStore: the module and the slot's calibration as read
    // (its log and Rectify table), which a fold must find still on the module.
    std::string serial;
    std::string fingerprint;
    std::size_t log_bytes = 0;             // how much of the log the fingerprint covers
};

// --- IChipCorrectionStore ------------------------------------------------------

std::uint32_t fnv1a(const std::vector<std::uint8_t>& v) {
    std::uint32_t h = 2166136261u;
    for (std::uint8_t b : v) { h ^= b; h *= 16777619u; }
    return h;
}

std::string slotFingerprint(const std::vector<std::uint8_t>& log, const std::vector<std::uint8_t>& table) {
    char s[48];
    std::snprintf(s, sizeof s, "log %08X rectify %08X", fnv1a(log), fnv1a(table));
    return s;
}

// M = diag(1, 1 + vscale, 1) * Rz(roll) * Rx(-pitch), as
// cndcam::rectifyCorrectionMatrix() (cndcam_rectify) builds it; repeated here
// so cndcam_depthcam does not depend on cndcam_rectify.
void correctedRightRotation(const double R2[9], const RectifyCorrection& c, double out[9]) {
    const auto mul = [](const double a[9], const double b[9], double r[9]) {
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                r[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
    };
    const double cp = std::cos(c.pitch_rad), sp = std::sin(-c.pitch_rad);
    const double Rx[9] = {1, 0, 0, 0, cp, -sp, 0, sp, cp};
    const double cr = std::cos(c.roll_rad), sr = std::sin(c.roll_rad);
    const double Rz[9] = {cr, -sr, 0, sr, cr, 0, 0, 0, 1};
    const double S[9] = {1, 0, 0, 0, 1.0 + c.vscale, 0, 0, 0, 1};
    double t[9], M[9];
    mul(Rz, Rx, t);
    mul(S, t, M);
    mul(M, R2, out);
}

// rectifyCorrectionWithinLimits() (cndcam_rectify): drift, not a different rig.
bool withinDriftLimits(const RectifyCorrection& c) {
    const double max_rad = 3.0 * 3.14159265358979323846 / 180.0;
    return std::isfinite(c.pitch_rad) && std::isfinite(c.roll_rad) && std::isfinite(c.vscale) &&
           std::fabs(c.pitch_rad) <= max_rad && std::fabs(c.roll_rad) <= max_rad &&
           std::fabs(c.vscale) <= 0.05;
}

}  // namespace
#endif

// The sparse mode's parameters (ISparseModeControl).
//
// Names, ranges and defaults as the chip vendor's tools show them. The range
// is what the layout's field holds; the table's is the fallback.
namespace {
struct SparseParamDef {
    const char* name;
    int max;
    int def;
};
constexpr SparseParamDef kSparseParamDefs[kSparseParamCount] = {
    {"DEPTH_LRCHECK_DIFF", 7, 7}, {"SGBM_SAD_THD", 15, 4}, {"SGBM_SAD_RATIO", 15, 5},
    {"TEXT_LMT", 127, 127},       {"TEXT_PGAIN", 7, 7},    {"TEXT_NGAIN", 7, 7},
    {"SPARSE_THD", 31, 8},
};
int sparseParamMax(int index) {
#if defined(__linux__) || defined(_WIN32)
    const int m = esp876::XuDevice::sparseParamMax(index);
    if (m >= 0) return m;
#endif
    return kSparseParamDefs[index].max;
}
bool sparseIndex(SparseParam id, int& index) {
    index = static_cast<int>(id);
    return index >= 0 && index < kSparseParamCount;
}
}  // namespace

struct CndUsbAdapter::XuTransport {
#if defined(__linux__) || defined(_WIN32)
    esp876::XuDevice xu;
    CaptureNode color_node;
    CaptureNode depth_node;
    std::string color_path;
    std::string depth_path;

    std::vector<CaptureModeInfo> modes;
    // Sensors that answer as an S5K3LU; -1 until they have. See
    // countS5k3luSensors().
    std::atomic<int> sensor_count{-1};
    // The register byte for modes[i]. Kept alongside rather than inside
    // CaptureModeInfo because that struct is public API and the byte is a
    // transport detail.
    std::vector<esp876::DepthMode> mode_bytes;
    // Whether modes[i] negotiates the colour pin as MJPEG, same reasoning: the
    // fourcc is a transport detail. It decides two things at once -- how the pin
    // is opened, and that the pair cannot be synchronised by frame counter,
    // because JPEG does not preserve the LSBs the counter is written into.
    std::vector<char> colour_mjpeg;
    // Said once per session: see the unpaired-delivery note in grab().
    bool warned_unpaired = false;
    // How many colour buffers the driver has marked incomplete.
    std::uint64_t incomplete_colour = 0;

    // Modes whose STREAMON was rejected during this session.
    //
    // Retrying a configuration the device will not stream is not merely slow.
    // Measured on a G100+: sweeping the advertised-but-unstreamable
    // geometries left the xHCI controller logging "Unknown event condition 198
    // ... HC probably busted" on the depth endpoint, then the device failed
    // every U1/U2 link-power transition, and ~7 minutes later it dropped off the
    // bus entirely and had to be re-plugged. So a rejection is remembered and
    // the mode is neither offered nor accepted again -- one failure per
    // geometry, not one per attempt.
    std::vector<int> retired;
    std::uint16_t product_id = 0;
    int active_mode = -1;
    esp876::DepthMode mode_byte = esp876::DepthMode::kZ14Rectified;
    esp876::DepthFormat format = esp876::DepthFormat::kZ14;

    // D11/D8 need the unit's ZD table. Nothing loads it yet -- Z14 is the
    // supported path -- so requesting a disparity mode is refused rather than
    // silently producing garbage.
    std::vector<std::uint8_t> zd_table;
    std::vector<std::uint8_t> zd_base_table;
    std::vector<std::uint16_t> z14_comp_lut;

    Intrinsics intr{};
    Intrinsics intr_base{};
    // Stereo baseline of the running mode's calibration, published as
    // Frame::disparity_baseline_m so callers can turn depth back into
    // disparity (Z = fx * B / d). 0 when no calibration was found.
    double baseline_m = 0.0;
    std::uint64_t seq = 0;

    struct ThermalLutSnapshot {
        Intrinsics intr{};
        std::vector<std::uint8_t> zd_table;
        std::vector<std::uint16_t> z14_comp_lut;
        double baseline_m = 0.0;
        bool comp_enabled = false;
    };

    mutable std::mutex thermal_mutex;
    int calib_slot = 0;
    struct FlashThermalSlotCacheEntry {
        bool probed = false;
        bool present = false;
        bool corrupt = false;
        ThermalDepthConfig cfg{};
    };
    FlashThermalSlotCacheEntry thermal_flash_cache[esp876::layout::kCalibSlots]{};
    ThermalHardwareProfileSpec thermal_profile_spec{};
    ThermalDepthConfig thermal_cfg{};
    esp876::ThermalRuntimeState thermal_rt{};
    bool thermal_from_flash = false;
    bool thermal_api_model_overridden = false;
    bool thermal_has_enabled_override = false;
    bool thermal_enabled_override = false;
    std::string thermal_source = "none";
    bool thermal_temp_valid = false;
    bool thermal_dirty = true;
    double thermal_temp_c = 0.0;
    double thermal_lut_temp_c = 0.0;
    double thermal_eff_dd_1280 = 0.0;
    double thermal_eff_fscale = 1.0;
    std::size_t thermal_lut_rebuilds = 0;
    std::uint32_t thermal_poll_failures = 0;
    bool thermal_poll_warned = false;
    bool thermal_has_valid_time = false;
    std::chrono::steady_clock::time_point thermal_last_valid_time{};
    std::shared_ptr<const ThermalLutSnapshot> thermal_snapshot;

    std::thread thermal_poll_thread;
    std::mutex thermal_poll_cv_mutex;
    std::condition_variable thermal_poll_cv;
    bool thermal_poll_stop = false;

    static std::int64_t steadyNowMs() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    bool sampleTemperatureNow() {
        double polled_c = 0.0;
        const bool ok = readModuleTemperature(xu, polled_c);
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lk(thermal_mutex);
        if (ok) {
            thermal_last_valid_time = now;
            thermal_has_valid_time = true;
            thermal_poll_failures = 0;
            thermal_poll_warned = false;
            thermal_temp_c = esp876::updateEmaTemperature(thermal_rt, polled_c, thermal_cfg);
            thermal_temp_valid = true;
        } else {
            ++thermal_poll_failures;
            if (thermal_poll_failures >= 5 && !thermal_poll_warned) {
                CNDCAM_LOG_WARN("CndUsbAdapter",
                                "module temperature polling failed "
                                    << thermal_poll_failures
                                    << " consecutive times; holding last valid temperature");
                thermal_poll_warned = true;
            }
        }
        return ok;
    }

    static bool thermalModelParamsEqual(const ThermalDepthConfig& a,
                                        const ThermalDepthConfig& b) {
        auto same = [](double x, double y) {
            return (std::isnan(x) && std::isnan(y)) || std::abs(x - y) <= 1e-12;
        };
        return a.profile == b.profile &&
               same(a.t_cal_c, b.t_cal_c) &&
               same(a.t_knee_c, b.t_knee_c) &&
               same(a.t_mid_c, b.t_mid_c) &&
               same(a.t_upper_c, b.t_upper_c) &&
               same(a.alpha_f_per_c, b.alpha_f_per_c) &&
               same(a.dd_slope1_px_per_c, b.dd_slope1_px_per_c) &&
               same(a.dd_slope2_px_per_c, b.dd_slope2_px_per_c) &&
               same(a.dd_static_1280_px, b.dd_static_1280_px) &&
               same(a.reference_fx_px, b.reference_fx_px);
    }

    static bool readThermalRecordAtSlot(const std::string& video_path,
                                        int slot,
                                        ThermalDepthConfig& in_out_cfg,
                                        bool& out_corrupt) {
        out_corrupt = false;
        if (!esp876::FlashReader::isAvailable() || video_path.empty()) return false;
        if (slot < 0 || slot >= esp876::layout::kCalibSlots) return false;
        esp876::FlashReader fr;
        if (!fr.open(video_path)) return false;
        const esp876::layout::CalibFile log_file{
            esp876::layout::Region::kCalibration, esp876::layout::CalibGroup::kFactory, slot};
        std::uint32_t len = 0;
        if (!fr.fileLength(log_file, len)) return false;
        const std::uint32_t v1_end =
            esp876::kFlashThermalRecordOffset +
            static_cast<std::uint32_t>(esp876::kFlashThermalRecordSize);
        if (len < v1_end) return false;
        const std::uint32_t want_len = std::min<std::uint32_t>(
            static_cast<std::uint32_t>(esp876::kFlashThermalRecordMaxSize),
            len - esp876::kFlashThermalRecordOffset);
        std::vector<std::uint8_t> tail;
        if (!fr.read(log_file, esp876::kFlashThermalRecordOffset, want_len, tail)) {
            return false;
        }
        if (!esp876::decodeThermalFlashRecord(tail.data(), tail.size(), in_out_cfg)) {
            if (!esp876::detail::isErasedOrBlank(tail.data(), tail.size())) {
                out_corrupt = true;
                CNDCAM_LOG_WARN("CndUsbAdapter",
                                "thermal comp: invalid or corrupt flash thermal record in slot "
                                    << slot << "; compensation disabled");
            }
            return false;
        }
        return true;
    }

    bool loadFlashThermalForSlot(int slot, ThermalDepthConfig& in_out_cfg, int& out_loaded_slot) {
        out_loaded_slot = -1;
        const int clamped = (slot >= 0 && slot < esp876::layout::kCalibSlots) ? slot : 0;
        auto probe_slot = [&](int s, ThermalDepthConfig& dst, bool& out_corrupt) -> bool {
            FlashThermalSlotCacheEntry cached;
            {
                std::lock_guard<std::mutex> lk(thermal_mutex);
                cached = thermal_flash_cache[s];
            }
            if (!cached.probed) {
                ThermalDepthConfig rec = in_out_cfg;
                bool corrupt = false;
                const bool ok = readThermalRecordAtSlot(color_path, s, rec, corrupt);
                std::lock_guard<std::mutex> lk(thermal_mutex);
                thermal_flash_cache[s].probed = true;
                thermal_flash_cache[s].present = ok;
                thermal_flash_cache[s].corrupt = corrupt;
                thermal_flash_cache[s].cfg = rec;
                cached = thermal_flash_cache[s];
            }
            out_corrupt = cached.corrupt;
            if (cached.present) {
                dst = cached.cfg;
                return true;
            }
            return false;
        };

        bool corrupt = false;
        if (probe_slot(clamped, in_out_cfg, corrupt)) {
            out_loaded_slot = clamped;
            return true;
        }
        if (corrupt) return false;
        if (clamped > 0) {
            bool s0_corrupt = false;
            if (probe_slot(0, in_out_cfg, s0_corrupt)) {
                out_loaded_slot = 0;
                return true;
            }
        }
        return false;
    }

    void rebuildThermalLutsLocked(double temp_c) {
        intr = intr_base;
        const bool can_apply = thermal_profile_spec.calibrated &&
                               thermal_cfg.enabled &&
                               std::isfinite(thermal_cfg.t_knee_c) &&
                               std::isfinite(thermal_cfg.t_upper_c) &&
                               thermal_cfg.t_upper_c > thermal_cfg.t_knee_c &&
                               thermal_temp_valid &&
                               intr_base.fx > 0.0 && baseline_m > 0.0;
        if (!can_apply) {
            thermal_eff_dd_1280 = 0.0;
            thermal_eff_fscale = 1.0;
            if (!zd_base_table.empty()) {
                zd_table = zd_base_table;
            } else if (intr_base.fx > 0.0 && baseline_m > 0.0) {
                ThermalDepthConfig off;
                off.enabled = false;
                esp876::buildCompensatedZdTable(intr_base.fx, baseline_m, temp_c, off, zd_table);
            }
            z14_comp_lut.clear();
            thermal_lut_temp_c = temp_c;
            thermal_dirty = false;
        } else {
            const double dd_1280 = esp876::thermalDisparityShift1280Px(temp_c, thermal_cfg);
            const double fscale = esp876::thermalFocalScale(temp_c, thermal_cfg);
            thermal_eff_dd_1280 = dd_1280;
            thermal_eff_fscale = fscale;
            intr.fx = intr_base.fx * fscale;
            intr.fy = intr_base.fy * fscale;
            esp876::buildCompensatedZdTable(intr_base.fx, baseline_m, temp_c, thermal_cfg, zd_table);
            esp876::buildZ14CompLut(intr_base.fx, baseline_m, temp_c, thermal_cfg, z14_comp_lut);
            thermal_lut_temp_c = temp_c;
            thermal_dirty = false;
            ++thermal_lut_rebuilds;
        }
        auto snap = std::make_shared<ThermalLutSnapshot>();
        snap->intr = intr;
        snap->zd_table = zd_table;
        snap->z14_comp_lut = z14_comp_lut;
        snap->baseline_m = baseline_m;
        snap->comp_enabled = can_apply;
        thermal_snapshot = std::move(snap);
    }

    void initThermalCompensation(bool load_env) {
        bool api_overridden = false;
        int active_slot = 0;
        bool has_enabled_override = false;
        bool enabled_override = false;
        {
            std::lock_guard<std::mutex> lk(thermal_mutex);
            api_overridden = thermal_api_model_overridden;
            active_slot = (calib_slot >= 0 && calib_slot < esp876::layout::kCalibSlots)
                              ? calib_slot
                              : 0;
            has_enabled_override = thermal_has_enabled_override;
            enabled_override = thermal_enabled_override;
        }
        if (load_env && !api_overridden) {
            ThermalDepthConfig loaded = thermal_profile_spec.defaults;
            bool got_flash = false;
            int loaded_slot = -1;
            std::string source = "none";
            bool flash_active = false;
            if (thermal_profile_spec.calibrated) {
                got_flash = loadFlashThermalForSlot(active_slot, loaded, loaded_slot);
                if (got_flash) source = "flash";
                const esp876::ThermalEnvOverrideResult env_res =
                    esp876::applyThermalEnvOverrides(loaded);
                const bool env_redefined_model =
                    env_res.slope1_overridden || env_res.slope2_overridden ||
                    env_res.static_dd_overridden || env_res.tmid_overridden ||
                    env_res.tupper_overridden;
                flash_active = got_flash && !env_redefined_model;
                if (env_res.invalid_bounds) {
                    CNDCAM_LOG_WARN("CndUsbAdapter",
                                    "thermal comp: disabled because t_upper <= t_knee ("
                                        << "t_knee=" << loaded.t_knee_c
                                        << " t_upper=" << loaded.t_upper_c << ")");
                    source = "none";
                } else {
                    if (env_res.any_applied) {
                        if (loaded.enabled || env_res.comp_overridden) {
                            source = "env";
                        }
                        CNDCAM_LOG_INFO("CndUsbAdapter",
                                        "thermal comp: env override applied (slot=" << active_slot
                                            << " enabled=" << (loaded.enabled ? 1 : 0)
                                            << " t_cal=" << loaded.t_cal_c
                                            << " t_knee=" << loaded.t_knee_c
                                            << " t_mid=" << loaded.t_mid_c
                                            << " t_upper=" << loaded.t_upper_c
                                            << " slope1=" << loaded.dd_slope1_px_per_c
                                            << " slope2=" << loaded.dd_slope2_px_per_c
                                            << " dd_static=" << loaded.dd_static_1280_px << ")");
                    } else if (got_flash) {
                        CNDCAM_LOG_INFO("CndUsbAdapter",
                                        "thermal comp: loaded slot " << loaded_slot
                                            << (loaded_slot != active_slot
                                                    ? " (fallback for slot " +
                                                          std::to_string(active_slot) + ")"
                                                    : "")
                                            << " (t_cal=" << loaded.t_cal_c
                                            << " t_knee=" << loaded.t_knee_c
                                            << " t_mid=" << loaded.t_mid_c
                                            << " t_upper=" << loaded.t_upper_c
                                            << " slope1=" << loaded.dd_slope1_px_per_c
                                            << " slope2=" << loaded.dd_slope2_px_per_c << ")");
                    }
                    if (has_enabled_override) {
                        loaded.enabled = enabled_override;
                    }
                }
            }
            std::lock_guard<std::mutex> lk(thermal_mutex);
            thermal_cfg = loaded;
            thermal_from_flash = flash_active;
            thermal_source = source;
            thermal_rt = esp876::ThermalRuntimeState{};
        }
        bool should_poll = false;
        {
            std::lock_guard<std::mutex> lk(thermal_mutex);
            should_poll = thermal_profile_spec.calibrated && thermal_cfg.enabled &&
                          intr_base.fx > 0.0 && baseline_m > 0.0;
        }
        if (should_poll) sampleTemperatureNow();
        std::lock_guard<std::mutex> lk(thermal_mutex);
        thermal_dirty = true;
        rebuildThermalLutsLocked(thermal_temp_c);
    }

    void startThermalPollThread() {
        stopThermalPollThread();
        {
            std::lock_guard<std::mutex> cv_lk(thermal_poll_cv_mutex);
            thermal_poll_stop = false;
        }
        thermal_poll_thread = std::thread([this]() {
            for (;;) {
                int interval_ms = 1000;
                bool active_poll = false;
                {
                    std::lock_guard<std::mutex> lk(thermal_mutex);
                    active_poll = thermal_profile_spec.calibrated && thermal_cfg.enabled &&
                                  intr_base.fx > 0.0 && baseline_m > 0.0;
                    interval_ms = std::max(50, thermal_cfg.poll_interval_ms);
                }
                {
                    std::unique_lock<std::mutex> cv_lk(thermal_poll_cv_mutex);
                    if (thermal_poll_cv.wait_for(
                            cv_lk, std::chrono::milliseconds(interval_ms),
                            [this]() { return thermal_poll_stop; })) {
                        break;
                    }
                }
                if (active_poll) {
                    sampleTemperatureNow();
                }
            }
        });
    }

    void stopThermalPollThread() {
        {
            std::lock_guard<std::mutex> cv_lk(thermal_poll_cv_mutex);
            thermal_poll_stop = true;
        }
        thermal_poll_cv.notify_all();
        if (thermal_poll_thread.joinable()) {
            thermal_poll_thread.join();
        }
    }
    bool open_flag = false;
    // Whether active_mode's pins are streaming. open() leaves this false and
    // the first grab() or setCaptureMode() starts them: see openXu().
    bool streaming = false;
    // The running mode's slot for IChipRectification; see ChipRectState.
    ChipRectState chip;

    // Whether this module does interleave at all. Not every product does; the
    // CND parts do not.
    bool interleave_supported = false;

    // Ask the register rather than keying on the product id, so a part nobody
    // has seen yet answers for itself. A module without interleave holds the
    // register at 0xFF and refuses to take either value; one with it reads back
    // what was written. Leaves the register as it was found.
    bool probeInterleave() {
        std::uint8_t enable = 0, disable = 0;
        if (!esp876::layout::interleaveEnableValue(true, enable) ||
            !esp876::layout::interleaveEnableValue(false, disable))
            return false;
        std::uint8_t before = 0;
        if (!xu.readRegister(esp876::layout::Register::kInterleave, before)) return false;
        bool takes = false;
        if (xu.writeRegister(esp876::layout::Register::kInterleave, enable)) {
            std::uint8_t back = 0;
            takes = xu.readRegister(esp876::layout::Register::kInterleave, back) && back == enable;
        }
        xu.writeRegister(esp876::layout::Register::kInterleave, before);
        return takes;
    }

    // Locate the device's two pins. The scan lives in esp876_xu so the stereo
    // source uses the same one.
    bool locateNodes(const std::string& serial) {
        std::vector<std::string> capture;
        esp876::findVideoNodes(serial, capture);
        if (capture.size() < 2) {
            CNDCAM_MAKE_ERROR(StatusCode::DeviceNotFound, "CndUsbAdapter", "need two capture nodes on an eSP876 device, found "
                      << capture.size() << (serial.empty() ? "" : " for \"" + serial + "\""));
            return false;
        }
        color_path = capture[0];
        depth_path = capture[1];
        product_id = static_cast<std::uint16_t>(
            std::strtoul(esp876::readUsbAttr(color_path, "idProduct").c_str(), nullptr, 16));
        return true;
    }

    // The depth face's modes for a product with a specification sheet: its
    // L'+D and L'+R'+D rows, each in Z14 and D11, plus depth alone for every
    // L'+D row. See kCocoModes.
    void buildSpecModes(const SpecSheet& sheet, const std::vector<SizeOption>& color_sizes,
                        const std::vector<SizeOption>& depth_sizes) {
        struct Format { esp876::DepthMode mode; const char* name; bool needs_table; };
        const Format formats[] = {
            {esp876::DepthMode::kZ14Rectified, "Z14", false},
            {esp876::DepthMode::kD11Rectified, "D11", true},
        };
        int next_id = 0;
        auto push = [&](const CaptureModeInfo& base, const Format& f, bool mjpeg,
                        const char* what) {
            CaptureModeInfo m = base;
            m.id = next_id++;
            m.rectified = true;
            m.interleaved = false;
            m.needs_lookup_table = f.needs_table;
            m.face = CaptureModeInfo::Face::kDepthCamera;
            if (m.colour_is_pair)
                std::snprintf(m.description, sizeof(m.description), "%dx%d x2 + depth @%d %s%s",
                              m.depth_width, m.depth_height, m.fps, f.name, mjpeg ? " MJPG" : "");
            else
                std::snprintf(m.description, sizeof(m.description), "%dx%d @%d %s %s%s",
                              m.depth_width, m.depth_height, m.fps, what, f.name,
                              mjpeg ? " MJPG" : "");
            modes.push_back(m);
            mode_bytes.push_back(f.mode);
            colour_mjpeg.push_back(mjpeg);
        };
        for (std::size_t i = 0; i < sheet.count; ++i) {
            const SpecMode& r = sheet.rows[i];
            for (const auto& f : formats) {
                if (r.kind == SpecKind::kPair) continue;
                const bool pair = r.kind == SpecKind::kPairDepth;
                const int dw = pair ? r.width / 2 : r.width;
                if (!advertises(depth_sizes, dw, r.height, r.fps, false)) continue;
                CaptureModeInfo m;
                m.has_depth = true;
                m.depth_width = dw;
                m.depth_height = r.height;
                m.fps = r.fps;
                if (advertises(color_sizes, r.width, r.height, r.fps, r.mjpeg)) {
                    CaptureModeInfo c = m;
                    c.has_colour = true;
                    c.colour_is_pair = pair;
                    c.colour_width = dw;          // per eye for a pair
                    c.colour_height = r.height;
                    push(c, f, r.mjpeg, "colour+depth");
                }
                if (pair) continue;
                const bool listed = std::any_of(modes.begin(), modes.end(), [&](const CaptureModeInfo& x) {
                    return !x.has_colour && x.depth_width == dw && x.depth_height == r.height &&
                           x.fps == r.fps && x.needs_lookup_table == f.needs_table;
                });
                if (!listed) push(m, f, false, "depth only");
            }
        }
    }

    // Build the mode list from what the device advertises, paired with the Z14
    // register value. Only sizes offered by BOTH pins at a common fps are
    // listed, which is what the two-pin modes require, and only geometries
    // known to stream -- see kVerifiedGeometries for why the device's own
    // enumeration is not sufficient.
    void buildModes() {
        modes.clear();
        mode_bytes.clear();
        colour_mjpeg.clear();
        const auto color_sizes = enumerateSizes(color_path);
        const auto depth_sizes = enumerateSizes(depth_path);
        if (const SpecSheet* sheet = specSheetFor(product_id)) {
            buildSpecModes(*sheet, color_sizes, depth_sizes);
            return;
        }
        const bool filter = haveVerifiedList(product_id);
        if (!filter) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "product 0x" << std::hex << product_id << std::dec
                      << " has no verified geometry list; offering everything both pins advertise");
        }
        int next_id = 0;
        int skipped = 0;
        for (const auto& d : depth_sizes) {
            for (int fps : d.fps) {
                // A geometry the depth pin offers can appear twice: paired with
                // colour, and on its own. Both are real modes on this family and
                // they are not the same mode, so both are listed.
                //
                // The matching colour entry is kept, not just its existence,
                // because its fourcc decides how the pin is opened and decoded.
                // Uncompressed wins when the same geometry is offered both ways.
                const SizeOption* colour_match = nullptr;
                for (const auto& c : color_sizes) {
                    if (c.width != d.width || c.height != d.height) continue;
                    if (std::find(c.fps.begin(), c.fps.end(), fps) == c.fps.end()) continue;
                    if (!colour_match || (colour_match->mjpeg && !c.mjpeg)) colour_match = &c;
                }
                const bool colour_matches = colour_match != nullptr;
                const bool pair_verified =
                    !filter || isVerifiedGeometry(product_id, d.width, d.height, fps);

                // Each geometry is offered in both depth formats. Z14 arrives as
                // millimetres; D11 arrives as disparity and needs the unit's
                // table, which is why it carries needs_lookup_table and is
                // refused at setCaptureMode() time when no table exists.
                struct FormatChoice {
                    esp876::DepthMode paired;
                    esp876::DepthMode alone;
                    const char* name;
                    bool needs_table;
                    bool interleaved;
                };
                // Interleaved variants are listed as their own modes because
                // they are their own rows in the module's table and they need a
                // register block the plain modes do not. They are NOT a
                // different transport: both pins still carry their own kind
                // afterwards, so the same grab loop serves them.
                const FormatChoice formats[] = {
                    {esp876::DepthMode::kZ14Rectified, esp876::DepthMode::kZ14Rectified,
                     "Z14", false, false},
                    {esp876::DepthMode::kD11Rectified, esp876::DepthMode::kD11Rectified,
                     "D11", true, false},
                    {esp876::DepthMode::kZ14RectInterleave, esp876::DepthMode::kZ14RectInterleave,
                     "Z14 interleaved", false, true},
                    {esp876::DepthMode::kD11RectInterleave, esp876::DepthMode::kD11RectInterleave,
                     "D11 interleaved", true, true},
                };

                for (const auto& f : formats) {
                    // Offering a mode the part cannot run is worse than offering
                    // fewer: it reaches a viewer as a selectable item that fails,
                    // and a failed start is the thing that has taken one of these
                    // modules off the bus before.
                    if (f.interleaved && !interleave_supported) continue;
                    if (colour_matches) {
                        if (!pair_verified) {
                            ++skipped;
                        } else {
                            CaptureModeInfo m;
                            m.id = next_id++;
                            m.has_colour = true;
                            m.has_depth = true;
                            m.colour_is_pair = false;
                            m.rectified = true;
                            m.interleaved = f.interleaved;
                            m.needs_lookup_table = f.needs_table;
                            m.colour_width = d.width;  m.colour_height = d.height;
                            m.depth_width = d.width;   m.depth_height = d.height;
                            m.fps = fps;
                            m.face = CaptureModeInfo::Face::kDepthCamera;
                            std::snprintf(m.description, sizeof(m.description),
                                          "%dx%d @%d colour+depth %s%s", d.width, d.height, fps,
                                          f.name, colour_match->mjpeg ? " MJPG" : "");
                            modes.push_back(m);
                            mode_bytes.push_back(f.paired);
                            colour_mjpeg.push_back(colour_match->mjpeg);
                        }
                    }
                    // Depth on its own. The colour pin is never opened, so the
                    // geometries that fail as a two-pin pair are not excluded
                    // here -- that failure is specific to running both pins.
                    CaptureModeInfo m;
                    m.id = next_id++;
                    m.has_colour = false;
                    m.has_depth = true;
                    m.rectified = true;
                    m.interleaved = f.interleaved;
                    m.needs_lookup_table = f.needs_table;
                    m.depth_width = d.width;  m.depth_height = d.height;
                    m.fps = fps;
                    m.face = CaptureModeInfo::Face::kDepthCamera;
                    std::snprintf(m.description, sizeof(m.description), "%dx%d @%d depth only %s",
                                  d.width, d.height, fps, f.name);
                    modes.push_back(m);
                    mode_bytes.push_back(f.alone);
                    colour_mjpeg.push_back(false);   // no colour pin to open
                }
            }
        }
        // Pair + depth. The one configuration that puts a stereo pair and the
        // chip's own depth on the SAME instant, which is the only way to compare
        // host-computed depth against hardware depth without a moving scene
        // between the two captures.
        //
        // It needs no new register value: the mode byte is the same one the
        // plain colour+depth modes use. What differs is only that the colour pin
        // is negotiated at twice the width, so both eyes arrive in one frame,
        // and that the depth resolution need not match the colour resolution.
        for (const auto& d : depth_sizes) {
            for (const auto& c : color_sizes) {
                // A pair colour stream is twice as wide as one eye. Requiring
                // the same height keeps this from matching an unrelated size.
                if (c.width != d.width * 2 || c.height != d.height) continue;
                for (int fps : c.fps) {
                    if (std::find(d.fps.begin(), d.fps.end(), fps) == d.fps.end()) continue;
                    // Same pair, offered both compressed and not: keep only the
                    // uncompressed one rather than listing a decode cost twice.
                    if (c.mjpeg && offeredUncompressed(color_sizes, c.width, c.height, fps))
                        continue;
                    struct PairChoice {
                        esp876::DepthMode mode;
                        const char* name;
                        bool rectified;
                        bool needs_table;
                    };
                    const PairChoice choices[] = {
                        {esp876::DepthMode::kZ14Rectified, "Z14", true, false},
                        {esp876::DepthMode::kZ14Raw, "Z14 raw", false, false},
                        {esp876::DepthMode::kD11Rectified, "D11", true, true},
                        {esp876::DepthMode::kD11Raw, "D11 raw", false, true},
                    };
                    for (const auto& pc : choices) {
                        CaptureModeInfo m;
                        m.id = next_id++;
                        m.has_colour = true;
                        m.has_depth = true;
                        m.colour_is_pair = true;
                        m.rectified = pc.rectified;
                        m.interleaved = false;
                        m.needs_lookup_table = pc.needs_table;
                        // Per eye, matching the convention Frame::color and
                        // Frame::color_right are documented with.
                        m.colour_width = d.width;
                        m.colour_height = d.height;
                        m.depth_width = d.width;
                        m.depth_height = d.height;
                        m.fps = fps;
                        m.face = CaptureModeInfo::Face::kDepthCamera;
                        std::snprintf(m.description, sizeof(m.description),
                                      "%dx%d x2 + depth @%d %s%s", d.width, d.height, fps,
                                      pc.name, c.mjpeg ? " MJPG" : "");
                        modes.push_back(m);
                        mode_bytes.push_back(pc.mode);
                        colour_mjpeg.push_back(c.mjpeg);
                    }
                }
            }
        }
        if (skipped > 0) {
            std::cout << "[CndUsbAdapter] " << modes.size() << " modes, " << skipped
                      << " advertised but not verified to stream" << std::endl;
        }
    }

    bool isRetired(int id) const {
        return std::find(retired.begin(), retired.end(), id) != retired.end();
    }

    const CaptureModeInfo* findMode(int id) const {
        for (const auto& m : modes)
            if (m.id == id) return &m;
        return nullptr;
    }

    esp876::DepthMode modeByteFor(int id) const {
        for (std::size_t i = 0; i < modes.size(); ++i)
            if (modes[i].id == id) return mode_bytes[i];
        return esp876::DepthMode::kZ14Rectified;
    }

    bool colourMjpegFor(int id) const {
        for (std::size_t i = 0; i < modes.size(); ++i)
            if (modes[i].id == id) return colour_mjpeg[i] != 0;
        return false;
    }

    // The documented start order. Every step matters:
    //   interleave first, so the stream layout is settled.
    //   depth format before Probe-and-Commit, because it is not
    //        renegotiable once the format is committed.
    //   post-process and the depth-quality block once depth is flowing, because
    //        starting the stream reinitialises them -- measured: a value written
    //        in one session was back to the default before the next one's
    //        stream. See applyVendorDepthSettings(), which grab() runs on the
    //        first depth frame.
    bool startSequence(const CaptureModeInfo& m) {
        // The firmware loads the slot's Rectify table again on this start, so
        // whatever IChipRectification wrote is gone and the registers are to be
        // compared afresh.
        chip.live_checked = false;
        std::uint8_t ilv = 0;
        if (esp876::layout::interleaveEnableValue(m.interleaved, ilv)) {
            if (!xu.writeRegister(esp876::layout::Register::kInterleave, ilv)) {
                CNDCAM_LOG_WARN("CndUsbAdapter", "interleave register write failed");
                return false;
            }
        }
        const std::uint8_t byte = static_cast<std::uint8_t>(mode_byte);
        if (!xu.writeRegister(esp876::layout::Register::kDepthFormat, byte)) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "depth-format register write failed");
            return false;
        }
        std::uint8_t verify = 0;
        if (!xu.readRegister(esp876::layout::Register::kDepthFormat, verify) || verify != byte) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "depth-format register verification failed");
            return false;
        }

        // An interleaved mode needs a further block of registers, before
        // Probe-and-Commit like the format byte. The engine replays what the
        // layout hands it and does not interpret any of it.
        if (m.interleaved) {
            const esp876::layout::RegisterWrite* steps = nullptr;
            const int n = esp876::layout::interleaveSetup(&steps);
            for (int i = 0; i < n; ++i) {
                if (!xu.writeRawRegister(steps[i].address, steps[i].is_hw, steps[i].value)) {
                    CNDCAM_LOG_WARN("CndUsbAdapter", "interleave setup step " << i << " of " << n
                              << " failed");
                    return false;
                }
            }
            if (n > 0) std::cout << "[CndUsbAdapter] interleave setup: " << n << " register writes"
                                 << std::endl;
        }

        // A depth-only mode never opens the colour pin. That is not merely an
        // optimisation: several geometries that time out when both pins are
        // asked to stream together work perfectly well with the depth pin
        // alone, so opening colour "just in case" would lose them.
        if (m.has_colour) {
            // Both eyes arrive in one frame, so a pair mode negotiates twice the
            // per-eye width. colour_width is per eye by convention.
            const int cw = m.colour_is_pair ? m.colour_width * 2 : m.colour_width;
            if (!color_node.open(color_path, cw, m.colour_height, m.fps, colourMjpegFor(m.id)))
                return false;
        }
        if (!depth_node.open(depth_path, m.depth_width, m.depth_height, m.fps)) return false;
        if (m.has_colour && !color_node.streamOn()) return false;
        if (!depth_node.streamOn()) return false;
        streaming = true;
        {
            // The stream start reset the sparse registers too; what was read
            // from them before belongs to the last stream.
            std::lock_guard<std::mutex> lock(settings_mutex);
            sparse_active = false;
            dense_state_valid = false;
        }
        vendor_settings_pending = true;
        return true;
    }

    // Once the first depth frame has arrived: enable the hardware post-process
    // if it reads off, then write the product's depth-quality block.
    //
    // The block is followed as delivered, but it leaves the post-process off,
    // and depth without it keeps mismatched pixels as valid values in low-texture
    // areas. So the post-process is enabled again after the block unless
    // IHardwarePostProcessControl asks for it off.
    //
    // Nothing here fails the stream. Depth still arrives in correct millimetres
    // without these, so a failure is reported and streaming carries on.
    std::atomic<bool> vendor_settings_pending{false};
    // The post-process state to hold after the vendor block, which rewrites the
    // register: 1 on (the default), 0 off. Set by IHardwarePostProcessControl.
    int post_process_request = 1;

    // ISparseModeControl's request, applied after the vendor block too: the
    // block writes some of the same registers. Off is not a value of its own,
    // so the registers are read just before the mode first goes on in a stream
    // (dense_state) and written back to turn it off.
    //
    // settings_mutex orders the grab thread's vendor block against a caller
    // changing the mode, so neither lands in the middle of the other.
    std::mutex settings_mutex;
    bool sparse_requested = false;
    std::array<int, kSparseParamCount> sparse_params = [] {
        std::array<int, kSparseParamCount> v{};
        for (int i = 0; i < kSparseParamCount; ++i) v[i] = kSparseParamDefs[i].def;
        return v;
    }();
    bool sparse_active = false;
    esp876::XuDevice::RegisterSnapshot dense_state;
    bool dense_state_valid = false;

    // Writes dense_state back. Every entry is written even when one does not
    // hold; the log names the entries by their index in the snapshot only.
    bool restoreDenseState(const char* context) {
        esp876::RestoreReport r;
        if (xu.restoreRegisters(dense_state, &r)) return true;
        std::ostringstream which;
        for (int i = 0; i < r.failed_count && i < esp876::RestoreReport::kMax; ++i)
            which << (i ? "," : "") << r.failed[i];
        if (r.failed_count > esp876::RestoreReport::kMax) which << ",...";
        CNDCAM_LOG_WARN("CndUsbAdapter", context << ": restoring the dense state failed: "
                        << r.failed_count << " of " << r.total << " entries did not hold (entry "
                        << which.str() << "): " << detail::errorMessage(r.first_error));
        return false;
    }

    // Both under settings_mutex, while depth is flowing.
    bool applySparse() {
        if (!dense_state_valid) {
            if (!xu.readSparseRegisters(dense_state)) {
                CNDCAM_LOG_WARN("CndUsbAdapter", "sparse mode: reading the current state failed: "
                                << detail::errorMessage(xu.lastError()));
                return false;
            }
            dense_state_valid = true;
        }
        if (!xu.enableSparseMode(sparse_params.data(), static_cast<int>(sparse_params.size()))) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "sparse mode did not hold: "
                            << detail::errorMessage(xu.lastError()));
            // Leave the chip as it was rather than half switched.
            restoreDenseState("sparse mode on");
            sparse_active = false;
            return false;
        }
        sparse_active = true;
        std::cout << "[CndUsbAdapter] sparse mode on (";
        for (std::size_t i = 0; i < sparse_params.size(); ++i)
            std::cout << (i ? " " : "") << sparse_params[i];
        std::cout << ")" << std::endl;
        return true;
    }
    bool removeSparse() {
        if (!sparse_active) return true;
        if (!dense_state_valid) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "sparse mode off: no dense state to restore");
            return false;
        }
        if (!restoreDenseState("sparse mode off")) return false;
        sparse_active = false;
        std::cout << "[CndUsbAdapter] sparse mode off" << std::endl;
        return true;
    }

    void applyVendorDepthSettings() {
        std::lock_guard<std::mutex> lock(settings_mutex);
        vendor_settings_pending = false;
        std::uint8_t pp = 0;
        if (xu.readRegister(esp876::layout::Register::kHwPostProcess, pp) &&
            !esp876::layout::postProcessEnabled(pp)) {
            bool precondition_held = false;
            if (!xu.setPostProcess(true, pp, precondition_held))
                CNDCAM_LOG_WARN("CndUsbAdapter", "post-process enable failed");
        }
        int applied = 0, total = 0;
        const bool ok = xu.applyDepthQuality(product_id, applied, total);
        if (total > 0 && !ok) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "depth-quality settings stopped at step " << applied + 1
                      << " of " << total << ": " << detail::errorMessage(xu.lastError()));
        }
        applyPostProcessRequest();
        if (total > 0 && ok) {
            std::uint8_t after = 0;
            xu.readRegister(esp876::layout::Register::kHwPostProcess, after);
            std::cout << "[CndUsbAdapter] depth-quality settings: " << applied
                      << " registers; post-process "
                      << (esp876::layout::postProcessEnabled(after) ? "on" : "off") << std::endl;
        }
        if (sparse_requested) applySparse();
    }

    bool applyPostProcessRequest() {
        std::uint8_t readback = 0;
        bool precondition_held = false;
        if (!xu.setPostProcess(post_process_request == 1, readback, precondition_held) ||
            esp876::layout::postProcessEnabled(readback) != (post_process_request == 1)) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "post-process "
                      << (post_process_request == 1 ? "enable" : "disable") << " did not hold");
            return false;
        }
        return true;
    }
#endif
#if defined(__linux__)

    // --- V4L2 controls on the colour node ---
    //
    // A third fd on the same node, held for the life of the transport so a
    // control can be read or written whether or not the stream is running.
    // Multiple fds on one uvcvideo node are fine -- the XU transport and both
    // capture nodes already prove that on this device.
    //
    // The G100+ answers exactly four: exposure_auto, exposure_absolute,
    // exposure_auto_priority and power_line_frequency. Anything else fails
    // VIDIOC_QUERYCTRL, which is what the unsupported reports below are built
    // on rather than a hardcoded list.
    int ctrl_fd = -1;

    bool ctrlSupported(std::uint32_t id) const {
        if (ctrl_fd < 0) return false;
        v4l2_queryctrl q{};
        q.id = id;
        if (::ioctl(ctrl_fd, VIDIOC_QUERYCTRL, &q) < 0) return false;
        return (q.flags & V4L2_CTRL_FLAG_DISABLED) == 0;
    }

    bool ctrlGet(std::uint32_t id, int& value) const {
        if (!ctrlSupported(id)) return false;
        v4l2_control c{};
        c.id = id;
        if (::ioctl(ctrl_fd, VIDIOC_G_CTRL, &c) < 0) return false;
        value = c.value;
        return true;
    }

    bool ctrlSet(std::uint32_t id, int value) const {
        if (!ctrlSupported(id)) return false;
        v4l2_control c{};
        c.id = id;
        c.value = value;
        return ::ioctl(ctrl_fd, VIDIOC_S_CTRL, &c) == 0;
    }

    bool ctrlRange(std::uint32_t id, ControlRange& range) const {
        if (ctrl_fd < 0) return false;
        v4l2_queryctrl q{};
        q.id = id;
        if (::ioctl(ctrl_fd, VIDIOC_QUERYCTRL, &q) < 0) return false;
        if (q.flags & V4L2_CTRL_FLAG_DISABLED) return false;
        range.min = q.minimum;
        range.max = q.maximum;
        range.step = q.step > 0 ? q.step : 1;
        range.def = q.default_value;
        return true;
    }
#elif defined(_WIN32)
    // Standard controls on the same Windows device as the XU transport.
    win::UvcControls controls;
#endif
};

namespace {

// Which product a USB product id belongs to.
//
// open() has to resolve the geometry a caller left unset before it can know
// which camera is on the other end -- the product id is read while locating the
// nodes, which happens inside the transport. So the defaults are resolved twice:
// once from what the caller said, and again here once the device has identified
// itself. Without the second pass a caller that asks for nothing gets whatever
// OpenParams::model happens to default to, which is a different product's frame
// rate and matches no mode at all.
//
// Second place in this tree that maps USB ids to identity, after
// knownUsbDeviceCandidates(); that one answers "which backend opens this" and
// has no DeviceModel to give. Worth merging if a third appears.
bool modelForProductId(std::uint16_t product_id, DeviceModel& out) {
    switch (product_id) {
        case 0xd100: out = DeviceModel::CND100; return true;
        case 0xd110: out = DeviceModel::CND110; return true;
        default: return false;
    }
}

}  // namespace

#if defined(__linux__) || defined(_WIN32)
namespace {

// Fill Intrinsics from a rectification YAML, for the XU transport.
//
// The chip's rectification parameters live in its flash; this path reads no
// flash, so the same numbers have to arrive from a file.
//
// Point CNDCAM_CND_USB_CALIB at that file to get metric geometry (point cloud,
// hover readout) on the XU transport. Without it fx stays 0, which is honest:
// depth is still correct millimetres, only the camera model is missing.
//
// Read with cv::FileStorage rather than cndcam_rectify's loader so cndcam_depthcam
// does not gain a dependency on cndcam_rectify for one optional field.
// Sets intr.calibration_source on success. The caller does not have to remember.
bool loadIntrinsicsFromCalibYaml(const std::string& path, Intrinsics& intr) {
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        CNDCAM_LOG_WARN("CndUsbAdapter", "CNDCAM_CND_USB_CALIB=" << path << " cannot be opened");
        return false;
    }
    cv::Mat P1;
    fs["P1"] >> P1;
    if (P1.rows != 3 || P1.cols != 4) {
        CNDCAM_LOG_WARN("CndUsbAdapter", path << " has no 3x4 P1; ignoring");
        return false;
    }
    cv::Mat p;
    P1.convertTo(p, CV_64F);
    const double fx = p.at<double>(0, 0), fy = p.at<double>(1, 1);
    if (fx <= 0.0 || fy <= 0.0) {
        CNDCAM_LOG_WARN("CndUsbAdapter", path << " P1 has no usable focal length; ignoring");
        return false;
    }
    intr.fx = fx;
    intr.fy = fy;
    intr.cx = p.at<double>(0, 2);
    intr.cy = p.at<double>(1, 2);
    // Rectified output, so no distortion terms apply by construction.
    intr.distortion_model = DistortionModel::None;
    intr.calibration_source = CalibrationSource::HostFile;
    std::cout << "[CndUsbAdapter] intrinsics from " << path << ": fx=" << intr.fx
              << " fy=" << intr.fy << " cx=" << intr.cx << " cy=" << intr.cy << std::endl;
    return true;
}

void buildZdTable(double fx, double baseline_m, std::vector<std::uint8_t>& out);

// Build the disparity-to-distance table from a rectification YAML.
//
// The module stores one in flash, and reading it back off a G100+ showed it is
// not an independent measurement at all: fitted over all 2029 non-saturated
// entries it is exactly
//
//     z_mm(code) = 8 * fx * B / (code - 1)
//
// with fx and B that unit's rectified focal length and baseline. K / (fx*B) came
// out 8.0000 and the residuals are +-0.36%, which is the 1 mm rounding of each
// entry. So the table is a pure derivation from the calibration, and a
// calibration file reproduces it to rounding without touching flash at all.
//
// The factor of 8 is also why the 8-bit format drops three low bits: the code is
// a sub-pixel disparity in eighths of a pixel. Code 0 is reserved for "unknown",
// which is why code 1 means disparity 0 and the formula subtracts one.
bool buildZdTableFromCalibYaml(const std::string& path, std::vector<std::uint8_t>& out) {
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) return false;
    cv::Mat P1;
    fs["P1"] >> P1;
    double baseline_m = 0.0;
    const cv::FileNode bn = fs["baseline_m"];
    if (!bn.empty()) bn >> baseline_m;
    if (P1.rows != 3 || P1.cols != 4 || baseline_m <= 0.0) return false;
    cv::Mat p;
    P1.convertTo(p, CV_64F);
    const double fx = p.at<double>(0, 0);
    if (fx <= 0.0) return false;

    buildZdTable(fx, baseline_m, out);
    std::cout << "[CndUsbAdapter] disparity table derived from " << path << ": fx=" << fx
              << " baseline=" << baseline_m * 1000.0 << "mm" << std::endl;
    return true;
}

// z_mm(code) = 8 * fx * B / (code - 1). See buildZdTableFromCalibYaml above on
// where the 8 and the minus one come from and how this was verified.
void buildZdTable(double fx, double baseline_m, std::vector<std::uint8_t>& out) {
    const double numerator = 8.0 * fx * baseline_m * 1000.0;   // mm * (1/8 px)
    out.assign(esp876::kZdTableBytes, 0);
    // Entries are 14-bit BIG-endian millimetres. Codes 0 and 1 stay zero: 0 is
    // the chip's "unknown" and 1 is disparity 0, which is infinitely far and has
    // no representable distance. Anything beyond the 14-bit ceiling is out of
    // range and stays invalid rather than becoming a bogus far reading.
    //
    // The minus one is not cosmetic. Without it every entry is wrong by a
    // factor of code/(code-1), which is 0.1% at the far end and 5% at the near
    // end -- small enough to look plausible and large enough to matter. Checked
    // against the flash table entry by entry: with it, 55% of codes match to the
    // millimetre and 99.3% to within 3%.
    for (std::size_t code = 2; code < esp876::kZdTableEntries; ++code) {
        const double z = numerator / static_cast<double>(code - 1);
        if (z >= 16383.0) continue;
        const std::uint16_t v = static_cast<std::uint16_t>(z + 0.5);
        out[code * 2] = static_cast<std::uint8_t>(v >> 8);
        out[code * 2 + 1] = static_cast<std::uint8_t>(v & 0xFF);
    }
}

// Read the camera model out of the module's own flash.
//
// Separate from the YAML loader because the two differ in kind, not just in
// source: this needs no provisioning step and cannot go stale against the unit
// it is read from. It returns false while the calibration region is unlocated,
// and also on any build with no layout module, which is the common case for
// anyone building from the public repository.
// Read one fixed-point field out of the calibration block.
//
// Loads are byte-wise on purpose: the block sits two bytes off four-byte
// alignment, so a struct-style aligned read returns the upper half of each
// value. That failure is quiet and plausible -- a focal length of 628.399 comes
// back as 628.25 -- which is why this does not take a shortcut.
bool readCalibField(const std::vector<std::uint8_t>& blk, const esp876::layout::CalibFieldSpec& f,
                    double* out, int capacity, bool to_metres) {
    if (f.count == 0 || f.count > capacity) return false;
    // Element width follows the stride: the matrices are 32-bit fixed point,
    // the dimension table is 16-bit integers. Reading either with the other's
    // width lands halfway through a value and yields something plausible.
    const int width = f.stride >= 4 ? 4 : 2;
    const std::size_t last = static_cast<std::size_t>(f.offset) +
                             static_cast<std::size_t>(f.stride) * (f.count - 1) + width;
    if (last > blk.size()) return false;
    const double scale = 1.0 / static_cast<double>(1u << f.frac_bits);
    const double unit = (f.millimetres && to_metres) ? 0.001 : 1.0;
    for (int i = 0; i < f.count; ++i) {
        const std::size_t o = f.offset + static_cast<std::size_t>(f.stride) * i;
        std::int32_t raw = 0;
        if (width == 4) {
            raw = static_cast<std::int32_t>(
                static_cast<std::uint32_t>(blk[o]) | (static_cast<std::uint32_t>(blk[o + 1]) << 8) |
                (static_cast<std::uint32_t>(blk[o + 2]) << 16) |
                (static_cast<std::uint32_t>(blk[o + 3]) << 24));
        } else {
            raw = static_cast<std::int16_t>(
                static_cast<std::uint16_t>(blk[o] | (blk[o + 1] << 8)));
        }
        out[i] = static_cast<double>(raw) * scale * unit;
    }
    return true;
}

// Decode the camera model out of the module's own calibration block.
//
// This is what makes CNDCAM_CND_USB_CALIB unnecessary: the module carries its
// factory rectification, and the values decoded here are bit-identical to what
// the vendor SDK reports for the same unit.
//
// Every field is checked before it is used, because a layout that has shifted
// would otherwise produce a confident wrong camera. Three checks, each cheap and
// each catching a different kind of shift:
//   * the rectified projection must be canonical -- zero skew, unit bottom row
//   * the baseline must be plausible for a stereo module
//   * P2's translation must equal -fx * baseline, which ties the projection and
//     the extrinsics together and is the check a shifted block fails loudest
// What the streaming path needs off a frame: focal length, principal point and
// baseline. Derived from the full decode below rather than reading the block a
// second time -- two decoders of the same bytes is two things that can disagree,
// and the disagreement would show up as depth that is subtly wrong.
bool decodeStereoCalibrationFromFlashBlock(const std::vector<std::uint8_t>& blk,
                                           StereoRectifyParams& out, int rect_w = 0,
                                           int rect_h = 0);

bool decodeIntrinsicsFromFlashBlock(const std::vector<std::uint8_t>& blk, Intrinsics& intr,
                                    double& baseline_m, int& calib_w, int& calib_h) {
    StereoRectifyParams p;
    if (!decodeStereoCalibrationFromFlashBlock(blk, p)) return false;
    calib_w = p.left.width;
    calib_h = p.left.height;
    intr.fx = p.P1[0];
    intr.fy = p.P1[5];
    intr.cx = p.P1[2];
    intr.cy = p.P1[6];
    intr.distortion_model = DistortionModel::None;   // the chip emits rectified
    baseline_m = p.baseline_m;
    return true;
}

// The rectified camera one calibration slot describes: P1's focal length and
// principal point, the frame they are written for, and the baseline.
//
// A module keeps one calibration log per output resolution -- a slot each --
// and the chip rectifies and computes disparity for a mode with that mode's
// slot. So this is the model for exactly the pixels a mode in this slot
// delivers, with no scaling: when a mode has a slot of its own, nothing about
// its camera model is inferred.
//
// Separate from the full decode by what it returns. That one hands back a
// stereo rig -- baseline, Q, P2 -- where a single wrong term turns into a point
// cloud that looks plausible and is not, so it refuses a block whose parts
// disagree. On a CND110 every slot disagrees in the same place: P2[3] is
// written from K's focal length rather than P1's, so -P1.fx * B misses it by
// 5-18%. The chip does not use it either. Each slot's disparity table follows
// 8 * P1.fx * |T| / (code - 1) to the millimetre, so P1 and T are what the
// hardware's own depth is built from, and they are what this returns.
//
// One slot on that module is odd in another way: its dimension field and K
// describe 1920x1440 per eye while P1 describes the 1280x960 the chip emits for
// it. Which frame P1 was written for is not stated anywhere in the block, so it
// is recovered from the principal point, below.
struct SlotModel {
    int        slot = -1;
    Intrinsics intr;            // P1, for intr.width x intr.height
    double     baseline_m = 0.0;
};

// `frame_w`/`frame_h`, when given, are the frame the slot is known to describe
// -- from the product's sheet -- and the recovery from the principal point is
// skipped. It is the fallback for a product with no sheet here.
bool decodeSlotModel(const std::vector<std::uint8_t>& blk, SlotModel& out, int frame_w = 0,
                     int frame_h = 0) {
    esp876::layout::CalibLayout L;
    if (!esp876::layout::calibLayout(L)) return false;

    int shift = 0;
    if (!esp876::layout::calibOffsetShift(blk.data(), blk.size(), shift)) return false;
    auto at = [shift](esp876::layout::CalibFieldSpec f) {
        const int moved = static_cast<int>(f.offset) + shift;
        f.offset = moved > 0 ? static_cast<std::uint16_t>(moved) : 0;
        return f;
    };

    double P1[12] = {0}, dims[4] = {0}, T[3] = {0};
    if (!readCalibField(blk, at(L.p1), P1, 12, false) ||
        !readCalibField(blk, at(L.dims), dims, 4, false) ||
        !readCalibField(blk, at(L.t), T, 3, true))
        return false;
    if (!(P1[0] > 1.0 && P1[5] > 1.0)) return false;
    const double baseline_m = std::sqrt(T[0] * T[0] + T[1] * T[1] + T[2] * T[2]);
    if (!(baseline_m > 0.005 && baseline_m < 1.0)) return false;

    const int whole  = static_cast<int>(dims[2]);
    const int halved = whole / 2;
    const int tall   = static_cast<int>(dims[3]);
    if (whole <= 0 || tall <= 0) return false;

    const double cx = P1[2], cy = P1[6];

    int basis_w = 0, basis_h = 0;
    if (frame_w > 0 && frame_h > 0) {
        // The sheet's word, checked only for being a centre at all: a block
        // that has shifted should not borrow a frame and look right.
        if (std::fabs(cx - frame_w * 0.5) > frame_w * 0.15 ||
            std::fabs(cy - frame_h * 0.5) > frame_h * 0.15) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "flash calibration: principal point (" << cx << ", " << cy
                      << ") is not near the centre of the " << frame_w << "x" << frame_h
                      << " frame this slot is for");
            return false;
        }
        basis_w = frame_w;
        basis_h = frame_h;
    }

    // Which frame P1 is written in. The block does not say, so it is recovered
    // from the principal point: on a centred-ish lens 2*cx/eye_w and 2*cy/eye_h
    // are two estimates of one scale against the eye frame the dimension field
    // declares. Recovering it this way keeps the answer independent of what the
    // device happens to be streaming -- the block is one per module and does
    // not change with the mode.
    if (basis_w <= 0 && halved > 0) {
        const double sx = 2.0 * cx / halved;
        const double sy = 2.0 * cy / tall;
        const double mean = 0.5 * (sx + sy);
        // Both estimates carry the lens's own off-centre error, so they agree
        // only roughly; a wide disagreement means this is not a centre at all.
        if (sx > 0.0 && sy > 0.0 && std::fabs(sx - sy) < 0.15 * mean) {
            // Snap to the scales a module is actually built on, so the frame
            // comes out exact (1280x960, not 1296x972) and the rescale below
            // does not fold the off-centre error into fx.
            static const double kScales[] = {1.0, 0.75, 2.0 / 3.0, 0.5, 1.0 / 3.0, 0.25};
            double best = 0.0;
            for (double s : kScales)
                if (best == 0.0 || std::fabs(s - mean) < std::fabs(best - mean)) best = s;
            // A scale that lands between two the module is built on is not
            // either of them. Snapping anyway would turn an estimate of 0.58
            // into 0.5 and scale fx by a sixth with nothing to show for it.
            if (std::fabs(best - mean) < 0.05 * mean) {
                basis_w = static_cast<int>(std::lround(halved * best));
                basis_h = static_cast<int>(std::lround(tall * best));
            }
        }
    }

    // The frames the block declares -- one eye, or the side-by-side pair --
    // are the fallback, for a point too far off-centre to derive from and for
    // the pair, which is not a scaling of one eye and so no scale can reach it.
    //
    // They are a fallback and not tried first on purpose. The centre test
    // allows 15%, which is wider than a scale step: on a module built at 3/4 a
    // point written on 1440x1080 also sits within 15% of the centre of
    // 1920x1440, so taking the first declared frame that merely fits would be
    // wrong by a third and nothing downstream would look wrong.
    //
    // Here they must pick out exactly one frame. Two is an ambiguity this
    // cannot settle, and a guess between them is the failure the whole
    // function exists to avoid.
    if (basis_w <= 0) {
        const struct { int w, h; } declared[] = { {halved, tall}, {whole, tall} };
        int matches = 0;
        for (const auto& c : declared) {
            if (c.w <= 0 || c.h <= 0) continue;
            if (std::fabs(cx - c.w * 0.5) < c.w * 0.15 &&
                std::fabs(cy - c.h * 0.5) < c.h * 0.15) {
                ++matches;
                basis_w = c.w;
                basis_h = c.h;
            }
        }
        if (matches != 1) basis_w = 0;
    }

    if (basis_w <= 0 || basis_h <= 0) {
        CNDCAM_LOG_WARN("CndUsbAdapter", "flash calibration: principal point (" << cx << ", " << cy
                  << ") does not identify one frame this block could describe");
        return false;
    }

    SlotModel m;
    m.intr.fx = P1[0]; m.intr.fy = P1[5]; m.intr.cx = cx; m.intr.cy = cy;
    m.intr.width = basis_w; m.intr.height = basis_h;
    m.intr.distortion_model = DistortionModel::None;   // the chip emits rectified
    m.intr.calibration_source = CalibrationSource::DeviceFlash;
    m.baseline_m = baseline_m;
    out = m;
    return true;
}

// The whole stereo model, in the same struct a YAML file and a GMSL module's
// EEPROM produce. decodeIntrinsicsFromFlashBlock above answers the narrower
// question the streaming path asks -- what focal length and baseline to put on
// a frame -- and this answers the one a consumer of the calibration asks.
//
// Two conversions matter and both hide inside a matrix. The block keeps lengths
// in millimetres, so T, P2's translation term and Q[3][2] are each off by 1000
// from the metres this SDK uses everywhere else. CALIBRATION_FORMAT.md section 2
// has the table; the loader for the file form checks the same relation.
//
// `rect_w`/`rect_h` are the rectified frame when the product's sheet names it;
// otherwise it is recovered from the principal point, as decodeSlotModel()
// does. K describes the input window and P1 the rectified output, and on one
// CND110 slot those differ (1920x1440 in, 1280x960 out), so the two sizes are
// decided separately and land in left.width and rect_width.
bool decodeStereoCalibrationFromFlashBlock(const std::vector<std::uint8_t>& blk,
                                           StereoRectifyParams& out, int rect_w, int rect_h) {
    esp876::layout::CalibLayout L;
    if (!esp876::layout::calibLayout(L)) return false;

    // The layout's offsets are for one table count; this block may have another.
    // A CND110 carries 30 tables where a G100+ carries 33, which moves every
    // field by 48 bytes -- and the old offsets then read values that are wrong
    // without looking wrong.
    int shift = 0;
    if (!esp876::layout::calibOffsetShift(blk.data(), blk.size(), shift)) {
        CNDCAM_LOG_WARN("CndUsbAdapter", "flash calibration: the block header does not"
                     " describe a calibration log");
        return false;
    }
    auto at = [shift](esp876::layout::CalibFieldSpec f) {
        const int moved = static_cast<int>(f.offset) + shift;
        f.offset = moved > 0 ? static_cast<std::uint16_t>(moved) : 0;
        return f;
    };

    StereoRectifyParams p;
    double lk[4] = {0}, rk[4] = {0}, dims[4] = {0};
    if (!readCalibField(blk, at(L.left_fx), lk + 0, 1, false) ||
        !readCalibField(blk, at(L.left_fy), lk + 1, 1, false) ||
        !readCalibField(blk, at(L.left_cx), lk + 2, 1, false) ||
        !readCalibField(blk, at(L.left_cy), lk + 3, 1, false) ||
        !readCalibField(blk, at(L.right_fx), rk + 0, 1, false) ||
        !readCalibField(blk, at(L.right_fy), rk + 1, 1, false) ||
        !readCalibField(blk, at(L.right_cx), rk + 2, 1, false) ||
        !readCalibField(blk, at(L.right_cy), rk + 3, 1, false))
        return false;
    if (!readCalibField(blk, at(L.left_d), p.left.dist, 8, false) ||
        !readCalibField(blk, at(L.right_d), p.right.dist, 8, false) ||
        !readCalibField(blk, at(L.r), p.R, 9, false) ||
        !readCalibField(blk, at(L.t), p.T, 3, true) ||
        !readCalibField(blk, at(L.r1), p.R1, 9, false) ||
        !readCalibField(blk, at(L.r2), p.R2, 9, false) ||
        !readCalibField(blk, at(L.p1), p.P1, 12, false) ||
        !readCalibField(blk, at(L.p2), p.P2, 12, false) ||
        !readCalibField(blk, at(L.q), p.Q, 16, false) ||
        !readCalibField(blk, at(L.dims), dims, 4, false))
        return false;

    // Millimetres to metres, for the two that live inside a matrix. T was
    // converted on the way in; these were not, because the fields they sit in
    // are otherwise unitless.
    p.P2[3] *= 0.001;
    p.Q[14] *= 1000.0;    // 1/mm -> 1/m

    p.left.fx = lk[0]; p.left.fy = lk[1]; p.left.cx = lk[2]; p.left.cy = lk[3];
    p.right.fx = rk[0]; p.right.fy = rk[1]; p.right.cx = rk[2]; p.right.cy = rk[3];
    // The input window, from the dimension field's input size: it is the frame
    // K is written in. The field counts both eyes side by side on these parts
    // (2560x720 for a 1280x720 eye), so it is halved when K's principal point
    // says so -- decided, not assumed, because a module that reports a per-eye
    // size would otherwise be halved wrongly.
    const int whole = static_cast<int>(dims[0]);
    const int halved = whole / 2;
    const bool fits_whole  = whole  > 0 && std::fabs(lk[2] - whole  * 0.5) < whole  * 0.15;
    const bool fits_halved = halved > 0 && std::fabs(lk[2] - halved * 0.5) < halved * 0.15;
    if (fits_halved && !fits_whole)      p.left.width = halved;
    else if (fits_whole && !fits_halved) p.left.width = whole;
    else {
        CNDCAM_LOG_WARN("CndUsbAdapter", "flash calibration: K's principal point " << lk[2]
                  << " sits at neither the centre of " << whole << " nor of " << halved
                  << "; the dimension field does not match the camera matrix");
        return false;
    }
    p.left.height = static_cast<int>(dims[1]);
    p.right.width = p.left.width;
    p.right.height = p.left.height;

    // The rectified output, which is what P1 is written in.
    SlotModel sm;
    if (!decodeSlotModel(blk, sm, rect_w, rect_h)) return false;
    if (sm.intr.width != p.left.width || sm.intr.height != p.left.height) {
        p.rect_width = sm.intr.width;
        p.rect_height = sm.intr.height;
    }

    p.left.num_dist = 8;
    p.right.num_dist = 8;
    p.distortion_model = DistortionModel::RationalPolynomial;
    p.baseline_m = std::sqrt(p.T[0] * p.T[0] + p.T[1] * p.T[1] + p.T[2] * p.T[2]);
    p.identity.source = CalibrationSource::DeviceFlash;

    if (!(p.P1[0] > 1.0 && p.P1[5] > 1.0)) return false;
    if (!(p.baseline_m > 0.005 && p.baseline_m < 1.0)) return false;

    // What ties the projection to the extrinsics, so a layout that has shifted
    // fails here rather than producing a model that looks reasonable. Two
    // witnesses, either enough:
    //   * Q: its focal term equals P1's and its 1/Tx term equals 1/|T|. Holds
    //     on every CND110 slot.
    //   * P2's translation equals -P1.fx * |T|. Holds on the G100+, and on no
    //     CND110 slot -- there P2[3] is written from K's focal length, in the
    //     vendor SDK's own decode as well -- which is why it cannot be the only
    //     check.
    const bool q_agrees = std::fabs(p.Q[11] - p.P1[0]) < p.P1[0] * 0.005 &&
                          std::fabs(std::fabs(p.Q[14]) * p.baseline_m - 1.0) < 0.01;
    const double expect = -p.P1[0] * p.baseline_m;
    const bool p2_agrees = std::fabs(p.P2[3] - expect) < std::fabs(expect) * 0.005;
    if (!q_agrees && !p2_agrees) return false;

    // Published consistent. The chip computes depth from P1.fx and |T| -- each
    // slot's disparity table follows them to the millimetre -- so that is the
    // rig, and a P2 that disagrees would hand any consumer that derives the
    // baseline from it (the calibration file format checks exactly this
    // relation) a baseline 5-40% off.
    p.P2[3] = expect;
    out = p;
    return true;
}

// How far into a calibration log the decoder reads: the end of the last field,
// before the table-count shift. Everything past it is tables nothing here uses.
std::uint32_t calibFieldsEnd(const esp876::layout::CalibLayout& L) {
    const esp876::layout::CalibFieldSpec fields[] = {
        L.left_fx, L.left_fy, L.left_cx, L.left_cy, L.right_fx, L.right_fy, L.right_cx,
        L.right_cy, L.left_d, L.right_d, L.r, L.t, L.r1, L.r2, L.p1, L.p2, L.q, L.dims};
    std::uint32_t end = 0;
    for (const auto& f : fields) {
        if (f.count == 0) continue;
        const std::uint32_t width = f.stride >= 4 ? 4u : 2u;
        end = std::max(end, static_cast<std::uint32_t>(f.offset) + f.stride * (f.count - 1u) + width);
    }
    return end;
}

// One slot's calibration log, read from flash once per attached module and kept
// for the life of the process.
//
// Only as far as the last field the decoder uses: about a quarter of the 4 KB
// file, so ~0.2 s a slot on a CND110 instead of ~0.9 s. Finding the slot a mode
// uses can mean reading every slot before it, and every open used to pay for
// the whole file again -- picking a camera in the viewer read it three times.
//
// The cache is keyed by the USB address as well as the serial, so re-plugging
// gives the device a new devnum and a fresh read, which is also what clears a
// stale selector length (see the ENOBUFS note in openXu()). A slot the module
// does not have is remembered too, so it costs one STALL per attachment rather
// than one per open. Slot 0 is the exception: a module always has it, so a
// failure there is taken as transient and retried next time.
//
// With a layout archive that predates calibration files only slot 0 can be
// addressed, through the plain region, and that whole file is read.
struct CalibrationSlotCache {
    struct Slots {
        std::vector<std::uint8_t> blk[esp876::layout::kCalibSlots];
        bool absent[esp876::layout::kCalibSlots] = {};
    };
    std::mutex mutex;
    std::map<std::string, Slots> slots;
    static CalibrationSlotCache& get() {
        static CalibrationSlotCache c;
        return c;
    }
    static std::string keyOf(const std::string& video_path) {
        const std::string busnum = esp876::readUsbAttr(video_path, "busnum");
        const std::string devnum = esp876::readUsbAttr(video_path, "devnum");
        return busnum.empty() || devnum.empty()
                   ? std::string()
                   : busnum + ":" + devnum + ":" + esp876::readUsbAttr(video_path, "serial");
    }
};

// After this process wrote the module's calibration: read it again next time.
void forgetCalibrationSlots(const std::string& video_path) {
    const std::string key = CalibrationSlotCache::keyOf(video_path);
    auto& c = CalibrationSlotCache::get();
    std::lock_guard<std::mutex> lock(c.mutex);
    c.slots.erase(key);
}

bool readCalibrationSlot(const std::string& video_path, int slot, std::vector<std::uint8_t>& blk) {
    if (!esp876::FlashReader::isAvailable()) return false;
    if (slot < 0 || slot >= esp876::layout::kCalibSlots) return false;
    const std::string key = CalibrationSlotCache::keyOf(video_path);
    auto& slot_cache = CalibrationSlotCache::get();
    std::mutex& cache_mutex = slot_cache.mutex;
    auto& cache = slot_cache.slots;
    if (!key.empty()) {
        std::lock_guard<std::mutex> lock(cache_mutex);
        const auto it = cache.find(key);
        if (it != cache.end()) {
            if (it->second.absent[slot]) return false;
            if (!it->second.blk[slot].empty()) {
                blk = it->second.blk[slot];
                return true;
            }
        }
    }

    esp876::FlashReader fr;
    if (!fr.open(video_path)) return false;
    std::uint32_t file_size = 0;
    const esp876::layout::CalibFile file{esp876::layout::Region::kCalibration,
                                         esp876::layout::CalibGroup::kFactory, slot};
    bool ok = false;
    if (esp876::layout::fileExtent(file, file_size)) {
        esp876::layout::CalibLayout L;
        const std::uint32_t need = esp876::layout::calibLayout(L) ? calibFieldsEnd(L) : 0;
        ok = need > 0 && fr.read(file, 0, need, blk);
        // A table count other than the one the offsets assume moves every field;
        // when that puts the last one past what was read, read the rest.
        int shift = 0;
        if (ok && (!esp876::layout::calibOffsetShift(blk.data(), blk.size(), shift) ||
                   static_cast<long>(need) + shift > static_cast<long>(blk.size())))
            ok = fr.read(file, blk);
    } else if (slot == 0) {
        ok = fr.read(esp876::layout::Region::kCalibration, blk);
    }

    if (!key.empty()) {
        std::lock_guard<std::mutex> lock(cache_mutex);
        if (ok) cache[key].blk[slot] = blk;
        else if (slot > 0) cache[key].absent[slot] = true;
    }
    return ok;
}

bool readCalibrationBlock(const std::string& video_path, std::vector<std::uint8_t>& blk) {
    return readCalibrationSlot(video_path, 0, blk);
}

// The product's specification sheet, if this backend has one for it.
const SpecSheet* specSheetOf(const std::string& video_path) {
    return specSheetFor(static_cast<std::uint16_t>(
        std::strtoul(esp876::readUsbAttr(video_path, "idProduct").c_str(), nullptr, 16)));
}

// The camera model for a mode that delivers `stream_w`x`stream_h` depth.
//
// The slot made for that size. Its P1 is then the model as calibrated, and its
// baseline the one the chip's disparity table was built from. A product with a
// sheet names the slot outright -- one read; on a CND110 every depth mode has
// one (1280x960, 1280x720 and 640x480 are slots 0, 1 and 2). Otherwise each
// slot's frame is recovered from its principal point, in order, stopping at
// the first slot the module does not have: a module calibrated for N
// resolutions fills slots 0..N-1.
//
// Failing both, the first slot scaled and centre-cropped onto the stream, which
// is what a module calibrated at one resolution gets. `exact` says which.
bool slotModelForStream(const std::string& video_path, int stream_w, int stream_h,
                        SlotModel& out, bool& exact) {
    if (const SpecSheet* sheet = specSheetOf(video_path)) {
        int slot = -1;
        std::vector<std::uint8_t> blk;
        SlotModel sm;
        if (specSlotForFrame(*sheet, stream_w, stream_h, slot) &&
            readCalibrationSlot(video_path, slot, blk) &&
            decodeSlotModel(blk, sm, stream_w, stream_h)) {
            sm.slot = slot;
            out = sm;
            exact = true;
            return true;
        }
    }
    SlotModel first;
    for (int slot = 0; slot < esp876::layout::kCalibSlots; ++slot) {
        std::vector<std::uint8_t> blk;
        if (!readCalibrationSlot(video_path, slot, blk)) break;
        SlotModel sm;
        if (!decodeSlotModel(blk, sm)) continue;
        sm.slot = slot;
        if (sm.intr.width == stream_w && sm.intr.height == stream_h) {
            out = sm;
            exact = true;
            return true;
        }
        if (first.slot < 0) first = sm;
    }
    if (first.slot < 0) return false;
    if (!scaleIntrinsicsToStream(first.intr, first.intr.width, first.intr.height, stream_w,
                                 stream_h)) {
        CNDCAM_LOG_WARN("CndUsbAdapter", "no calibration slot is for " << stream_w << "x" << stream_h
                  << ", and scaling slot " << first.slot << " (" << first.intr.width << "x"
                  << first.intr.height << ") onto it puts the principal point too far from"
                  << " the centre to be right");
        return false;
    }
    out = first;
    exact = false;
    return true;
}

// `stream_w`/`stream_h` are the geometry the chosen mode actually delivers.
bool loadIntrinsicsFromFlash(const std::string& video_path, Intrinsics& intr,
                             double& baseline_m, int stream_w, int stream_h,
                             int* calib_slot_out = nullptr) {
    SlotModel sm;
    bool exact = false;
    if (!slotModelForStream(video_path, stream_w, stream_h, sm, exact)) return false;
    intr.fx = sm.intr.fx;
    intr.fy = sm.intr.fy;
    intr.cx = sm.intr.cx;
    intr.cy = sm.intr.cy;
    intr.width = stream_w;
    intr.height = stream_h;
    intr.distortion_model = DistortionModel::None;
    intr.calibration_source = CalibrationSource::DeviceFlash;
    baseline_m = sm.baseline_m;
    if (calib_slot_out) *calib_slot_out = sm.slot;
    std::cout << "[CndUsbAdapter] intrinsics from the module's own flash, slot " << sm.slot
              << (exact ? "" : " scaled") << " for " << stream_w << "x" << stream_h
              << ": fx=" << intr.fx << " fy=" << intr.fy << " cx=" << intr.cx
              << " cy=" << intr.cy << " baseline=" << baseline_m * 1000.0 << "mm" << std::endl;
    return true;
}

// The camera model and disparity table for a mode that delivers
// `depth_w`x`depth_h`. `intr` carries the mode's size and depth scale in, and
// comes back with the model filled -- or with fx left at zero, deliberately,
// when there is none: a fabricated focal length is how a wrong point cloud ends
// up looking right.
//
// Order matters: the module's own flash is authoritative, a file is a stand-in
// for it. Reading flash needs no per-unit provisioning, so this is the normal
// path and the environment variable is only an override for bring-up.
bool cameraModelForMode(const std::string& color_path, int depth_w, int depth_h,
                        Intrinsics& intr, std::vector<std::uint8_t>& zd_table, double& baseline_m,
                        int* calib_slot_out = nullptr) {
    double baseline = 0.0;
    baseline_m = 0.0;
    if (calib_slot_out) *calib_slot_out = -1;
    if (loadIntrinsicsFromFlash(color_path, intr, baseline, depth_w, depth_h, calib_slot_out)) {
        baseline_m = baseline;
        // The disparity table follows from the same two numbers. Per slot: the
        // table the chip uses for a mode is built from that mode's P1.fx and T.
        buildZdTable(intr.fx, baseline, zd_table);
        return true;
    }
    const std::string calib = detail::environmentVariable("CNDCAM_CND_USB_CALIB");
    if (!calib.empty()) {
        if (loadIntrinsicsFromCalibYaml(calib, intr)) {
            // The same file yields the disparity table, which is what makes
            // the D11 modes selectable. Costs one pass over 2048 entries.
            buildZdTableFromCalibYaml(calib, zd_table);
            cv::FileStorage fs(calib, cv::FileStorage::READ);
            if (fs.isOpened() && !fs["baseline_m"].empty()) fs["baseline_m"] >> baseline_m;
            return true;
        }
    }
    return false;
}

// --- IChipRectification ------------------------------------------------------

void mul3(const double a[9], const double b[9], double o[9]) {
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            o[3 * r + c] = a[3 * r] * b[c] + a[3 * r + 1] * b[3 + c] + a[3 * r + 2] * b[6 + c];
}

bool inv3(const double m[9], double o[9]) {
    const double d = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) +
                     m[2] * (m[3] * m[7] - m[4] * m[6]);
    if (!(std::fabs(d) > 1e-15)) return false;
    o[0] = (m[4] * m[8] - m[5] * m[7]) / d;
    o[1] = (m[2] * m[7] - m[1] * m[8]) / d;
    o[2] = (m[1] * m[5] - m[2] * m[4]) / d;
    o[3] = (m[5] * m[6] - m[3] * m[8]) / d;
    o[4] = (m[0] * m[8] - m[2] * m[6]) / d;
    o[5] = (m[2] * m[3] - m[0] * m[5]) / d;
    o[6] = (m[3] * m[7] - m[4] * m[6]) / d;
    o[7] = (m[1] * m[6] - m[0] * m[7]) / d;
    o[8] = (m[0] * m[4] - m[1] * m[3]) / d;
    return true;
}

// The chip's homography for one eye: (P[:3,:3] * R)^-1.
bool chipHomography(const double P[12], const double R[9], double iM[9]) {
    const double K[9] = {P[0], P[1], P[2], P[4], P[5], P[6], P[8], P[9], P[10]};
    double KR[9];
    mul3(K, R, KR);
    return inv3(KR, iM);
}

int homographyBytes(const esp876::layout::RectifierHomography& h) {
    int n = 0;
    for (const auto& e : h.element) n += e.bytes;
    return n;
}

void decodeHomography(const esp876::layout::RectifierHomography& h, const std::uint8_t* bytes,
                      ChipRegisterValue out[9]) {
    for (int i = 0; i < 9; ++i) {
        const auto& e = h.element[i];
        ChipRegisterBits u = 0;
        for (int k = 0; k < e.bytes; ++k) u |= static_cast<ChipRegisterBits>(bytes[k]) << (8 * k);
        u &= (ChipRegisterBits{1} << e.bits) - 1;
        ChipRegisterValue v = static_cast<ChipRegisterValue>(u);
        if (u & (ChipRegisterBits{1} << (e.bits - 1))) v -= ChipRegisterValue{1} << e.bits;
        out[i] = v;
        bytes += e.bytes;
    }
}

// Into `bytes`, which holds the table's: only each field's own bits change, so
// anything the table keeps above them stays as it was.
void encodeHomography(const esp876::layout::RectifierHomography& h, const ChipRegisterValue v[9],
                      std::uint8_t* bytes) {
    for (int i = 0; i < 9; ++i) {
        const auto& e = h.element[i];
        const ChipRegisterBits mask = (ChipRegisterBits{1} << e.bits) - 1;
        ChipRegisterBits word = 0;
        for (int k = 0; k < e.bytes; ++k) word |= static_cast<ChipRegisterBits>(bytes[k]) << (8 * k);
        word = (word & ~mask) | (static_cast<ChipRegisterBits>(v[i]) & mask);
        for (int k = 0; k < e.bytes; ++k) bytes[k] = static_cast<std::uint8_t>(word >> (8 * k));
        bytes += e.bytes;
    }
}

void predictHomography(const esp876::layout::RectifierHomography& h, const double iM[9],
                       double ratio, ChipRegisterValue out[9]) {
    for (int i = 0; i < 9; ++i) {
        const auto& e = h.element[i];
        out[i] = static_cast<ChipRegisterValue>(iM[i] * std::ldexp(1.0, e.frac_bits) /
                                   (e.by_ratio ? ratio : 1.0));
    }
}

// Where a Rectify table (a list of 2-byte big-endian address, 1-byte value
// entries after a 2-byte big-endian length) sets `count` registers from `base`.
bool tableRegisters(const std::vector<std::uint8_t>& table, std::uint16_t base, int count,
                    std::vector<std::uint8_t>& out) {
    if (table.size() < 2) return false;
    const std::size_t used = std::min<std::size_t>(table.size(), (table[0] << 8) | table[1]);
    std::map<std::uint16_t, std::uint8_t> regs;
    for (std::size_t i = 2; i + 2 < used; i += 3)
        regs[static_cast<std::uint16_t>((table[i] << 8) | table[i + 1])] = table[i + 2];
    out.assign(static_cast<std::size_t>(count), 0);
    for (int k = 0; k < count; ++k) {
        const auto it = regs.find(static_cast<std::uint16_t>(base + k));
        if (it == regs.end()) return false;
        out[static_cast<std::size_t>(k)] = it->second;
    }
    return true;
}

// Prepare ChipRectState for a mode, before it streams: read its slot's log and
// Rectify table and check the encoding reproduces the table. Leaves `out`
// invalid, with the reason said once, when any of that fails.
void loadChipRectification(const std::string& color_path, const CaptureModeInfo& m,
                           ChipRectState& out) {
    out = ChipRectState{};
    if (!m.rectified || !m.has_depth) return;
    const auto say = [&](const std::string& why) {
        std::cout << "[CndUsbAdapter] chip rectification for " << m.description
                  << " cannot be adjusted: " << why << std::endl;
    };
    if (!esp876::layout::rectifierHomography(out.h)) return;   // older layout archive

    SlotModel sm;
    bool exact = false;
    if (!slotModelForStream(color_path, m.depth_width, m.depth_height, sm, exact) || !exact)
        return say("no calibration slot of its own");
    std::vector<std::uint8_t> blk;
    if (!readCalibrationSlot(color_path, sm.slot, blk)) return say("its slot did not read");
    esp876::layout::CalibLayout L;
    int shift = 0;
    if (!esp876::layout::calibLayout(L) ||
        !esp876::layout::calibOffsetShift(blk.data(), blk.size(), shift))
        return say("its slot did not decode");
    const auto at = [shift](esp876::layout::CalibFieldSpec f) {
        const int moved = static_cast<int>(f.offset) + shift;
        f.offset = moved > 0 ? static_cast<std::uint16_t>(moved) : 0;
        return f;
    };
    StereoRectifyParams& p = out.params;
    if (!readCalibField(blk, at(L.r1), p.R1, 9, false) ||
        !readCalibField(blk, at(L.r2), p.R2, 9, false) ||
        !readCalibField(blk, at(L.p1), p.P1, 12, true) ||
        !readCalibField(blk, at(L.p2), p.P2, 12, true))
        return say("its slot did not decode");
    p.left.width = p.right.width = p.rect_width = m.colour_width;
    p.left.height = p.right.height = p.rect_height = m.colour_height;
    p.identity.source = CalibrationSource::DeviceFlash;
    p.identity.serial_num = esp876::readUsbAttr(color_path, "serial");
    p.baseline_m = sm.baseline_m;
    p.identity.serial_num = esp876::readUsbAttr(color_path, "serial");
    p.baseline_m = sm.baseline_m;

    esp876::FlashReader fr;
    std::vector<std::uint8_t> table;
    const esp876::layout::CalibFile file{esp876::layout::Region::kRectifyTable,
                                         esp876::layout::CalibGroup::kFactory, sm.slot};
    if (!fr.open(color_path) || !fr.read(file, table)) return say("its Rectify table did not read");

    // Both eyes must reproduce: a rule that fits one eye by chance is not one
    // to write the other with.
    const int nbytes = homographyBytes(out.h);
    ChipRegisterValue worst = 0;
    for (int eye = 0; eye < 2; ++eye) {
        std::vector<std::uint8_t> regs;
        if (!tableRegisters(table, eye ? out.h.right : out.h.left, nbytes, regs))
            return say("its Rectify table does not set the homography");
        double iM[9];
        if (!chipHomography(eye ? p.P2 : p.P1, eye ? p.R2 : p.R1, iM))
            return say("its slot's projection is singular");
        ChipRegisterValue value[9], predicted[9];
        decodeHomography(out.h, regs.data(), value);
        if (value[0] == 0) return say("its Rectify table holds a zero homography");
        // The ratio, fitted over every element it scales: element 0 alone is
        // ~1500, so one LSB there moves the ratio by 0.07 % and the large
        // elements (~60000) by ~40 LSB -- a slot rewritten by a fold, whose
        // element 0 moved by one, then no longer looked like its own table.
        double sxv = 0.0, svv = 0.0;
        for (int i = 0; i < 9; ++i) {
            const auto& e = out.h.element[i];
            if (!e.by_ratio) continue;
            sxv += iM[i] * std::ldexp(1.0, e.frac_bits) * static_cast<double>(value[i]);
            svv += static_cast<double>(value[i]) * static_cast<double>(value[i]);
        }
        if (!(svv > 0.0) || !(sxv != 0.0)) return say("its Rectify table holds a zero homography");
        const double ratio = sxv / svv;
        predictHomography(out.h, iM, ratio, predicted);
        for (int i = 0; i < 9; ++i) worst = std::max(worst, std::abs(predicted[i] - value[i]));
        if (eye == 1) {
            out.table_right = regs;
            std::copy(value, value + 9, out.table_value);
            std::copy(predicted, predicted + 9, out.table_predicted);
            out.ratio = ratio;
        }
    }
    constexpr ChipRegisterValue kRoundingLsb = 4;   // the stored slot is truncated; 3 seen
    if (worst > kRoundingLsb)
        return say("its slot does not reproduce its Rectify table (" + std::to_string(worst) +
                   " LSB off)");
    out.slot = sm.slot;
    out.valid = true;

    // What a fold must find still on the module.
    out.serial = p.identity.serial_num;
    out.fingerprint = slotFingerprint(blk, table);
    out.log_bytes = blk.size();
}

// Write fixed-point values into one field of a calibration log: readCalibField()
// in reverse. False, leaving `blk` as it was, when a value does not fit.
bool writeCalibField(std::vector<std::uint8_t>& blk, const esp876::layout::CalibFieldSpec& f,
                     const double* in, int count) {
    if (f.count != count || f.stride < 4 || f.millimetres) return false;
    const std::size_t last = static_cast<std::size_t>(f.offset) +
                             static_cast<std::size_t>(f.stride) * (f.count - 1) + 4;
    if (last > blk.size()) return false;
    const double scale = std::ldexp(1.0, f.frac_bits);
    std::vector<std::int32_t> raw(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        const double v = std::nearbyint(in[i] * scale);
        if (!std::isfinite(v) || v < -2147483648.0 || v > 2147483647.0) return false;
        raw[static_cast<std::size_t>(i)] = static_cast<std::int32_t>(v);
    }
    for (int i = 0; i < count; ++i) {
        const std::size_t o = f.offset + static_cast<std::size_t>(f.stride) * i;
        const auto u = static_cast<std::uint32_t>(raw[static_cast<std::size_t>(i)]);
        for (int k = 0; k < 4; ++k) blk[o + k] = static_cast<std::uint8_t>(u >> (8 * k));
    }
    return true;
}

// Set `bytes.size()` registers from `base` in a Rectify table, where it sets
// them already. False, leaving `table` as it was, when it does not set them all.
bool patchTableRegisters(std::vector<std::uint8_t>& table, std::uint16_t base,
                         const std::vector<std::uint8_t>& bytes) {
    if (table.size() < 2) return false;
    const std::size_t used = std::min<std::size_t>(table.size(), (table[0] << 8) | table[1]);
    std::vector<std::size_t> where(bytes.size(), 0);
    std::vector<bool> found(bytes.size(), false);
    for (std::size_t i = 2; i + 2 < used; i += 3) {
        const int a = ((table[i] << 8) | table[i + 1]) - base;
        if (a >= 0 && a < static_cast<int>(bytes.size())) {
            where[static_cast<std::size_t>(a)] = i + 2;
            found[static_cast<std::size_t>(a)] = true;
        }
    }
    for (bool f : found)
        if (!f) return false;
    for (std::size_t k = 0; k < bytes.size(); ++k) table[where[k]] = bytes[k];
    return true;
}

// The right eye's registers for `R2`, relative to the slot's table as
// setChipRightRotation() writes them.
bool rightRegistersFor(const ChipRectState& c, const double R2[9], std::vector<std::uint8_t>& out) {
    double iM[9];
    if (!chipHomography(c.params.P2, R2, iM)) return false;
    ChipRegisterValue predicted[9], value[9];
    predictHomography(c.h, iM, c.ratio, predicted);
    for (int i = 0; i < 9; ++i) value[i] = c.table_value[i] + (predicted[i] - c.table_predicted[i]);
    out = c.table_right;
    encodeHomography(c.h, value, out.data());
    return true;
}

bool saveBlob(const std::string& path, const std::vector<std::uint8_t>& v) {
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(v.data()), static_cast<std::streamsize>(v.size()));
    f.close();
    return !f.fail();
}

// Fold `c` into the slot's Factory calibration on the module: R2' = M * R2 in
// its log, and the right eye's homography that R2' gives in its Rectify table,
// so the chip loads it at every stream start, on any host. Both files are saved
// under `backup_dir` first, named as cndcam_esp876_xu_probe --fs-scan names them, so
//   cndcam_esp876_xu_probe --slot-write f <slot> <a fresh --fs-scan> <backup_dir> --serial S --commit
// puts them back. Written together, read back, and rolled back on a failure.
bool foldIntoSlot(const std::string& color_path, const ChipRectState& chip, const RectifyCorrection& c,
                  const std::string& backup_dir, std::string& why) {
    namespace L = esp876::layout;
    const L::CalibFile log_file{L::Region::kCalibration, L::CalibGroup::kFactory, chip.slot};
    const L::CalibFile table_file{L::Region::kRectifyTable, L::CalibGroup::kFactory, chip.slot};
    esp876::FlashReader fr;
    if (!fr.open(color_path)) { why = "the module's flash does not open"; return false; }
    std::vector<std::uint8_t> log, table;
    if (!fr.read(log_file, log) || !fr.read(table_file, table)) {
        why = "the slot's files did not read";
        return false;
    }
    // The module must still hold what the correction was measured on.
    if (chip.log_bytes == 0 || log.size() < chip.log_bytes ||
        slotFingerprint(std::vector<std::uint8_t>(log.begin(), log.begin() + static_cast<long>(chip.log_bytes)),
                        table) != chip.fingerprint) {
        why = "the slot changed since the stream started; reopen it and measure again";
        return false;
    }

    L::CalibLayout layout;
    int shift = 0;
    if (!L::calibLayout(layout) || !L::calibOffsetShift(log.data(), log.size(), shift)) {
        why = "the slot's log does not decode";
        return false;
    }
    L::CalibFieldSpec r2 = layout.r2;
    r2.offset = static_cast<std::uint16_t>(std::max(0, static_cast<int>(r2.offset) + shift));

    double R2[9];
    correctedRightRotation(chip.params.R2, c, R2);
    std::vector<std::uint8_t> new_log = log, new_table = table, regs;
    double back[9];
    if (!writeCalibField(new_log, r2, R2, 9) || !readCalibField(new_log, r2, back, 9, false)) {
        why = "R2 does not fit the log's field";
        return false;
    }
    for (int i = 0; i < 9; ++i)
        if (std::fabs(back[i] - R2[i]) > std::ldexp(1.0, -static_cast<int>(r2.frac_bits))) {
            why = "R2 does not read back from the log's field";
            return false;
        }
    if (!rightRegistersFor(chip, back, regs) || !patchTableRegisters(new_table, chip.h.right, regs)) {
        why = "the Rectify table does not take the right eye's homography";
        return false;
    }

    std::error_code ec;
    std::filesystem::create_directories(backup_dir, ec);
    const std::string n = std::to_string(chip.slot);
    if (ec || !saveBlob(backup_dir + "/log_f" + n + ".bin", log) ||
        !saveBlob(backup_dir + "/rectify_f" + n + ".bin", table)) {
        why = "the backup could not be written to " + backup_dir + "; nothing was written";
        return false;
    }

    std::vector<esp876::FlashReader::FileWrite> writes(2);
    writes[0].file = table_file;   // the table the firmware loads, then the log the host reads
    writes[0].expected = table;
    writes[0].data = new_table;
    writes[1].file = log_file;
    writes[1].expected = log;
    writes[1].data = new_log;
    esp876::FlashReader::SetReport report;
    using S = esp876::FlashReader::SetResult;
    switch (fr.writeFiles(writes, &report)) {
    case S::kOk: return true;
    case S::kRefused: why = "the module refused the write; nothing was written"; return false;
    case S::kRolledBack: why = "the write failed and the slot was put back as it was"; return false;
    case S::kRollbackFailed:
        why = "the write failed and so did putting it back: restore slot " + n + " from " + backup_dir;
        return false;
    }
    return false;
}

}  // namespace
#endif

// Bring up the XU/V4L2 transport. Returns false without side effects the caller
// has to undo.
#if defined(__linux__) || defined(_WIN32)
// XuDevice::lastError() as text: an errno on Linux, a Windows error code on
// Windows.
static std::string xuErrorText(int err) {
#if defined(__linux__)
    std::string text = std::strerror(err);
    if (err == EACCES || err == EPERM) text += " (no permission for the device node)";
    if (err == EBUSY) text += " (another process holds it)";
    return text;
#else
    char buf[32];
    std::snprintf(buf, sizeof buf, "error 0x%08x", static_cast<unsigned>(err));
    return buf;
#endif
}
#endif

bool CndUsbAdapter::openXu(const OpenParams& params) {
#if defined(__linux__) || defined(_WIN32)
    auto xu = std::make_unique<XuTransport>();
    if (!xu->locateNodes(params.serial)) return false;
    // Only the node owning the VideoControl interface answers Extension Unit
    // queries; the others return ENOTTY. A device that does not answer is not
    // an eSP876 we can drive this way, which open() reports. Say how it
    // failed: that is the reason open() returns (takeFailure()). With no
    // errno, XuDevice::open() has already warned why.
    if (!xu->xu.open(xu->color_path)) {
        if (const int err = xu->xu.lastError()) {
            CNDCAM_LOG_WARN("CndUsbAdapter", xu->color_path
                      << " does not answer Extension Unit queries: " << xuErrorText(err));
        }
        return false;
    }

    // Before the mode list is built, because it decides what goes in it.
    xu->interleave_supported = xu->probeInterleave();

    xu->buildModes();
    if (xu->modes.empty()) {
        CNDCAM_MAKE_ERROR(StatusCode::NotSupported, "CndUsbAdapter", "the device offered no capture mode");
        return false;
    }

    // The device has now said what it is, which it could not before the nodes
    // were located. Re-resolve against its own profile, but only the fields the
    // caller left unset: an explicit request stays explicit.
    OpenParams want = params;
    DeviceModel detected{};
    if (modelForProductId(xu->product_id, detected) && detected != want.model) {
        const OpenParams asked = original_params_;
        const auto& profile = getProductProfile(detected);
        if (asked.width <= 0) want.width = profile.default_width;
        if (asked.height <= 0) want.height = profile.default_height;
        if (asked.fps <= 0) want.fps = profile.default_fps;
        CNDCAM_LOG_WARN("CndUsbAdapter", "product 0x" << std::hex << xu->product_id << std::dec
                  << " has its own profile; unset defaults now " << want.width << "x"
                  << want.height << " @" << want.fps);
    }
    const OpenParams& params_ref = want;

    // Pick the mode matching the requested geometry; 0 means "don't care".
    // open() defaults to a colour+depth mode in the millimetre format, which is
    // what a caller that says nothing wants; the depth-only and disparity modes
    // are reached deliberately through setCaptureMode().
    //
    // The rate is the one part that is relaxed rather than required. The
    // defaults come from the product profile, which names the rate the product
    // reaches on a USB 3 link; the same geometry on a USB 2.0 link is offered
    // only at a fraction of it -- 1280x720 at 5 instead of 30 on a CND110. A
    // caller that asked for nothing in particular wants the camera to open, so
    // an exact rate match is preferred and the fastest rate the geometry does
    // offer is accepted after it. A caller that named a rate still gets only
    // that rate.
    const CaptureModeInfo* chosen = nullptr;
    const bool fps_requested = original_params_.fps > 0;
    for (const auto& m : xu->modes) {
        if (!m.has_colour || m.needs_lookup_table) continue;
        if (params_ref.width > 0 && m.colour_width != params_ref.width) continue;
        if (params_ref.height > 0 && m.colour_height != params_ref.height) continue;
        if (params_ref.fps > 0 && m.fps != params_ref.fps) continue;
        chosen = &m;
        break;
    }
    if (!chosen && !fps_requested) {
        for (const auto& m : xu->modes) {
            if (!m.has_colour || m.needs_lookup_table) continue;
            if (params_ref.width > 0 && m.colour_width != params_ref.width) continue;
            if (params_ref.height > 0 && m.colour_height != params_ref.height) continue;
            if (!chosen || m.fps > chosen->fps) chosen = &m;
        }
        if (chosen) {
            CNDCAM_LOG_WARN("CndUsbAdapter", params_ref.width << "x" << params_ref.height
                      << " is not offered at " << params_ref.fps << " fps on this link; opening at "
                      << chosen->fps);
        }
    }
    if (!chosen) {
        CNDCAM_MAKE_ERROR(StatusCode::NotSupported, "CndUsbAdapter", "no colour+depth millimetre mode matches " << params_ref.width
                  << "x" << params_ref.height << " @" << params_ref.fps << "; " << xu->modes.size()
                  << " modes available");
        return false;
    }

    // The pins are not started here. STREAMON to the first frame takes the
    // module ~4 s (measured on a CND110; the kernel's part is ~10 ms), and a
    // caller that opens only to read listCaptureModes(), or that moves straight
    // on to setCaptureMode(), would pay that for a stream it never reads -- and
    // ~2.6 s more to stop it again while the module is still starting. So the
    // first grab() or setCaptureMode() starts the pins, once, in the mode that
    // is wanted by then.
    //
    // The cost: a mode the module will not stream is reported by that first
    // grab() rather than by open(). The XU transport itself has been proven by
    // this point -- the Extension Unit answered and the interleave probe went
    // through it -- so what is left to fail is the mode.
    xu->mode_byte = xu->modeByteFor(chosen->id);
    xu->format = esp876::depthFormatOf(xu->mode_byte);
    xu->active_mode = chosen->id;
#if defined(__linux__)
    xu->ctrl_fd = ::open(xu->color_path.c_str(), O_RDWR);
#elif defined(_WIN32)
    xu->controls.open(xu->color_path);
#endif

    // Z16 in millimetres, which is what Z14 already is. The camera model is a
    // separate question from the depth values: depth is correct millimetres
    // either way, and fx/cx are what a point cloud or a hover readout needs.
    xu->intr_base = Intrinsics{};
    xu->intr_base.width = chosen->depth_width;
    xu->intr_base.height = chosen->depth_height;
    xu->intr_base.depth_scale = 0.001;
    xu->intr_base.distortion_model = DistortionModel::None;   // rectified output
    int initial_slot = -1;
    const bool have_model = cameraModelForMode(xu->color_path, chosen->depth_width,
                                               chosen->depth_height, xu->intr_base,
                                               xu->zd_base_table, xu->baseline_m,
                                               &initial_slot);
    xu->intr = xu->intr_base;
    xu->zd_table = xu->zd_base_table;
    loadChipRectification(xu->color_path, *chosen, xu->chip);
    if (initial_slot < 0 && xu->chip.slot >= 0) initial_slot = xu->chip.slot;
    xu->calib_slot = (initial_slot >= 0) ? initial_slot : 0;
    {
        DeviceModel pid_model{};
        const ThermalHardwareProfile hw_profile = modelForProductId(xu->product_id, pid_model)
            ? resolveThermalHardwareProfile(pid_model, parseEnvThermalEnclosure())
            : ThermalHardwareProfile::Unknown;
        xu->thermal_profile_spec = getThermalHardwareProfileSpec(hw_profile);
    }
    xu->initThermalCompensation(/*load_env=*/true);
    if (!have_model) {
        std::cout << "[CndUsbAdapter] no camera model on this transport (fx=0). The module's"
                     " flash holds one and is normally read here, so this means the read"
                     " failed or the block did not pass the decoder's checks. A read that"
                     " fails with ENOBUFS means the driver's cached length for the flash"
                     " data selector is stale -- re-plug the module, or rebind the driver"
                     " with `sudo cndcam_esp876_xu_probe --recover-xu`. Otherwise set"
                     " CNDCAM_CND_USB_CALIB=<rectify yaml>. Depth is metric regardless --"
                     " only the point cloud and hover readout need this."
                  << std::endl;
    }
    xu->seq = 0;
    xu->open_flag = true;

    if (!readEsp876FirmwareVersion(xu->color_path, firmware_version_)) firmware_version_.clear();
    serial_number_ = esp876::readUsbAttr(xu->color_path, "serial");
    std::cout << "[CndUsbAdapter] XU transport: " << chosen->description << " colour="
              << xu->color_path << " depth=" << xu->depth_path
              << " calibration=" << toString(xu->intr.calibration_source)
              << " firmware=" << (firmware_version_.empty() ? "?" : firmware_version_)
              << " (streams on first grab)" << std::endl;
    if (have_model) {
        if (!xu->thermal_profile_spec.calibrated) {
            std::cout << "[CndUsbAdapter] thermal comp: inactive (profile="
                      << toString(xu->thermal_profile_spec.profile) << ", uncalibrated)"
                      << std::endl;
        } else if (!xu->thermal_cfg.enabled) {
            std::cout << "[CndUsbAdapter] thermal comp: disabled (profile="
                      << toString(xu->thermal_profile_spec.profile)
                      << ", source=" << xu->thermal_source << ")" << std::endl;
        } else if (xu->thermal_temp_valid) {
            std::cout << "[CndUsbAdapter] thermal comp: active (profile="
                      << toString(xu->thermal_profile_spec.profile)
                      << ", source=" << xu->thermal_source
                      << ") T=" << xu->thermal_temp_c
                      << "C Tcal=" << xu->thermal_cfg.t_cal_c
                      << "C fx=" << xu->intr_base.fx << "->" << xu->intr.fx
                      << " slope1=" << xu->thermal_cfg.dd_slope1_px_per_c
                      << " dd_static=" << xu->thermal_cfg.dd_static_1280_px << "px" << std::endl;
        }
    }
    xu_ = std::move(xu);
    xu_->startThermalPollThread();
    width_ = chosen->colour_width;
    height_ = chosen->colour_height;
    fps_ = chosen->fps;
    intr_ = xu_->intr;
    is_open_ = true;
    return true;
#else
    (void)params;
    return false;
#endif
}

bool CndUsbAdapter::open(const OpenParams& params) {
    beginOperation();
    const bool ok = openImpl(params);
    last_status_ = ok ? Status::Ok() : takeFailure(StatusCode::BackendError, "open failed");
    return ok;
}

bool CndUsbAdapter::openImpl(const OpenParams& params) {
    // Kept so the transport can tell "the caller asked for 1280x720" from
    // "resolveOpenParams() filled 1280x720 in"; see modelForProductId().
    original_params_ = params;
    const OpenParams resolved = resolveOpenParams(params);
    width_ = resolved.width;
    height_ = resolved.height;
    fps_ = resolved.fps;

    close();
    if (openXu(resolved)) return true;

    CNDCAM_LOG_INFO("CndUsbAdapter", "could not open the device: no eSP876 answering "
                 "Extension Unit queries was found.");
    return false;
}

void CndUsbAdapter::close() {
#if defined(__linux__) || defined(_WIN32)
    if (xu_) {
        xu_->stopThermalPollThread();
        xu_->color_node.close();
        xu_->depth_node.close();
        xu_->xu.close();
#if defined(__linux__)
        if (xu_->ctrl_fd >= 0) ::close(xu_->ctrl_fd);
#elif defined(_WIN32)
        xu_->controls.close();
#endif
        xu_.reset();
        is_open_ = false;
        return;
    }
#endif
    is_open_ = false;
}

bool CndUsbAdapter::isOpen() const { return is_open_; }

bool CndUsbAdapter::grab(Frame& out) {
    beginOperation();
    const bool ok = grabImpl(out);
    if (ok) {
        last_status_ = Status::Ok();
    } else if (!isOpen()) {
        last_status_ = Status::Error(StatusCode::Disconnected, "device is not open (closed or lost)");
    } else {
        last_status_ = takeFailure(StatusCode::Timeout, "no frame delivered");
#if defined(__linux__) || defined(_WIN32)
        // The capture node vanishing is an unplug, not a slow frame: say so, and let go
        // of the dead nodes so isOpen() is false and the owner can reopen after a replug.
        if (xu_ && (xu_->color_node.lost() || xu_->depth_node.lost())) {
            const CaptureNode& gone = xu_->color_node.lost() ? xu_->color_node : xu_->depth_node;
            if (gone.lostCode() == StatusCode::DeviceBusy) {
                // Windows only. Another application has the camera: V4L2 refuses
                // it at S_FMT inside startSequence(), Media Foundation only at the
                // first frame. Log and close it the way the Linux path does, so
                // the log and the status read the same on both.
                const CaptureModeInfo* mode = xu_->findMode(xu_->active_mode);
                CNDCAM_LOG_WARN("CndUsbAdapter", "start " << gone.width() << "x" << gone.height()
                          << " on " << gone.path() << ": Device or resource busy");
                CNDCAM_LOG_WARN("CndUsbAdapter", (mode ? mode->description : "the open mode")
                          << " did not start streaming; closing");
                xu_->retired.push_back(xu_->active_mode);
                xu_->color_node.close();
                xu_->depth_node.close();
                xu_->streaming = false;
                xu_->open_flag = false;
                xu_->active_mode = -1;
                is_open_ = false;
                last_status_ = Status::Error(StatusCode::Disconnected, "device is not open (closed or lost)");
                return ok;
            }
            last_status_ = recordStatus(
                Status::Error(StatusCode::Disconnected, "capture device lost: " + gone.lostReason(),
                              gone.lostErrno()),
                "CndUsbAdapter");
            xu_->color_node.close();
            xu_->depth_node.close();
            xu_->streaming = false;
            xu_->open_flag = false;
            xu_->active_mode = -1;
            is_open_ = false;
        }
#endif
    }
    return ok;
}

bool CndUsbAdapter::grabImpl(Frame& out) {
    if (!is_open_) return false;
#if defined(__linux__) || defined(_WIN32)
    if (xu_) {
        const CaptureModeInfo* mode = xu_->findMode(xu_->active_mode);
        const bool want_colour = mode ? mode->has_colour : true;

        // open() left the pins stopped. A mode that will not start here will
        // not start on the next call either, and retrying one is what has taken
        // these modules off the bus (see `retired`), so it closes the camera.
        if (!xu_->streaming) {
            if (!mode || !xu_->startSequence(*mode)) {
                CNDCAM_LOG_WARN("CndUsbAdapter", (mode ? mode->description : "the open mode")
                          << " did not start streaming; closing");
                xu_->retired.push_back(xu_->active_mode);
                xu_->color_node.close();
                xu_->depth_node.close();
                xu_->open_flag = false;
                xu_->active_mode = -1;
                is_open_ = false;
                return false;
            }
        }

        // The two pins are independent streams, so their buffers can be a frame
        // or two apart at start-up. The embedded counter is what says two
        // buffers belong to the same instant; advance whichever side is behind
        // until they agree, rather than assuming the queues are aligned.
        //
        // A depth-only mode has no second stream to pair with and skips all of
        // that -- and must not touch the colour node, which was never opened.
        const std::uint8_t* cdata = nullptr;
        const std::uint8_t* ddata = nullptr;
        std::size_t cbytes = 0, dbytes = 0;
        std::uint64_t cts = 0, dts = 0;
        int ci = -1;
        // The colour pin is MJPEG on a USB 2.0 link, and for the widest pair
        // modes on USB 3. That changes how the two pins are paired, below.
        const bool colour_mjpeg = xu_->color_node.isMjpeg();
        if (want_colour) {
            // Skip buffers the driver marked incomplete rather than handing a
            // truncated frame to the decoder. Bounded, because a link that is
            // genuinely out of bandwidth marks every buffer, and spinning here
            // would turn that into a hang instead of a reported failure.
            constexpr int kIncompleteRetries = 4;
            bool incomplete = false;
            for (int tries = 0;; ++tries) {
                ci = xu_->color_node.dequeue(cdata, cbytes, &cts, &incomplete);
                if (ci < 0) return false;
                if (!incomplete || tries >= kIncompleteRetries) break;
                xu_->color_node.requeue(ci);
            }
            if (incomplete) {
                ++xu_->incomplete_colour;
                if (xu_->incomplete_colour == 1 || xu_->incomplete_colour % 100 == 0) {
                    CNDCAM_LOG_WARN("CndUsbAdapter", "colour payload arriving incomplete ("
                              << xu_->incomplete_colour
                              << " so far); the link cannot carry this size and rate with depth");
                }
                xu_->color_node.requeue(ci);
                return false;
            }
        }
        int di = xu_->depth_node.dequeue(ddata, dbytes, &dts);
        if (di < 0) {
            xu_->color_node.requeue(ci);
            return false;
        }
        if (xu_->vendor_settings_pending) xu_->applyVendorDepthSettings();
        if (want_colour && !colour_mjpeg) {
            std::uint16_t cc = esp876::frameCounterFromRaw(cdata, cbytes);
            std::uint16_t dc = esp876::frameCounterFromRaw(ddata, dbytes);
            for (int tries = 0; cc != dc && tries < kSyncSearchFrames; ++tries) {
                // 16-bit counters wrap, so compare as a signed difference.
                const int diff = static_cast<std::int16_t>(cc - dc);
                if (diff < 0) {
                    xu_->color_node.requeue(ci);
                    ci = xu_->color_node.dequeue(cdata, cbytes, &cts);
                    if (ci < 0) break;
                    cc = esp876::frameCounterFromRaw(cdata, cbytes);
                } else {
                    xu_->depth_node.requeue(di);
                    di = xu_->depth_node.dequeue(ddata, dbytes, &dts);
                    if (di < 0) break;
                    dc = esp876::frameCounterFromRaw(ddata, dbytes);
                }
            }
            if (ci < 0 || di < 0) {
                xu_->color_node.requeue(ci);
                xu_->depth_node.requeue(di);
                return false;
            }
        } else if (want_colour) {
            // MJPEG: the embedded counter is unreachable. It is written into the
            // LSBs of the first sixteen bytes of the uncompressed payload, and
            // JPEG is lossy -- measured on a CND110, every one of those LSBs
            // reads 0 after decoding, so the counter is not merely moved, it is
            // destroyed. The buffers' own V4L2 capture timestamps are what is
            // left, and they are good enough here precisely because this case
            // only arises at low rates: at 5 fps the pins are 200 ms apart, far
            // wider than the jitter being resolved.
            const int rate = std::max({xu_->depth_node.fps(), xu_->color_node.fps(), 1});
            const std::int64_t tolerance_ns = 500000000ll / rate;   // half a frame
            // Far fewer attempts than the counter path allows, and for a
            // different reason: every attempt here costs a blocking dequeue, so
            // a bound of 24 is 24 frame intervals -- nearly five seconds at the
            // 5 fps this case runs at, which stalls the caller rather than
            // helping it. Two streams started together are at most a frame or
            // two apart, so a handful of attempts either closes the gap or
            // proves it is not going to close.
            constexpr int kTimestampSyncFrames = 4;
            bool paired = false;
            for (int tries = 0; tries < kTimestampSyncFrames; ++tries) {
                const std::int64_t diff =
                    static_cast<std::int64_t>(cts) - static_cast<std::int64_t>(dts);
                if (diff > -tolerance_ns && diff < tolerance_ns) { paired = true; break; }
                if (diff < 0) {
                    xu_->color_node.requeue(ci);
                    ci = xu_->color_node.dequeue(cdata, cbytes, &cts);
                    if (ci < 0) break;
                } else {
                    xu_->depth_node.requeue(di);
                    di = xu_->depth_node.dequeue(ddata, dbytes, &dts);
                    if (di < 0) break;
                }
            }
            if (ci < 0 || di < 0) {
                xu_->color_node.requeue(ci);
                xu_->depth_node.requeue(di);
                return false;
            }
            // Deliver the unpaired pair rather than failing. The two buffers are
            // then a frame or so apart, which is a visible artefact only on
            // motion -- and dropping the frame instead would hand the caller
            // nothing at all on a link where frames are already scarce. Said
            // once, because the condition persists.
            if (!paired && !xu_->warned_unpaired) {
                xu_->warned_unpaired = true;
                CNDCAM_LOG_WARN("CndUsbAdapter", "colour and depth timestamps stay more than half a "
                             "frame apart; delivering them unpaired");
            }
        }

        const int dw = xu_->depth_node.width(), dh = xu_->depth_node.height();

        // YUYV to BGR for the colour frame, when there is one. The first 16
        // bytes have had their LSBs overwritten by the counter, which is
        // invisible at 8-bit display depth.
        const bool colour_is_pair = mode ? mode->colour_is_pair : false;
        cv::Mat color, color_right;
        if (want_colour) {
            const int cw = xu_->color_node.width(), ch = xu_->color_node.height();
            if (colour_mjpeg) {
                // A real JPEG stream, so bytesused is the compressed length and
                // the geometry comes from the decoder rather than the format.
                const cv::Mat encoded(1, static_cast<int>(cbytes), CV_8UC1,
                                      const_cast<std::uint8_t*>(cdata));
                cv::Mat bgr = cv::imdecode(encoded, cv::IMREAD_COLOR);
                if (bgr.empty() || bgr.cols != cw || bgr.rows != ch) {
                    char head[32] = {};
                    for (int b = 0; b < 4 && static_cast<std::size_t>(b) < cbytes; ++b)
                        std::snprintf(head + b * 3, 4, "%02x ", cdata[b]);
                    CNDCAM_LOG_WARN("CndUsbAdapter", "MJPEG decode gave "
                              << (bgr.empty() ? std::string("nothing")
                                              : std::to_string(bgr.cols) + "x" +
                                                    std::to_string(bgr.rows))
                              << " for " << cw << "x" << ch << " (" << cbytes
                              << " bytes, starts " << head << ")");
                    xu_->color_node.requeue(ci);
                    xu_->depth_node.requeue(di);
                    return false;
                }
                if (colour_is_pair) {
                    // Already BGR, so the halves are clones of ROIs: unlike the
                    // YUYV path there is no conversion to fold the split into.
                    const int half = cw / 2;
                    color = bgr(cv::Rect(0, 0, half, ch)).clone();
                    color_right = bgr(cv::Rect(half, 0, cw - half, ch)).clone();
                } else {
                    color = std::move(bgr);
                }
            } else {
                const cv::Mat yuyv(ch, cw, CV_8UC2, const_cast<std::uint8_t*>(cdata));
                if (colour_is_pair) {
                    // Convert each half straight from its YUYV ROI, so both eyes
                    // come out packed. Converting the whole frame and cloning halves
                    // is bit-identical and costs an extra copy of each eye; the half
                    // boundary is even, so it lands on a YUYV pair boundary.
                    const int half = cw / 2;
                    cv::cvtColor(yuyv(cv::Rect(0, 0, half, ch)), color, cv::COLOR_YUV2BGR_YUYV);
                    cv::cvtColor(yuyv(cv::Rect(half, 0, cw - half, ch)), color_right,
                                 cv::COLOR_YUV2BGR_YUYV);
                } else {
                    cv::cvtColor(yuyv, color, cv::COLOR_YUV2BGR_YUYV);
                }
            }
        }

        cv::Mat depth(dh, dw, CV_16UC1);
        Intrinsics frame_intr{};
        double frame_baseline_m = 0.0;
        std::shared_ptr<const XuTransport::ThermalLutSnapshot> snap;
        {
            std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
            if (xu_->thermal_temp_valid && xu_->intr_base.fx > 0.0 && xu_->baseline_m > 0.0) {
                const bool temp_shifted = xu_->thermal_cfg.enabled &&
                    (xu_->z14_comp_lut.empty() ||
                     std::abs(xu_->thermal_temp_c - xu_->thermal_lut_temp_c) >=
                         std::max(0.0, xu_->thermal_cfg.lut_hysteresis_c));
                if (xu_->thermal_dirty || temp_shifted)
                    xu_->rebuildThermalLutsLocked(xu_->thermal_temp_c);
            }
            snap = xu_->thermal_snapshot;
            frame_intr = snap ? snap->intr : xu_->intr;
            frame_baseline_m = snap ? snap->baseline_m : xu_->baseline_m;
        }
        const std::uint8_t* zd_ptr =
            (snap && !snap->zd_table.empty()) ? snap->zd_table.data() : nullptr;
        if (!esp876::decodeDepthToZ16(ddata, dbytes, xu_->format, dw, dh,
                                      zd_ptr, depth.ptr<std::uint16_t>())) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "depth decode failed (" << dbytes << " bytes for " << dw
                      << "x" << dh << ")");
            xu_->color_node.requeue(ci);
            xu_->depth_node.requeue(di);
            return false;
        }
        if (xu_->format == esp876::DepthFormat::kZ14 && snap && snap->comp_enabled &&
            !snap->z14_comp_lut.empty()) {
            esp876::applyZ14CompLut(depth.ptr<std::uint16_t>(),
                                    static_cast<std::size_t>(dw) * static_cast<std::size_t>(dh),
                                    snap->z14_comp_lut);
        }

        xu_->color_node.requeue(ci);
        xu_->depth_node.requeue(di);


        detail::wrapFrame(out, std::move(color), PixelFormat::BGR8, std::move(depth),
                          PixelFormat::Z16, std::move(color_right));
        out.intrinsics = frame_intr;
        out.disparity_baseline_m = frame_baseline_m;
        out.setCaptureMeta(
            static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()),
            xu_->seq++);
        return true;
    }
#endif
    (void)out;
    return false;
}

Intrinsics CndUsbAdapter::intrinsics() const {
#if defined(__linux__) || defined(_WIN32)
    if (xu_) {
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        return xu_->intr;
    }
#endif
    return intr_;
}



// --- ISensorExposureControl over the sensor I2C pass-through, XU transport ---
//
// The firmware's AE loop writes the sensors directly and never touches the UVC
// exposure control (exposureTracksAuto()), so the sensors are asked instead.
// Only sensors known by part answer: the registers and their units are the
// part's, and a module with another sensor reports none rather than numbers
// read off the wrong map.
#if defined(__linux__) || defined(_WIN32)
namespace {
// S5K3LUSX03, the CND110's sensor per its eSP876U specification sheet, at the
// I2C address it answered on there (one of the four its pins can select).
// Standard MIPI CCI registers.
constexpr std::uint8_t  kS5k3luSlave       = 0x20;
constexpr std::uint16_t kS5k3luRegModelId  = 0x0000;
constexpr std::uint16_t kS5k3luModelId     = 0x34CB;
constexpr std::uint16_t kS5k3luRegCoarse   = 0x0202;   // integration time, lines
constexpr std::uint16_t kS5k3luRegAnalog   = 0x0204;
// Digital gain. Named for green on red rows, but the module's AE writes only
// this one and leaves 0x0210..0x0214 at x1, and the picture follows it as a
// gain on every colour: MEASURED on a CND110, AE off, x13.6 * x2 replaced by
// x16 * x1.5 darkened the frame by the ratio with no shift in colour.
constexpr std::uint16_t kS5k3luRegDigital  = 0x020E;
constexpr std::uint16_t kS5k3luRegFrameLen = 0x0340;   // frame_length_lines
// coarse_integration_time_min and _max_margin, RO: the shortest time in lines,
// and how many lines short of the frame the longest must stop.
constexpr std::uint16_t kS5k3luRegCoarseMin    = 0x1004;
constexpr std::uint16_t kS5k3luRegCoarseMargin = 0x1006;
constexpr std::uint16_t kS5k3luRegAnalogMin = 0x0084;  // analogue_gain_code_min, RO
constexpr std::uint16_t kS5k3luRegAnalogMax = 0x0086;  // analogue_gain_code_max, RO
constexpr double kS5k3luAnalogUnity  = 32.0;           // code for x1
constexpr double kS5k3luDigitalUnity = 256.0;          // digital_gain_step_size
// Total gain split as the sensor's Tegra driver splits it (cns_gmsl_adapter's
// kS5k3luAnalogGainMax and gain_factor): analogue up to x16, digital on top of
// that, x64 in all. The sensor states an analogue maximum of its own (x32 on
// the CND110), but the GMSL module's noise measurement showed gain past x16
// behaving as digital, so the same split holds here and the two demos' Gain
// rows mean the same thing.
constexpr double kS5k3luAnalogCeiling = 16.0;
constexpr double kS5k3luGainMax = 64.0;

// How many of the chip's two sensor ports hold an S5K3LU. A sensor that is
// powered down between streams does not answer, so 0 is not remembered by the
// callers: they ask again next time.
int countS5k3luSensors(const esp876::XuDevice& xu) {
    int count = 0;
    for (int port = 0; port < 2; ++port) {
        std::uint16_t id = 0;
        if (!xu.readSensorRegister(port, kS5k3luSlave, kS5k3luRegModelId, id) ||
            id != kS5k3luModelId)
            break;
        ++count;
    }
    return count;
}

// The integration time comes back in lines. A line's duration needs the
// sensor's pixel clock, which the module does not report, but the frame is
// frame_length_lines of them and lasts 1/fps, so the ratio does without it.
bool readS5k3luExposure(const esp876::XuDevice& xu, int port, int fps, SensorExposure& out) {
    std::uint16_t coarse = 0, frame_len = 0, analog = 0, digital = 0;
    if (fps <= 0 ||
        !xu.readSensorRegister(port, kS5k3luSlave, kS5k3luRegCoarse, coarse) ||
        !xu.readSensorRegister(port, kS5k3luSlave, kS5k3luRegFrameLen, frame_len) ||
        !xu.readSensorRegister(port, kS5k3luSlave, kS5k3luRegAnalog, analog) ||
        !xu.readSensorRegister(port, kS5k3luSlave, kS5k3luRegDigital, digital) ||
        frame_len == 0)
        return false;
    out.exposure_ms = 1000.0 / fps * coarse / frame_len;
    out.analog_gain = analog / kS5k3luAnalogUnity;
    out.digital_gain = digital / kS5k3luDigitalUnity;
    return true;
}

// The sensor states its own analogue limits; the datasheet's are x1 .. x32.
bool readS5k3luAnalogCodes(const esp876::XuDevice& xu, int port, std::uint16_t& min_code,
                           std::uint16_t& max_code) {
    return xu.readSensorRegister(port, kS5k3luSlave, kS5k3luRegAnalogMin, min_code) &&
           xu.readSensorRegister(port, kS5k3luSlave, kS5k3luRegAnalogMax, max_code) &&
           min_code > 0 && max_code >= min_code;
}

bool readS5k3luGainRange(const esp876::XuDevice& xu, int port, double& min, double& max) {
    std::uint16_t lo = 0, hi = 0;
    if (!readS5k3luAnalogCodes(xu, port, lo, hi)) return false;
    min = lo / kS5k3luAnalogUnity;
    max = kS5k3luGainMax;
    return true;
}

// Analogue first, up to the ceiling; the rest goes to digital, the one
// register the module's AE uses. Measured on a CND110 with its AE off: both
// hold. With AE on the module rewrites them within about 100 ms.
bool writeS5k3luGain(const esp876::XuDevice& xu, int port, double gain) {
    std::uint16_t lo = 0, hi = 0;
    if (!readS5k3luAnalogCodes(xu, port, lo, hi)) return false;
    gain = std::clamp(gain, lo / kS5k3luAnalogUnity, kS5k3luGainMax);
    const long ceiling = std::min<long>(hi, std::lround(kS5k3luAnalogCeiling * kS5k3luAnalogUnity));
    const auto analog = static_cast<std::uint16_t>(
        std::clamp<long>(std::lround(gain * kS5k3luAnalogUnity), lo, ceiling));
    // x1 exactly below the ceiling: analogue's own steps carry it there.
    const double digital_x = analog < ceiling ? 1.0 : std::max(1.0, gain / (analog / kS5k3luAnalogUnity));
    const auto digital = static_cast<std::uint16_t>(std::lround(digital_x * kS5k3luDigitalUnity));
    return xu.writeSensorRegister(port, kS5k3luSlave, kS5k3luRegAnalog, analog) &&
           xu.writeSensorRegister(port, kS5k3luSlave, kS5k3luRegDigital, digital);
}

// The split above, one side at a time: analogue from the sensor's minimum to
// the ceiling, digital from x1 to the x64 total over that ceiling.
bool readS5k3luAnalogRange(const esp876::XuDevice& xu, int port, double& min, double& max) {
    std::uint16_t lo = 0, hi = 0;
    if (!readS5k3luAnalogCodes(xu, port, lo, hi)) return false;
    min = lo / kS5k3luAnalogUnity;
    max = std::min<long>(hi, std::lround(kS5k3luAnalogCeiling * kS5k3luAnalogUnity)) /
          kS5k3luAnalogUnity;
    return true;
}

bool writeS5k3luAnalogGain(const esp876::XuDevice& xu, int port, double gain) {
    double lo = 0.0, hi = 0.0;
    if (!readS5k3luAnalogRange(xu, port, lo, hi)) return false;
    const auto code = static_cast<std::uint16_t>(
        std::lround(std::clamp(gain, lo, hi) * kS5k3luAnalogUnity));
    return xu.writeSensorRegister(port, kS5k3luSlave, kS5k3luRegAnalog, code);
}

constexpr double kS5k3luDigitalMax = kS5k3luGainMax / kS5k3luAnalogCeiling;

bool writeS5k3luDigitalGain(const esp876::XuDevice& xu, int port, double gain) {
    const auto code = static_cast<std::uint16_t>(
        std::lround(std::clamp(gain, 1.0, kS5k3luDigitalMax) * kS5k3luDigitalUnity));
    return xu.writeSensorRegister(port, kS5k3luSlave, kS5k3luRegDigital, code);
}

// The integration time in lines, by the sensor's own limits. Its margin is the
// datasheet's, which is stricter than the module's AE: that runs 906 lines in a
// 909-line frame where the sensor states 22 (MEASURED, CND110 at 1280x720@30).
// The stated limit is kept, at the cost of the last 0.7 ms at 30 fps.
bool readS5k3luCoarseLimits(const esp876::XuDevice& xu, int port, std::uint16_t& lo,
                            std::uint16_t& hi, std::uint16_t& frame_len) {
    std::uint16_t margin = 0;
    if (!xu.readSensorRegister(port, kS5k3luSlave, kS5k3luRegCoarseMin, lo) ||
        !xu.readSensorRegister(port, kS5k3luSlave, kS5k3luRegCoarseMargin, margin) ||
        !xu.readSensorRegister(port, kS5k3luSlave, kS5k3luRegFrameLen, frame_len) ||
        frame_len <= margin)
        return false;
    lo = std::max<std::uint16_t>(lo, 1);
    hi = static_cast<std::uint16_t>(frame_len - margin);
    return hi >= lo;
}

bool readS5k3luExposureRange(const esp876::XuDevice& xu, int port, int fps, double& min_ms,
                             double& max_ms) {
    std::uint16_t lo = 0, hi = 0, frame_len = 0;
    if (fps <= 0 || !readS5k3luCoarseLimits(xu, port, lo, hi, frame_len)) return false;
    const double ms_per_line = 1000.0 / fps / frame_len;
    min_ms = lo * ms_per_line;
    max_ms = hi * ms_per_line;
    return true;
}

// Held with the module's AE off: MEASURED on a CND110, 5, 10, 20 and 2 ms each
// read back unchanged for 2 s, gains untouched, the picture following. A UVC
// exposure write afterwards puts the frame's maximum back.
bool writeS5k3luExposure(const esp876::XuDevice& xu, int port, int fps, double ms) {
    std::uint16_t lo = 0, hi = 0, frame_len = 0;
    if (fps <= 0 || !readS5k3luCoarseLimits(xu, port, lo, hi, frame_len)) return false;
    const long lines = std::lround(ms * fps * frame_len / 1000.0);
    const auto coarse = static_cast<std::uint16_t>(std::clamp<long>(lines, lo, hi));
    return xu.writeSensorRegister(port, kS5k3luSlave, kS5k3luRegCoarse, coarse);
}

// The module's board temperature sensor: an NXP PCT2075TP (LM75-compatible),
// on sensor port 0's I2C bus at 7-bit address 0x48 (A2..A0 low). Used at its
// power-on configuration -- normal mode, a conversion every 100 ms -- so
// nothing is written to it. MEASURED on a CND110: the temperature register
// tracked the module (26.7 .. 36.5 degC) and Tos/Thyst read the part's
// defaults, 80 and 75 degC. Nothing answers at 0x48 on port 1.
constexpr int           kTempSensorPort  = 0;
constexpr std::uint8_t  kTempSensorSlave = 0x90;   // 0x48 << 1
constexpr std::uint16_t kTempSensorRegTemp = 0x00;

// Degrees Celsius. The register is a two's-complement value with the whole
// degrees in its high byte, so /256 holds for the 9- and 11-bit LM75 parts
// alike. False also when no sensor answered (every bit set; see
// XuDevice::readI2c).
bool readModuleTemperature(const esp876::XuDevice& xu, double& celsius) {
    std::uint16_t raw = 0;
    if (!xu.readI2c(kTempSensorPort, kTempSensorSlave, kTempSensorRegTemp,
                    /*address16=*/false, /*data16=*/true, raw))
        return false;
    if (raw == 0xFFFF) return false;
    celsius = static_cast<std::int16_t>(raw) / 256.0;
    return true;
}
}  // namespace
#endif

bool CndUsbAdapter::readTemperature(double& celsius) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->open_flag) return false;
    return readModuleTemperature(xu_->xu, celsius);
#else
    (void)celsius;
    return false;
#endif
}

ThermalDepthConfig CndUsbAdapter::getThermalCompensationConfig() const {
#if defined(__linux__) || defined(_WIN32)
    if (xu_) {
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        return xu_->thermal_cfg;
    }
#endif
    return ThermalDepthConfig{};
}

void CndUsbAdapter::setThermalCompensationConfig(const ThermalDepthConfig& cfg) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_) return;
    double polled_c = 0.0;
    bool need_initial_temp = false;
    ThermalDepthConfig next = cfg;
    if (next.enabled && (!std::isfinite(next.t_knee_c) || !std::isfinite(next.t_upper_c) ||
                         next.t_upper_c <= next.t_knee_c)) {
        CNDCAM_LOG_WARN("CndUsbAdapter",
                        "thermal comp: setThermalCompensationConfig disabled because "
                        "t_upper <= t_knee");
        next.enabled = false;
    }
    {
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        const bool model_changed = !xu_->thermalModelParamsEqual(xu_->thermal_cfg, next);
        xu_->thermal_cfg = next;
        xu_->thermal_has_enabled_override = true;
        xu_->thermal_enabled_override = next.enabled;
        if (model_changed) {
            xu_->thermal_api_model_overridden = true;
            xu_->thermal_from_flash = false;
            xu_->thermal_source = next.enabled ? "api" : "none";
        } else if (!xu_->thermal_from_flash && xu_->thermal_source != "env") {
            xu_->thermal_source = next.enabled ? "api" : "none";
        }
        xu_->thermal_dirty = true;
        need_initial_temp = xu_->thermal_profile_spec.calibrated && next.enabled &&
                            !xu_->thermal_temp_valid && xu_->intr_base.fx > 0.0 &&
                            xu_->baseline_m > 0.0;
    }
    if (need_initial_temp && readModuleTemperature(xu_->xu, polled_c)) {
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        xu_->thermal_rt = esp876::ThermalRuntimeState{};
        xu_->thermal_temp_c = esp876::updateEmaTemperature(xu_->thermal_rt, polled_c, xu_->thermal_cfg);
        xu_->thermal_temp_valid = true;
        xu_->thermal_last_valid_time = now;
        xu_->thermal_has_valid_time = true;
        xu_->thermal_poll_failures = 0;
        xu_->thermal_poll_warned = false;
    } else {
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        xu_->thermal_rt = esp876::ThermalRuntimeState{};
    }
    std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
    xu_->rebuildThermalLutsLocked(xu_->thermal_temp_c);
    intr_ = xu_->intr;
#else
    (void)cfg;
#endif
}

ThermalDepthStatus CndUsbAdapter::getThermalCompensationStatus() const {
    ThermalDepthStatus st{};
#if defined(__linux__) || defined(_WIN32)
    if (!xu_) return st;
    std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
    st.hardware_profile = xu_->thermal_profile_spec.profile;
    st.profile_calibrated = xu_->thermal_profile_spec.calibrated;
    st.flash_calibrated = xu_->thermal_from_flash;
    st.supported = xu_->thermal_profile_spec.calibrated &&
                   (xu_->intr_base.fx > 0.0 && xu_->baseline_m > 0.0);
    st.temperature_valid = xu_->thermal_temp_valid;
    st.temperature_c = xu_->thermal_temp_c;
    st.lut_temperature_c = xu_->thermal_lut_temp_c;
    st.base_fx_px = xu_->intr_base.fx;
    st.effective_fx_px = xu_->intr.fx;
    st.baseline_m = xu_->baseline_m;
    st.lut_rebuilds = xu_->thermal_lut_rebuilds;
    st.temp_poll_failures = xu_->thermal_poll_failures;
    st.source = xu_->thermal_source;
    if (xu_->thermal_has_valid_time) {
        st.last_temp_age_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - xu_->thermal_last_valid_time).count();
    }
    st.active = st.supported && xu_->thermal_cfg.enabled &&
                (xu_->thermal_cfg.t_upper_c > xu_->thermal_cfg.t_knee_c) &&
                st.temperature_valid;
    if (st.active) {
        st.focal_scale = xu_->thermal_eff_fscale;
        st.disparity_shift_px =
            esp876::thermalResolutionScale(xu_->intr_base.fx, xu_->thermal_cfg) *
            xu_->thermal_eff_dd_1280;
    }
#endif
    return st;
}

bool CndUsbAdapter::calibrateThermalStaticOffset(double ground_truth_m,
                                                 double measured_m,
                                                 double* out_dd_static_px) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->open_flag) return false;
    {
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        if (!xu_->thermal_profile_spec.calibrated) return false;
    }
    xu_->sampleTemperatureNow();
    std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
    if (!xu_->thermal_profile_spec.calibrated || !xu_->thermal_temp_valid ||
        xu_->intr_base.fx <= 0.0 || xu_->baseline_m <= 0.0) {
        return false;
    }
    double new_dd = 0.0;
    if (!esp876::solveStaticDisparityOffsetPx(ground_truth_m, measured_m, xu_->intr_base.fx,
                                              xu_->baseline_m, xu_->thermal_temp_c,
                                              xu_->thermal_cfg, new_dd)) {
        return false;
    }
    xu_->thermal_cfg.dd_static_1280_px = new_dd;
    xu_->thermal_api_model_overridden = true;
    xu_->thermal_from_flash = false;
    xu_->thermal_source = xu_->thermal_cfg.enabled ? "api" : "none";
    xu_->thermal_dirty = true;
    xu_->rebuildThermalLutsLocked(xu_->thermal_temp_c);
    intr_ = xu_->intr;
    if (out_dd_static_px) *out_dd_static_px = new_dd;
    return true;
#else
    (void)ground_truth_m;
    (void)measured_m;
    (void)out_dd_static_px;
    return false;
#endif
}

bool CndUsbAdapter::recordThermalCalibrationPoint(double ground_truth_m,
                                                  double measured_m,
                                                  ThermalCalibrationPoint& out_pt) {
#if defined(__linux__) || defined(_WIN32)
    out_pt = ThermalCalibrationPoint{};
    if (!xu_ || !xu_->open_flag) return false;
    {
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        if (!xu_->thermal_profile_spec.calibrated) return false;
    }
    double raw_c = 0.0;
    if (!readModuleTemperature(xu_->xu, raw_c)) {
        return false;
    }
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
    if (!xu_->thermal_profile_spec.calibrated ||
        xu_->intr_base.fx <= 0.0 || xu_->baseline_m <= 0.0) {
        return false;
    }
    xu_->thermal_last_valid_time = now;
    xu_->thermal_has_valid_time = true;
    xu_->thermal_poll_failures = 0;
    xu_->thermal_poll_warned = false;
    xu_->thermal_temp_c = esp876::updateEmaTemperature(xu_->thermal_rt, raw_c, xu_->thermal_cfg);
    xu_->thermal_temp_valid = true;
    return esp876::captureThermalCalibrationPoint(
        ground_truth_m, measured_m, xu_->intr_base.fx, xu_->baseline_m,
        raw_c, xu_->thermal_cfg, out_pt);
#else
    (void)ground_truth_m;
    (void)measured_m;
    out_pt = ThermalCalibrationPoint{};
    return false;
#endif
}

bool CndUsbAdapter::applyThermalTwoPointCalibration(const ThermalCalibrationPoint& p1,
                                                    const ThermalCalibrationPoint& p2,
                                                    std::string* why) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->open_flag) {
        if (why) *why = "camera is not open";
        return false;
    }
    std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
    if (!xu_->thermal_profile_spec.calibrated) {
        if (why) *why = "thermal profile is not calibrated for this hardware";
        return false;
    }
    ThermalDepthConfig next = xu_->thermal_cfg;
    if (!esp876::solveThermalTwoPointCalibration(p1, p2, next, why)) return false;
    xu_->thermal_cfg = next;
    xu_->thermal_api_model_overridden = true;
    xu_->thermal_from_flash = false;
    xu_->thermal_source = "api";
    xu_->thermal_dirty = true;
    xu_->rebuildThermalLutsLocked(xu_->thermal_temp_c);
    intr_ = xu_->intr;
    return true;
#else
    (void)p1;
    (void)p2;
    if (why) *why = "not supported on this platform";
    return false;
#endif
}

bool CndUsbAdapter::calibrateThermalTwoPoint(double t1_c, double gt1_m, double meas1_m,
                                             double t2_c, double gt2_m, double meas2_m,
                                             std::string* why) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->open_flag) {
        if (why) *why = "camera is not open";
        return false;
    }
    std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
    if (!xu_->thermal_profile_spec.calibrated || xu_->intr_base.fx <= 0.0 || xu_->baseline_m <= 0.0) {
        if (why) *why = "camera calibration model or thermal profile unavailable";
        return false;
    }
    ThermalCalibrationPoint p1, p2;
    if (!esp876::captureThermalCalibrationPoint(gt1_m, meas1_m, xu_->intr_base.fx,
                                                xu_->baseline_m, t1_c, xu_->thermal_cfg, p1) ||
        !esp876::captureThermalCalibrationPoint(gt2_m, meas2_m, xu_->intr_base.fx,
                                                xu_->baseline_m, t2_c, xu_->thermal_cfg, p2)) {
        if (why) *why = "invalid measurement input";
        return false;
    }
    ThermalDepthConfig next = xu_->thermal_cfg;
    if (!esp876::solveThermalTwoPointCalibration(p1, p2, next, why)) return false;
    xu_->thermal_cfg = next;
    xu_->thermal_api_model_overridden = true;
    xu_->thermal_from_flash = false;
    xu_->thermal_source = "api";
    xu_->thermal_dirty = true;
    xu_->rebuildThermalLutsLocked(xu_->thermal_temp_c);
    intr_ = xu_->intr;
    return true;
#else
    (void)t1_c; (void)gt1_m; (void)meas1_m;
    (void)t2_c; (void)gt2_m; (void)meas2_m;
    if (why) *why = "not supported on this platform";
    return false;
#endif
}

#if defined(__linux__) || defined(_WIN32)
namespace {
bool updateFlashThermalSlot(const std::string& color_path,
                            int slot,
                            const ThermalDepthConfig* cfg_to_write,
                            const std::string& backup_dir,
                            std::string* why) {
    auto fail = [&](const std::string& msg) {
        if (why) *why = msg;
        return false;
    };
    if (slot < 0 || slot >= esp876::layout::kCalibSlots)
        return fail("invalid Factory calibration slot " + std::to_string(slot));
    if (!esp876::FlashReader::isAvailable())
        return fail("eSP876 flash layout module is unavailable");
    esp876::FlashReader fr;
    if (!fr.open(color_path))
        return fail("cannot open module flash control node");

    const esp876::layout::CalibFile log_file{
        esp876::layout::Region::kCalibration, esp876::layout::CalibGroup::kFactory, slot};
    std::vector<std::uint8_t> log;
    if (!fr.read(log_file, log))
        return fail("failed to read Factory slot " + std::to_string(slot) + " calibration log");

    std::vector<std::uint8_t> new_log = log;
    std::string reason;
    const bool ok = cfg_to_write
        ? esp876::patchLogWithThermalRecord(new_log, *cfg_to_write, &reason)
        : esp876::eraseThermalRecordFromLog(new_log, &reason);
    if (!ok) return fail(reason);

    const std::string log_name = "log_f" + std::to_string(slot) + ".bin";
    std::string created_backup_dir;
    if (backup_dir.empty()) {
        return fail("backup directory is required before flashing");
    }
    {
        std::error_code ec;
        namespace fs = std::filesystem;
        char stamp[32];
        const std::time_t now = std::time(nullptr);
        std::tm tm_now{};
#if defined(_WIN32)
        localtime_s(&tm_now, &now);
#else
        localtime_r(&now, &tm_now);
#endif
        std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm_now);
        const std::string serial = esp876::readUsbAttr(color_path, "serial");
        const std::string tag = serial.empty() ? "unknown" : serial;
        fs::path bdir = fs::path(backup_dir) / (std::string(stamp) + "_thermal_before_" + tag);
        for (int suffix = 1; fs::exists(bdir, ec); ++suffix) {
            bdir = fs::path(backup_dir) /
                   (std::string(stamp) + "_" + std::to_string(suffix) + "_thermal_before_" + tag);
        }
        fs::create_directories(bdir, ec);
        if (ec || !saveBlob((bdir / log_name).string(), log))
            return fail("failed to write backup " + (bdir / log_name).string() + "; nothing flashed");
        {
            std::ofstream meta(bdir / "thermal_backup.txt");
            if (meta.good()) {
                meta << "timestamp=" << stamp << "\n"
                     << "tool=libcndcam\n"
                     << "serial=" << tag << "\n"
                     << "slot=" << slot << "\n"
                     << "before=" << esp876::describeThermalLogTail(log) << "\n"
                     << "after=" << esp876::formatThermalConfigSummary(cfg_to_write) << "\n";
            }
        }
        created_backup_dir = bdir.string();
    }

    using W = esp876::FlashReader::WriteResult;
    const W res = fr.writeFile(log_file, log, new_log);
    if (res != W::kOk)
        return fail("flash write/verify failed (code " + std::to_string(static_cast<int>(res)) + ")");
    if (!backup_dir.empty()) {
        namespace fs = std::filesystem;
        char stamp[32];
        const std::time_t now = std::time(nullptr);
        std::tm tm_now{};
#if defined(_WIN32)
        localtime_s(&tm_now, &now);
#else
        localtime_r(&now, &tm_now);
#endif
        std::strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", &tm_now);
        const std::string serial = esp876::readUsbAttr(color_path, "serial");
        std::ofstream hist(fs::path(backup_dir) / "thermal_history.log", std::ios::app);
        if (hist.good()) {
            hist << stamp << " | tool=libcndcam | serial=" << (serial.empty() ? "unknown" : serial)
                 << " | slot=" << slot
                 << " | before={" << esp876::describeThermalLogTail(log) << "}"
                 << " | after={" << esp876::formatThermalConfigSummary(cfg_to_write) << "}"
                 << " | backup=" << created_backup_dir << "\n";
        }
    }
    forgetCalibrationSlots(color_path);
    return true;
}
} // namespace
#endif

bool CndUsbAdapter::saveThermalCompensationToFlash(const std::string& backup_dir,
                                                   std::string* why) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->open_flag) {
        if (why) *why = "camera is not open";
        return false;
    }
    std::string color_path;
    ThermalDepthConfig cfg_copy;
    int target_slot = 0;
    {
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        if (!xu_->thermal_profile_spec.calibrated) {
            if (why) *why = "thermal profile is not calibrated for this hardware";
            return false;
        }
        color_path = xu_->color_path;
        cfg_copy = xu_->thermal_cfg;
        target_slot = (xu_->calib_slot >= 0 && xu_->calib_slot < esp876::layout::kCalibSlots)
                          ? xu_->calib_slot
                          : 0;
    }
    if (!updateFlashThermalSlot(color_path, target_slot, &cfg_copy, backup_dir, why)) return false;
    std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
    for (auto& c : xu_->thermal_flash_cache) c = {};
    xu_->thermal_api_model_overridden = false;
    xu_->thermal_from_flash = true;
    xu_->thermal_source = xu_->thermal_cfg.enabled ? "flash" : "none";
    return true;
#else
    (void)backup_dir;
    if (why) *why = "not supported on this platform";
    return false;
#endif
}

bool CndUsbAdapter::eraseThermalCompensationFromFlash(const std::string& backup_dir,
                                                    std::string* why) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->open_flag) {
        if (why) *why = "camera is not open";
        return false;
    }
    std::string color_path;
    ThermalDepthConfig defaults;
    int target_slot = 0;
    {
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        color_path = xu_->color_path;
        defaults = xu_->thermal_profile_spec.defaults;
        target_slot = (xu_->calib_slot >= 0 && xu_->calib_slot < esp876::layout::kCalibSlots)
                          ? xu_->calib_slot
                          : 0;
    }
    if (!updateFlashThermalSlot(color_path, target_slot, nullptr, backup_dir, why)) return false;
    {
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        for (auto& c : xu_->thermal_flash_cache) c = {};
        xu_->thermal_api_model_overridden = false;
        xu_->thermal_has_enabled_override = false;
        xu_->thermal_from_flash = false;
        xu_->thermal_source = "none";
        xu_->thermal_cfg = defaults;
        xu_->thermal_dirty = true;
    }
    xu_->initThermalCompensation(/*load_env=*/true);
    {
        std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
        intr_ = xu_->intr;
    }
    return true;
#else
    (void)backup_dir;
    if (why) *why = "not supported on this platform";
    return false;
#endif
}

int CndUsbAdapter::sensorCount() {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->streaming) return 0;
    if (xu_->sensor_count <= 0) xu_->sensor_count = countS5k3luSensors(xu_->xu);
    return xu_->sensor_count;
#else
    return 0;
#endif
}

#if defined(__linux__) || defined(_WIN32)
int CndUsbAdapter::sensorFps() {
    int fps = xu_->depth_node.fps();
    if (fps <= 0) {
        const CaptureModeInfo* mode = xu_->findMode(xu_->active_mode);
        fps = mode ? mode->fps : 0;
    }
    return fps;
}
#endif

bool CndUsbAdapter::readSensorExposure(int index, SensorExposure& out) {
#if defined(__linux__) || defined(_WIN32)
    if (index < 0 || index >= sensorCount()) return false;
    return readS5k3luExposure(xu_->xu, index, sensorFps(), out);
#else
    (void)index; (void)out;
    return false;
#endif
}

// The gain calls go by the count the reads established rather than asking
// the sensors again: they come from another thread than the grab, and the
// count is the grab thread's to update.
bool CndUsbAdapter::getSensorGainRange(int index, double& min, double& max) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || index < 0 || index >= xu_->sensor_count) return false;
    return readS5k3luGainRange(xu_->xu, index, min, max);
#else
    (void)index; (void)min; (void)max;
    return false;
#endif
}

bool CndUsbAdapter::setSensorGain(int index, double gain) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || index < 0 || index >= xu_->sensor_count) return false;
    return writeS5k3luGain(xu_->xu, index, gain);
#else
    (void)index; (void)gain;
    return false;
#endif
}

// The parts set apart are refused while the module's AE runs: it rewrites
// both within about 100 ms, so a write would report success and change
// nothing. CnsGmslAdapter refuses them the same way while its loop runs. An
// AE state that cannot be read counts as running.
#if defined(__linux__) || defined(_WIN32)
bool CndUsbAdapter::moduleAeOff() {
    bool on = true;
    return getAutoExposure(on) && !on;
}

namespace {
#if defined(__linux__)
bool moduleAeOff(const CaptureNode& node) {
    int mode = 0;
    return node.ctrlGet(V4L2_CID_EXPOSURE_AUTO, mode) && mode == V4L2_EXPOSURE_MANUAL;
}
#else
// Windows keeps the UVC controls apart from the capture pin.
bool moduleAeOff(const win::UvcControls& controls) {
    long value = 0;
    bool automatic = true;
    return controls.get(win::UvcControls::Control::kExposure, value, automatic) && !automatic;
}
#endif
}  // namespace
#endif

bool CndUsbAdapter::getAnalogGainRange(int index, double& min, double& max) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || index < 0 || index >= xu_->sensor_count) return false;
    return readS5k3luAnalogRange(xu_->xu, index, min, max);
#else
    (void)index; (void)min; (void)max;
    return false;
#endif
}

bool CndUsbAdapter::setAnalogGain(int index, double gain) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || index < 0 || index >= xu_->sensor_count || !moduleAeOff()) return false;
    return writeS5k3luAnalogGain(xu_->xu, index, gain);
#else
    (void)index; (void)gain;
    return false;
#endif
}

bool CndUsbAdapter::getDigitalGainRange(int index, double& min, double& max) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || index < 0 || index >= xu_->sensor_count) return false;
    min = 1.0;
    max = kS5k3luDigitalMax;
    return true;
#else
    (void)index; (void)min; (void)max;
    return false;
#endif
}

bool CndUsbAdapter::setDigitalGain(int index, double gain) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || index < 0 || index >= xu_->sensor_count || !moduleAeOff()) return false;
    return writeS5k3luDigitalGain(xu_->xu, index, gain);
#else
    (void)index; (void)gain;
    return false;
#endif
}

bool CndUsbAdapter::getSensorExposureRange(int index, double& min_ms, double& max_ms) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || index < 0 || index >= xu_->sensor_count) return false;
    return readS5k3luExposureRange(xu_->xu, index, sensorFps(), min_ms, max_ms);
#else
    (void)index; (void)min_ms; (void)max_ms;
    return false;
#endif
}

bool CndUsbAdapter::setSensorExposure(int index, double ms) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || index < 0 || index >= xu_->sensor_count || !moduleAeOff()) return false;
    return writeS5k3luExposure(xu_->xu, index, sensorFps(), ms);
#else
    (void)index; (void)ms;
    return false;
#endif
}

// The colour pin, because that is what reaches the screen; the depth pin
// carries Z, not an image format. The chip sends YUYV, or MJPG where the link
// cannot carry raw colour -- the sensors' own Bayer never leaves it.
bool CndUsbAdapter::streamInfo(StereoStreamInfo& info) const {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->color_node.isOpen()) return false;
    info.width = xu_->color_node.width();
    info.height = xu_->color_node.height();
    info.pixel_format = xu_->color_node.isMjpeg() ? "MJPG" : "YUYV";
    return true;
#else
    (void)info;
    return false;
#endif
}

// --- IExposureControl / IDepthDeviceControl over V4L2, XU transport ---
//
// Only these two capabilities are offered on the XU transport, and only the
// controls the device answers work. Gain has no V4L2 control on this module, so
// its getters report unsupported rather than returning a fabricated value that
// a caller would then try to set.
#if defined(__linux__)
namespace {
constexpr std::uint32_t kV4l2ExposureAuto = V4L2_CID_EXPOSURE_AUTO;
constexpr std::uint32_t kV4l2ExposureAbs  = V4L2_CID_EXPOSURE_ABSOLUTE;
constexpr std::uint32_t kV4l2PowerLine    = V4L2_CID_POWER_LINE_FREQUENCY;
constexpr std::uint32_t kV4l2AutoWb       = V4L2_CID_AUTO_WHITE_BALANCE;
constexpr std::uint32_t kV4l2WbTemp       = V4L2_CID_WHITE_BALANCE_TEMPERATURE;
constexpr std::uint32_t kV4l2DynFramerate = V4L2_CID_EXPOSURE_AUTO_PRIORITY;
}  // namespace
#endif

namespace {
// UVC states exposure_time_absolute in units of 100 us, so a frame interval of
// 1/fps seconds is 10000/fps of them. IExposureControl speaks this unit on
// every transport.
constexpr int kExposureUnitsPerSecond = 10000;


#if defined(_WIN32)
// DirectShow states the same control as log2 seconds, so only powers of two
// exist on that side: a value set through IExposureControl lands on the
// nearest one, and reads back as that.
int exposureUnitsFromLog2(long log2_seconds) {
    const double units =
        std::ldexp(1.0, static_cast<int>(log2_seconds)) * kExposureUnitsPerSecond;
    return std::max(1, static_cast<int>(std::lround(units)));
}

long exposureLog2FromUnits(int units) {
    return std::lround(std::log2(std::max(1, units) / double(kExposureUnitsPerSecond)));
}

#endif
}  // namespace

bool CndUsbAdapter::getAutoExposure(bool& enabled) {
#if defined(__linux__)
    if (xu_) {
        int v = 0;
        if (!xu_->ctrlGet(kV4l2ExposureAuto, v)) return false;
        // V4L2_EXPOSURE_MANUAL is 1; everything else is some flavour of auto.
        enabled = (v != V4L2_EXPOSURE_MANUAL);
        return true;
    }
#elif defined(_WIN32)
    if (xu_) {
        win::UvcRange r;
        long v = 0;
        return xu_->controls.range(win::UvcControls::Control::kExposure, r) && r.can_auto &&
               xu_->controls.get(win::UvcControls::Control::kExposure, v, enabled);
    }
#endif
    (void)enabled;
    return false;
}

bool CndUsbAdapter::getExposure(int& value) {
#if defined(__linux__)
    if (xu_) {
        return xu_->ctrlGet(kV4l2ExposureAbs, value);
    }
#elif defined(_WIN32)
    if (xu_) {
        long v = 0;
        bool automatic = false;
        if (!xu_->controls.get(win::UvcControls::Control::kExposure, v, automatic)) return false;
        value = exposureUnitsFromLog2(v);
        return true;
    }
#endif
    (void)value;
    return false;
}

bool CndUsbAdapter::getExposureRange(ControlRange& range) {
#if defined(__linux__)
    if (xu_) {
        if (!xu_->ctrlRange(kV4l2ExposureAbs, range)) return false;
        // The driver does not constrain this control: it reports a maximum of
        // INT_MAX, which is not a limit but an absence of one. The real ceiling
        // while the stream runs is the frame interval -- a sensor cannot
        // integrate for longer than the period it delivers frames at -- so cap
        // the reported maximum there and leave a smaller driver maximum alone.
        //
        // Unless the device may drop its rate to honour a longer exposure, which
        // is what exposure_dynamic_framerate decides. Its default is 0 and
        // nothing here turns it on, but it is readable and writable, so the cap
        // follows it rather than assuming.
        //
        // Without this the viewer gets a float range whose maximum does not fit
        // in an int, and the slider it builds is unusable. Reporting a bound the
        // device cannot honour is not a smaller problem than reporting none.
        int dynamic = 0;
        const bool rate_may_drop = xu_->ctrlGet(kV4l2DynFramerate, dynamic) && dynamic != 0;
        if (!rate_may_drop && fps_ > 0) {
            const float cap = static_cast<float>(kExposureUnitsPerSecond) /
                              static_cast<float>(fps_);
            if (range.max > cap) range.max = cap;
            if (range.max < range.min) range.max = range.min;
        }
        return true;
    }
#elif defined(_WIN32)
    if (xu_) {
        win::UvcRange r;
        if (!xu_->controls.range(win::UvcControls::Control::kExposure, r)) return false;
        range.min = static_cast<float>(exposureUnitsFromLog2(r.min));
        range.max = static_cast<float>(exposureUnitsFromLog2(r.max));
        range.step = 1.0f;
        if (fps_ > 0) range.max = std::max(range.min, std::min(range.max,
            static_cast<float>(kExposureUnitsPerSecond) / fps_));
        range.def = std::clamp(static_cast<float>(exposureUnitsFromLog2(r.def)), range.min, range.max);
        return true;
    }
#endif
    (void)range;
    return false;
}

void CndUsbAdapter::setAutoExposure(bool enabled) {
#if defined(__linux__)
    if (xu_) {
        xu_->ctrlSet(kV4l2ExposureAuto,
                     enabled ? V4L2_EXPOSURE_APERTURE_PRIORITY : V4L2_EXPOSURE_MANUAL);
        return;
    }
#elif defined(_WIN32)
    if (xu_) {
        long v = 0;
        bool automatic = false;
        if (xu_->controls.get(win::UvcControls::Control::kExposure, v, automatic))
            xu_->controls.set(win::UvcControls::Control::kExposure, v, enabled);
        return;
    }
#endif
    (void)enabled;
}

void CndUsbAdapter::setExposure(int value) {
#if defined(__linux__)
    if (xu_) {
        // exposure_absolute reads back "inactive" while auto exposure is on,
        // so switch to manual first or the write is accepted and ignored.
        int mode = 0;
        if (xu_->ctrlGet(kV4l2ExposureAuto, mode) && mode != V4L2_EXPOSURE_MANUAL)
            xu_->ctrlSet(kV4l2ExposureAuto, V4L2_EXPOSURE_MANUAL);
        xu_->ctrlSet(kV4l2ExposureAbs, value);
        return;
    }
#elif defined(_WIN32)
    if (xu_) {
        win::UvcRange r;
        if (xu_->controls.range(win::UvcControls::Control::kExposure, r))
            xu_->controls.set(win::UvcControls::Control::kExposure,
                              std::clamp(exposureLog2FromUnits(value), r.min, r.max), false);
        return;
    }
#endif
    (void)value;
}

bool CndUsbAdapter::exposureTracksAuto() {
#if defined(__linux__)
    // Not on the XU transport. exposure_time_absolute is UVC's manual setting
    // and this firmware never writes its loop's result there: measured on a
    // CND100, 28 across 36 samples over 25 seconds with auto exposure on and
    // the picture visibly adapting. The 28 was the last value a slider wrote.
    if (xu_) return false;
#endif
#ifdef _WIN32
    // Nor on Windows: on a CND100 exposure read -12, the last manual value,
    // while the loop had brought the picture back up from that setting.
    return false;
#else
    return true;
#endif
}

bool CndUsbAdapter::whiteBalanceTracksAuto() {
#if defined(__linux__)
    // INFERRED, not measured. The module this was written against (a CND100)
    // answers no white-balance control at all, so there was nothing to sample;
    // a CND110 reportedly offers 2800-6500 K and is where this has to be
    // checked. The inference is from the same firmware's exposure behaviour,
    // which WAS measured: it leaves exposure_time_absolute at the last value
    // written while its loop runs, and white_balance_temperature is the same
    // kind of control -- UVC's manual setting, reported inactive under the
    // automatic one. Being wrong this way hides a readout that works; being
    // wrong the other way shows a stale number as the live one, which is the
    // defect this flag exists to prevent.
    if (xu_) return false;
#endif
#ifdef _WIN32
    // INFERRED the same way, for the same firmware.
    return false;
#else
    return true;
#endif
}

bool CndUsbAdapter::getAutoWhiteBalance(bool& enabled) {
#if defined(__linux__)
    if (xu_) {
        int v = 0;
        if (!xu_->ctrlGet(kV4l2AutoWb, v)) return false;
        enabled = v != 0;
        return true;
    }
#elif defined(_WIN32)
    if (xu_) {
        win::UvcRange r;
        long v = 0;
        return xu_->controls.range(win::UvcControls::Control::kWhiteBalance, r) && r.can_auto &&
               xu_->controls.get(win::UvcControls::Control::kWhiteBalance, v, enabled);
    }
#endif
    (void)enabled;
    return false;
}

bool CndUsbAdapter::getWhiteBalance(int& value) {
#if defined(__linux__)
    if (xu_) {
        return xu_->ctrlGet(kV4l2WbTemp, value);
    }
#elif defined(_WIN32)
    if (xu_) {
        long v = 0;
        bool automatic = false;
        if (!xu_->controls.get(win::UvcControls::Control::kWhiteBalance, v, automatic)) return false;
        value = static_cast<int>(v);
        return true;
    }
#endif
    (void)value;
    return false;
}

bool CndUsbAdapter::getWhiteBalanceRange(ControlRange& range) {
#if defined(__linux__)
    if (xu_) {
        return xu_->ctrlRange(kV4l2WbTemp, range);
    }
#elif defined(_WIN32)
    if (xu_) {
        win::UvcRange r;
        if (!xu_->controls.range(win::UvcControls::Control::kWhiteBalance, r)) return false;
        range.min = static_cast<float>(r.min);
        range.max = static_cast<float>(r.max);
        range.step = static_cast<float>(r.step);
        range.def = static_cast<float>(r.def);
        return true;
    }
#endif
    (void)range;
    return false;
}

void CndUsbAdapter::setAutoWhiteBalance(bool enabled) {
#if defined(__linux__)
    if (xu_) {
        xu_->ctrlSet(kV4l2AutoWb, enabled ? 1 : 0);
        return;
    }
#elif defined(_WIN32)
    if (xu_) {
        long v = 0;
        bool automatic = false;
        if (xu_->controls.get(win::UvcControls::Control::kWhiteBalance, v, automatic))
            xu_->controls.set(win::UvcControls::Control::kWhiteBalance, v, enabled);
        return;
    }
#endif
    (void)enabled;
}

void CndUsbAdapter::setWhiteBalance(int value) {
#if defined(__linux__)
    if (xu_) {
        // white_balance_temperature reads back "inactive" while automatic white
        // balance is on, exactly as exposure_absolute does under auto exposure,
        // so the write is accepted and ignored unless auto is turned off first.
        int automatic = 0;
        if (xu_->ctrlGet(kV4l2AutoWb, automatic) && automatic != 0)
            xu_->ctrlSet(kV4l2AutoWb, 0);
        xu_->ctrlSet(kV4l2WbTemp, value);
        return;
    }
#elif defined(_WIN32)
    if (xu_) {
        win::UvcRange r;
        if (xu_->controls.range(win::UvcControls::Control::kWhiteBalance, r))
            xu_->controls.set(win::UvcControls::Control::kWhiteBalance,
                              std::clamp(static_cast<long>(value), r.min, r.max), false);
        return;
    }
#endif
    (void)value;
}

bool CndUsbAdapter::getPowerLineFrequency(int& value) {
#if defined(__linux__)
    if (xu_) {
        return xu_->ctrlGet(kV4l2PowerLine, value);
    }
#elif defined(_WIN32)
    if (xu_) {
        long v = 0;
        bool automatic = false;
        if (!xu_->controls.get(win::UvcControls::Control::kPowerLine, v, automatic)) return false;
        value = static_cast<int>(v);
        return true;
    }
#endif
    (void)value;
    return false;
}

void CndUsbAdapter::setPowerLineFrequency(int value) {
#if defined(__linux__)
    if (xu_) {
        xu_->ctrlSet(kV4l2PowerLine, value);
        return;
    }
#elif defined(_WIN32)
    if (xu_) {
        win::UvcRange r;
        if (xu_->controls.range(win::UvcControls::Control::kPowerLine, r) &&
            value >= r.min && value <= r.max)
            xu_->controls.set(win::UvcControls::Control::kPowerLine, value, false);
        return;
    }
#endif
    (void)value;
}

void* CndUsbAdapter::queryCapability(std::string_view id) {
#if defined(__linux__) || defined(_WIN32)
    // The XU transport answers only for what the device actually implements.
    // Advertising the union of both transports would put dead sliders in the
    // viewer.
    if (xu_) {
        if (id == ICaptureModeControl::kId) return static_cast<ICaptureModeControl*>(this);
        if (id == IDepthModeControl::kId) return static_cast<IDepthModeControl*>(this);
        if (id == IExposureControl::kId) return static_cast<IExposureControl*>(this);
        if (id == IDepthDeviceControl::kId) return static_cast<IDepthDeviceControl*>(this);
        // White balance is offered without assuming this module has it:
        // getters query V4L2 on Linux or IAMVideoProcAmp on Windows, and
        // makeHardwareControls() calls them before it
        // wires a row. A CND answers both controls -- automatic, and a
        // temperature over 2800-6500 K -- and a G100+ refuses them, so the same
        // declaration produces two sliders on one module and none on the other.
        // Withholding it here was what kept a CND's white balance unreachable
        // while it sat in V4L2 the whole time.
        if (id == IWhiteBalanceControl::kId) return static_cast<IWhiteBalanceControl*>(this);
        if (id == IHardwarePostProcessControl::kId)
            return static_cast<IHardwarePostProcessControl*>(this);
        if (id == ISparseModeControl::kId && esp876::XuDevice::sparseModeAvailable())
            return static_cast<ISparseModeControl*>(this);
        if (id == ISensorExposureControl::kId) return static_cast<ISensorExposureControl*>(this);
        if (id == IStereoStreamInfo::kId) return static_cast<IStereoStreamInfo*>(this);
        if (id == IDeviceInfo::kId) return static_cast<IDeviceInfo*>(this);
        if (id == IDeviceTemperature::kId) return static_cast<IDeviceTemperature*>(this);
        if (id == IThermalDepthCompensation::kId && xu_->thermal_profile_spec.calibrated)
            return static_cast<IThermalDepthCompensation*>(this);
        if (id == IChipRectification::kId) return static_cast<IChipRectification*>(this);
        if (id == IChipCorrectionStore::kId) return static_cast<IChipCorrectionStore*>(this);
        return nullptr;
    }
#endif
    if (id == IDeviceInfo::kId) return static_cast<IDeviceInfo*>(this);
    if (id == IExposureControl::kId) return static_cast<IExposureControl*>(this);
    if (id == IWhiteBalanceControl::kId) return static_cast<IWhiteBalanceControl*>(this);
    if (id == IDepthDeviceControl::kId) return static_cast<IDepthDeviceControl*>(this);
    return nullptr;
}


bool CndUsbAdapter::getHardwarePostProcess(bool& enabled) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_) return false;
    std::uint8_t v = 0;
    if (!xu_->xu.readRegister(esp876::layout::Register::kHwPostProcess, v)) return false;
    enabled = esp876::layout::postProcessEnabled(v);
    return true;
#else
    (void)enabled;
    return false;
#endif
}

// Held as a request and applied straight away when depth is flowing; a stream
// that has not delivered its first frame yet gets it after the vendor block,
// which would otherwise overwrite it. Starting a stream resets the register,
// so the request is re-applied on every start until changed.
void CndUsbAdapter::setHardwarePostProcess(bool enabled) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_) return;
    xu_->post_process_request = enabled ? 1 : 0;
    if (xu_->streaming && !xu_->vendor_settings_pending) xu_->applyPostProcessRequest();
#else
    (void)enabled;
#endif
}

// --- ISparseModeControl ---

bool CndUsbAdapter::listSparseParams(std::vector<SparseParamInfo>& out) {
    out.clear();
    for (int i = 0; i < kSparseParamCount; ++i) {
        SparseParamInfo info;
        info.id = static_cast<SparseParam>(i);
        info.name = kSparseParamDefs[i].name;
        info.max = sparseParamMax(i);
        info.def = kSparseParamDefs[i].def;
        out.push_back(info);
    }
    return true;
}

bool CndUsbAdapter::getSparseMode(bool& enabled) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_) return false;
    std::lock_guard<std::mutex> lock(xu_->settings_mutex);
    enabled = xu_->sparse_requested;
    return true;
#else
    (void)enabled;
    return false;
#endif
}

// Held as a request and applied straight away when depth is flowing; a stream
// that has not delivered its first frame yet gets it after the vendor block.
bool CndUsbAdapter::setSparseMode(bool enabled) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !esp876::XuDevice::sparseModeAvailable()) return false;
    std::lock_guard<std::mutex> lock(xu_->settings_mutex);
    const bool live = xu_->streaming && !xu_->vendor_settings_pending;
    if (live) {
        if (enabled && !xu_->sparse_active && !xu_->applySparse()) return false;
        if (!enabled && !xu_->removeSparse()) return false;
    }
    xu_->sparse_requested = enabled;
    return true;
#else
    (void)enabled;
    return false;
#endif
}

bool CndUsbAdapter::getSparseParam(SparseParam id, int& value) {
#if defined(__linux__) || defined(_WIN32)
    int i = 0;
    if (!xu_ || !sparseIndex(id, i)) return false;
    std::lock_guard<std::mutex> lock(xu_->settings_mutex);
    value = xu_->sparse_params[i];
    return true;
#else
    (void)id;
    (void)value;
    return false;
#endif
}

bool CndUsbAdapter::setSparseParam(SparseParam id, int value) {
#if defined(__linux__) || defined(_WIN32)
    int i = 0;
    if (!xu_ || !sparseIndex(id, i) || value < 0 || value > sparseParamMax(i)) return false;
    std::lock_guard<std::mutex> lock(xu_->settings_mutex);
    if (xu_->sparse_active && !xu_->xu.writeSparseParam(i, value)) {
        CNDCAM_LOG_WARN("CndUsbAdapter", "sparse " << kSparseParamDefs[i].name << "=" << value
                        << " did not hold: " << detail::errorMessage(xu_->xu.lastError()));
        return false;
    }
    xu_->sparse_params[i] = value;
    return true;
#else
    (void)id;
    (void)value;
    return false;
#endif
}

// Factory Reset: the same route applyVendorDepthSettings() takes once depth
// is flowing (the depth-quality block, which leaves post-process off, then
// post-process back on), so the chip lands on the product's shipped
// defaults rather than just these seven fields on top of whatever the rest
// of the chip was left in. Only reachable live -- there is no block to run
// against a chip that is not streaming -- so off-stream this only updates
// the cached defaults, the same as setSparseParam does for an inactive mode.
//
// Sparse mode is turned off first. The block does not cover every register
// the mode sets, so running it on top of the mode and reading the result as
// the new dense state would keep part of the mode in what "off" restores.
// Order: restore dense_state, run the block, post-process, read the dense
// state again, then sparse mode back on if it is requested.
bool CndUsbAdapter::resetSparseDefaults(std::vector<int>& values) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !esp876::XuDevice::sparseModeAvailable()) return false;
    std::lock_guard<std::mutex> lock(xu_->settings_mutex);
    const bool live = xu_->streaming && !xu_->vendor_settings_pending;
    if (live) {
        // When the mode cannot be turned off the earlier dense state is kept
        // rather than read again over a chip still partly in the mode.
        const bool dense = xu_->removeSparse();
        if (!dense)
            CNDCAM_LOG_WARN("CndUsbAdapter", "factory reset: sparse mode did not turn off first; "
                            "keeping the earlier dense state");
        int applied = 0, total = 0;
        const bool ok = xu_->xu.applyDepthQuality(xu_->product_id, applied, total);
        if (total > 0 && !ok) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "factory reset: depth-quality settings stopped at step "
                            << applied + 1 << " of " << total << ": "
                            << detail::errorMessage(xu_->xu.lastError()));
        }
        if (!xu_->applyPostProcessRequest())
            CNDCAM_LOG_WARN("CndUsbAdapter", "factory reset: post-process re-enable failed");
        // The block rewrote some of the registers dense_state holds.
        if (dense) xu_->dense_state_valid = false;
    }
    for (int i = 0; i < kSparseParamCount; ++i) xu_->sparse_params[i] = kSparseParamDefs[i].def;
    if (live && xu_->sparse_requested && !xu_->applySparse()) {
        CNDCAM_LOG_WARN("CndUsbAdapter", "factory reset: sparse mode did not come back on");
        return false;
    }
    values.assign(xu_->sparse_params.begin(), xu_->sparse_params.end());
    return true;
#else
    (void)values;
    return false;
#endif
}

bool CndUsbAdapter::getFirmwareVersion(char* buf, std::size_t size) {
    if (!buf || firmware_version_.empty() || size <= firmware_version_.size()) return false;
    std::memcpy(buf, firmware_version_.c_str(), firmware_version_.size() + 1);
    return true;
}

bool CndUsbAdapter::getSerialNumber(char* buf, std::size_t size) {
    if (!buf || serial_number_.empty() || size <= serial_number_.size()) return false;
    std::memcpy(buf, serial_number_.c_str(), serial_number_.size() + 1);
    return true;
}

bool CndUsbAdapter::listCaptureModes(std::vector<CaptureModeInfo>& out) {
#if defined(__linux__) || defined(_WIN32)
    if (xu_) {
        if (xu_->modes.empty()) return false;
        out.clear();
        for (const auto& m : xu_->modes)
            if (!xu_->isRetired(m.id)) out.push_back(m);
        return !out.empty();
    }
#endif
    (void)out;
    return false;
}

bool CndUsbAdapter::getCaptureMode(int& id) {
#if defined(__linux__) || defined(_WIN32)
    if (xu_) {
        if (!xu_->open_flag || xu_->active_mode < 0) return false;
        id = xu_->active_mode;
        return true;
    }
#endif
    (void)id;
    return false;
}

bool CndUsbAdapter::chipRectifyParams(StereoRectifyParams& out) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->open_flag || !xu_->chip.valid) return false;
    out = xu_->chip.params;
    return true;
#else
    (void)out;
    return false;
#endif
}

bool CndUsbAdapter::writeChipCorrectionToModule(const CalibrationCorrection& c, const std::string& backup_dir,
                                                 std::string* why_out) {
    std::string why;
    const auto fail = [&](const std::string& w) {
        CNDCAM_LOG_WARN("CndUsbAdapter", "recalibration not written to the module: " << w);
        if (why_out) *why_out = w;
        return false;
    };
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->open_flag || !xu_->chip.valid) return fail("the running mode has no chip rectification");
    if (!withinDriftLimits(c.value)) return fail("larger than drift (3 deg, 5 %)");
    const CaptureModeInfo* mode = xu_->findMode(xu_->active_mode);
    if (!mode) return fail("no running mode");
    ChipRectState& chip = xu_->chip;
    if (backup_dir.empty()) return fail("no directory named for the backup");
    const std::string& backup = backup_dir;

    double R2[9];
    correctedRightRotation(chip.params.R2, c.value, R2);
    if (!foldIntoSlot(xu_->color_path, chip, c.value, backup, why)) return fail(why);
    std::cout << "[CndUsbAdapter] recalibration folded into R2 in the module flash, slot " << chip.slot
              << " (pitch " << c.value.pitch_rad << " rad, roll " << c.value.roll_rad << " rad, vscale "
              << c.value.vscale << "); the slot as it was is in " << backup << std::endl;

    // This stream: the registers as the new table sets them, then the slot as
    // the module holds it now.
    const bool live = xu_->streaming && setChipRightRotation(R2);
    forgetCalibrationSlots(xu_->color_path);
    ChipRectState reloaded;
    loadChipRectification(xu_->color_path, *mode, reloaded);
    if (!reloaded.valid) {
        CNDCAM_LOG_WARN("CndUsbAdapter", "the slot written does not load back as chip rectification;"
                                         " reopen the camera");
    } else if (live) {
        reloaded.live_checked = true;
        reloaded.live_right = reloaded.table_right;
    }
    xu_->chip = std::move(reloaded);
    return true;
#else
    (void)c;
    (void)backup_dir;
    return fail("not supported on this platform");
#endif
}

bool CndUsbAdapter::setChipRightRotation(const double R2[9]) {
#if defined(__linux__) || defined(_WIN32)
    if (!xu_ || !xu_->open_flag || !xu_->streaming || !xu_->chip.valid) return false;
    ChipRectState& c = xu_->chip;
    const int n = static_cast<int>(c.table_right.size());
    const auto readLive = [&](std::vector<std::uint8_t>& got) {
        got.assign(static_cast<std::size_t>(n), 0);
        for (int k = 0; k < n; ++k)
            if (!xu_->xu.readRawRegister(static_cast<std::uint16_t>(c.h.right + k), true,
                                         got[static_cast<std::size_t>(k)]))
                return false;
        return true;
    };
    const auto writeLive = [&](const std::vector<std::uint8_t>& v) {
        for (int k = 0; k < n; ++k)
            if (!xu_->xu.writeRawRegister(static_cast<std::uint16_t>(c.h.right + k), true,
                                          v[static_cast<std::size_t>(k)]))
                return false;
        return true;
    };

    // Once per stream: the chip must be running the table this was derived
    // from, or the arithmetic below describes something else.
    if (!c.live_checked) {
        std::vector<std::uint8_t> live;
        if (!readLive(live)) return false;
        if (live != c.table_right) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "the chip's right-eye rectification is not slot "
                      << c.slot << "'s Rectify table; not adjusting it");
            return false;
        }
        c.live_checked = true;
        c.live_right = c.table_right;
    }

    double iM[9];
    if (!chipHomography(c.params.P2, R2, iM)) return false;
    ChipRegisterValue predicted[9], value[9];
    predictHomography(c.h, iM, c.ratio, predicted);
    for (int i = 0; i < 9; ++i) value[i] = c.table_value[i] + (predicted[i] - c.table_predicted[i]);
    std::vector<std::uint8_t> bytes = c.table_right;
    encodeHomography(c.h, value, bytes.data());

    std::vector<std::uint8_t> back;
    if (writeLive(bytes) && readLive(back) && back == bytes) {
        c.live_right = std::move(bytes);
        return true;
    }
    // Put back what was there, so the caller's idea of the chip still holds;
    // failing that, the slot's own table, which at least is a known state.
    if (writeLive(c.live_right) && readLive(back) && back == c.live_right) {
        CNDCAM_LOG_WARN("CndUsbAdapter", "right-eye rectification did not read back as written;"
                     " the previous one is back");
    } else {
        writeLive(c.table_right);
        c.live_right = c.table_right;
        CNDCAM_LOG_WARN("CndUsbAdapter", "right-eye rectification did not read back as written,"
                     " nor did the previous one; slot "
                  << c.slot << "'s own is back");
    }
    return false;
#else
    (void)R2;
    return false;
#endif
}

bool CndUsbAdapter::setCaptureMode(int id) {
#if defined(__linux__) || defined(_WIN32)
    if (xu_) {
        if (!xu_->open_flag) return false;
        if (id == xu_->active_mode) return true;
        const CaptureModeInfo* m = xu_->findMode(id);
        if (!m) return false;
        if (xu_->isRetired(id)) {
            CNDCAM_LOG_WARN("CndUsbAdapter", "mode " << id
                      << " already failed to stream this session; not retrying");
            return false;
        }
        // The camera model belongs to the mode, not the module: each output size
        // has its own calibration slot, with its own focal length and its own
        // disparity table. Worked out before anything is torn down, so a failed
        // switch leaves the old model in place along with the old mode.
        Intrinsics model;
        model.width = m->depth_width;
        model.height = m->depth_height;
        model.depth_scale = 0.001;
        model.distortion_model = DistortionModel::None;
        std::vector<std::uint8_t> zd;
        double baseline_m = 0.0;
        int next_slot = -1;
        if (m->has_depth)
            cameraModelForMode(xu_->color_path, m->depth_width, m->depth_height, model, zd, baseline_m,
                               &next_slot);
        // Read the chosen slot before restarting the stream.
        ChipRectState chip;
        loadChipRectification(xu_->color_path, *m, chip);
        if (next_slot < 0 && chip.slot >= 0) next_slot = chip.slot;

        // A disparity mode without a table would publish disparity codes in a field
        // documented as millimetres, which is worse than refusing: nothing
        // downstream could tell the difference.
        if (m->needs_lookup_table && zd.empty()) {
            CNDCAM_LOG_INFO("CndUsbAdapter", "mode " << id << " (" << m->description
                      << ") needs the unit's disparity table and none is loaded; set "
                         "CNDCAM_CND_USB_CALIB=<rectify yaml> so it can be derived");
            return false;
        }

        // The depth format is a register write that has to precede Probe-and-Commit,
        // so a mode change is a restart of both pins, not a control write.
        const int previous = xu_->active_mode;
        const esp876::DepthMode previous_byte = xu_->mode_byte;
        xu_->color_node.close();
        xu_->depth_node.close();
        xu_->streaming = false;
        xu_->mode_byte = xu_->modeByteFor(id);
        xu_->format = esp876::depthFormatOf(xu_->mode_byte);
        if (!xu_->startSequence(*m)) {
            xu_->retired.push_back(id);
            CNDCAM_LOG_WARN("CndUsbAdapter", "mode " << id << " failed; restoring " << previous
                      << " and retiring " << id << " for this session");
            const CaptureModeInfo* back = xu_->findMode(previous);
            xu_->mode_byte = previous_byte;
            xu_->format = esp876::depthFormatOf(xu_->mode_byte);
            if (!back || !xu_->startSequence(*back)) {
                xu_->open_flag = false;   // could not get back to a streaming state
                xu_->active_mode = -1;
                is_open_ = false;
            }
            return false;
        }
        xu_->active_mode = id;
        xu_->chip = std::move(chip);
        if (m->has_depth) {
            {
                std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
                xu_->calib_slot = (next_slot >= 0) ? next_slot : 0;
                xu_->intr_base = model;
                xu_->zd_base_table = std::move(zd);
                xu_->intr = xu_->intr_base;
                xu_->zd_table = xu_->zd_base_table;
                xu_->baseline_m = baseline_m;
                xu_->z14_comp_lut.clear();
                xu_->thermal_dirty = true;
            }
            xu_->initThermalCompensation(/*load_env=*/true);
        } else {
            std::lock_guard<std::mutex> lk(xu_->thermal_mutex);
            xu_->intr_base.width = 0;     // no depth stream to describe
            xu_->intr_base.height = 0;
            xu_->intr.width = 0;
            xu_->intr.height = 0;
            xu_->z14_comp_lut.clear();
        }
        intr_ = xu_->intr;
        width_ = m->colour_width;
        height_ = m->colour_height;
        fps_ = m->fps;
        std::cout << "[CndUsbAdapter] mode -> " << m->description << std::endl;
        return true;
    }
#endif
    (void)id;
    return false;
}

// --- IDepthModeControl, superseded ---
//
// Kept so existing callers keep working for one release. DepthModeInfo cannot
// represent a mode with no colour or one needing a disparity table, so those
// are omitted from this list rather than described wrongly -- a caller on the
// old interface sees exactly the modes it could already handle.
bool CndUsbAdapter::listDepthModes(std::vector<DepthModeInfo>& out) {
    std::vector<CaptureModeInfo> modes;
    if (!listCaptureModes(modes)) return false;
    out.clear();
    for (const auto& m : modes) {
        if (!m.has_colour || !m.has_depth || m.needs_lookup_table || m.colour_is_pair) continue;
        DepthModeInfo d;
        d.id = m.id;
        std::snprintf(d.description, sizeof(d.description), "%s", m.description);
        d.color_width = m.colour_width;   d.color_height = m.colour_height;
        d.depth_width = m.depth_width;    d.depth_height = m.depth_height;
        d.fps = m.fps;
        d.rectified = m.rectified;
        d.interleaved = m.interleaved;
        d.needs_lookup_table = m.needs_lookup_table;
        out.push_back(d);
    }
    return !out.empty();
}

bool CndUsbAdapter::getDepthMode(int& id) { return getCaptureMode(id); }
bool CndUsbAdapter::setDepthMode(int id) { return setCaptureMode(id); }

struct CndUsbStereoSource::Impl {
    // IDeviceInfo, read at open from the XU transport; empty otherwise.
    std::string firmware_version;
    std::string serial_number;
#if defined(__linux__) || defined(_WIN32)
    esp876::XuDevice xu;
    CaptureNode node;
    std::string color_path;
#if defined(__linux__)
    // The colour node's UVC controls, from open() to close(): `node` is open
    // only while streaming, and AE/AWB answer before the first grab too.
    int ctrl_fd = -1;
#endif

    int eye_width = 0;
    int eye_height = 0;
    int fps = 0;
    bool swap_lr = false;
    esp876::DepthMode mode = esp876::DepthMode::kColorOnlyRaw;
    std::uint8_t mode_byte = 0;

    std::vector<CaptureModeInfo> modes;
    std::vector<esp876::DepthMode> mode_bytes;
    // Whether modes[i] negotiates the pin as MJPEG. The pair has no second pin
    // to synchronise with, so unlike the depth face this only decides how the
    // frame is opened and decoded.
    std::vector<char> colour_mjpeg;
    int active_mode = -1;
    // Sensors that answer as an S5K3LU; -1 until they have. See
    // countS5k3luSensors().
    std::atomic<int> sensor_count{-1};
#if defined(_WIN32)
    // The standard UVC controls, read for the module's AE state.
    win::UvcControls controls;
#endif
    // Whether the module's AE is known to be off. See CndUsbAdapter::moduleAeOff().
    bool aeOff() const {
#if defined(__linux__)
        return moduleAeOff(node);
#else
        return moduleAeOff(controls);
#endif
    }

    // Every geometry the colour pin offers, in both of the chip's colour-only
    // output modes. Both eyes arrive in one frame, so the per-eye size is half
    // the negotiated width.
    void buildModes() {
        modes.clear();
        mode_bytes.clear();
        colour_mjpeg.clear();
        const auto sizes = enumerateSizes(color_path);

        // A product with a specification sheet offers its L+R rows, raw, and
        // nothing else. See kCocoModes.
        const auto product_id = static_cast<std::uint16_t>(
            std::strtoul(esp876::readUsbAttr(color_path, "idProduct").c_str(), nullptr, 16));
        if (const SpecSheet* sheet = specSheetFor(product_id)) {
            int next_id = 0;
            for (std::size_t i = 0; i < sheet->count; ++i) {
                const SpecMode& r = sheet->rows[i];
                if (r.kind != SpecKind::kPair) continue;
                if (!advertises(sizes, r.width, r.height, r.fps, r.mjpeg)) continue;
                CaptureModeInfo mi;
                mi.id = next_id++;
                mi.has_colour = true;
                mi.has_depth = false;
                mi.colour_is_pair = true;
                mi.rectified = false;
                mi.colour_width = r.width / 2;
                mi.colour_height = r.height;
                mi.fps = r.fps;
                mi.face = CaptureModeInfo::Face::kStereoSource;
                std::snprintf(mi.description, sizeof(mi.description), "%dx%d x2 @%d raw pair%s",
                              r.width / 2, r.height, r.fps, r.mjpeg ? " MJPG" : "");
                modes.push_back(mi);
                mode_bytes.push_back(esp876::DepthMode::kColorOnlyRaw);
                colour_mjpeg.push_back(r.mjpeg);
            }
            return;
        }

        // Which advertised sizes carry both eyes side by side.
        //
        // The module's own calibration names the geometry it was measured at,
        // and every mode is that geometry scaled uniformly and then
        // centre-cropped -- vertically only, on every product seen. So a frame
        // is a pair when its HALF can be reached that way without a horizontal
        // crop, which in integers is  w * calib_h >= 2 * h * calib_w.
        //
        //   CND110, calibrated 1920x1440
        //     3840x1440 -> pair of 1920x1440     2560x960 -> pair of 1280x960
        //     1280x720  -> one eye               640x480  -> one eye
        //   G100+, calibrated 1280x720
        //     2560x720  -> pair of 1280x720      1280x720 -> one eye
        //
        // The rule this replaces asked whether half the width was also
        // advertised. That was right about the G100+ -- it is what stopped the
        // single-eye 1280x720 becoming a fictitious "640x720 pair" -- and wrong
        // about the CoAsia products, where 1920x1440 is not offered on its own
        // and the native-resolution pair was therefore unreachable even though
        // it streams.
        //
        // Falls back to the old rule when no calibration can be read, which is
        // the stub build and any module whose block does not decode. It is less
        // accurate, not wrong.
        StereoRectifyParams calib;
        const bool have_calib = readEsp876Calibration(color_path, calib) &&
                                calib.left.width > 0 && calib.left.height > 0;
        const auto is_pair = [&](const SizeOption& c) {
            if (c.width % 2 != 0) return false;
            if (have_calib) {
                return static_cast<long long>(c.width) * calib.left.height >=
                       2LL * c.height * calib.left.width;
            }
            return std::any_of(sizes.begin(), sizes.end(), [&](const SizeOption& h) {
                return h.width == c.width / 2 && h.height == c.height;
            });
        };
        int next_id = 0;
        for (const auto& s : sizes) {
            if (!is_pair(s)) continue;
            for (int f : s.fps) {
                // Same pair offered both compressed and not: keep the
                // uncompressed one only.
                if (s.mjpeg && offeredUncompressed(sizes, s.width, s.height, f)) continue;
                struct Choice { esp876::DepthMode m; const char* name; bool rect; };
                const Choice choices[] = {
                    {esp876::DepthMode::kColorOnlyRaw, "raw pair", false},
                    {esp876::DepthMode::kColorOnlyRectified, "rectified pair", true},
                };
                for (const auto& c : choices) {
                    CaptureModeInfo mi;
                    mi.id = next_id++;
                    mi.has_colour = true;
                    mi.has_depth = false;
                    mi.colour_is_pair = true;
                    mi.rectified = c.rect;
                    mi.interleaved = false;
                    mi.needs_lookup_table = false;
                    mi.colour_width = s.width / 2;
                    mi.colour_height = s.height;
                    mi.fps = f;
                    mi.face = CaptureModeInfo::Face::kStereoSource;
                    std::snprintf(mi.description, sizeof(mi.description), "%dx%d x2 @%d %s%s",
                                  s.width / 2, s.height, f, c.name, s.mjpeg ? " MJPG" : "");
                    modes.push_back(mi);
                    mode_bytes.push_back(c.m);
                    colour_mjpeg.push_back(s.mjpeg);
                }
            }
        }
    }

    const CaptureModeInfo* findMode(int id) const {
        for (const auto& m : modes)
            if (m.id == id) return &m;
        return nullptr;
    }

    bool colourMjpegFor(int id) const {
        for (std::size_t i = 0; i < modes.size(); ++i)
            if (modes[i].id == id) return colour_mjpeg[i] != 0;
        return false;
    }

    // Which fourcc a geometry is offered as, for the open path -- which knows a
    // size and a rate but not a mode id. An exact rate match wins; otherwise any
    // entry for the geometry answers, so a caller asking for a rate this link
    // cannot carry still opens the pin in the format the device actually has
    // rather than falling back to YUYV and failing S_FMT.
    bool mjpegForGeometry(int eye_w, int eye_h, int fps) const {
        bool found = false, mjpeg = false;
        for (std::size_t i = 0; i < modes.size(); ++i) {
            const auto& m = modes[i];
            if (m.colour_width != eye_w || m.colour_height != eye_h) continue;
            if (m.fps == fps) return colour_mjpeg[i] != 0;
            if (!found) { found = true; mjpeg = colour_mjpeg[i] != 0; }
        }
        return found && mjpeg;
    }

    esp876::DepthMode modeByteFor(int id) const {
        for (std::size_t i = 0; i < modes.size(); ++i)
            if (modes[i].id == id) return mode_bytes[i];
        return esp876::DepthMode::kColorOnlyRaw;
    }

    void stopStream() {
        node.close();
        streaming = false;
    }

    StereoIntrinsics intr{};
    std::uint64_t seq = 0;
    bool open_flag = false;
    // Whether the pin is streaming. open() leaves it false and the first grab()
    // or setCaptureMode() starts it, for the reason given in
    // CndUsbAdapter::openXu().
    bool streaming = false;
#endif
};

CndUsbStereoSource::CndUsbStereoSource() : impl_(std::make_unique<Impl>()) {}
CndUsbStereoSource::~CndUsbStereoSource() { close(); }

// Write the output mode and bring the colour pin up. Split out of open() so a
// mode switch reuses exactly the same sequence -- the register write has to
// precede Probe-and-Commit either way, which means a switch is a restart and
// not a control write.
bool CndUsbStereoSource::openWith(const StereoOpenParams& params, esp876::DepthMode mode) {
#if defined(__linux__) || defined(_WIN32)
    if (impl_->xu.isOpen()) {
        impl_->eye_width = params.width;
        impl_->eye_height = params.height;
        impl_->fps = params.fps;
        impl_->mode = mode;
        impl_->mode_byte = static_cast<std::uint8_t>(mode);

        // Interleave first so the stream layout is settled, then the output format
        // before Probe-and-Commit, because it is not renegotiable once the UVC
        // format is committed.
        if (!impl_->xu.writeRegister(esp876::layout::Register::kInterleave, 0)) {
            CNDCAM_LOG_WARN("CndUsbStereoSource", "interleave register write failed");
            return false;
        }
        if (!impl_->xu.writeRegister(esp876::layout::Register::kDepthFormat, impl_->mode_byte)) {
            CNDCAM_LOG_WARN("CndUsbStereoSource", "output-format register write failed");
            return false;
        }
        std::uint8_t verify = 0;
        if (!impl_->xu.readRegister(esp876::layout::Register::kDepthFormat, verify) ||
            verify != impl_->mode_byte) {
            CNDCAM_LOG_WARN("CndUsbStereoSource", "output-format register verification failed");
            return false;
        }

        // Both eyes arrive in one frame, so the capture is twice as wide.
        if (!impl_->node.open(impl_->color_path, impl_->eye_width * 2, impl_->eye_height, impl_->fps,
                              impl_->mjpegForGeometry(impl_->eye_width, impl_->eye_height,
                                                      impl_->fps))) {
            return false;
        }
        if (!impl_->node.streamOn()) {
            impl_->node.close();
            return false;
        }
        // Keep what the link negotiated, not what was asked for: on a USB 2.0 link
        // a 2560x720 pair runs at 5 fps however politely 30 is requested, and
        // reporting 30 would make a correctly running stream look stalled.
        impl_->fps = impl_->node.fps();
        impl_->open_flag = true;
        impl_->streaming = true;
        return true;
    }
#endif
    (void)params; (void)mode;
    return false;
}

bool CndUsbStereoSource::open(const StereoOpenParams& params) {
    beginOperation();
    const bool ok = openImpl(params);
    last_status_ = ok ? Status::Ok() : takeFailure(StatusCode::BackendError, "open failed");
    return ok;
}

bool CndUsbStereoSource::openImpl(const StereoOpenParams& params) {
#if defined(CNDCAM_HAS_CND_USB_STEREO)
    close();

    std::string where;
    bool no_node = false;
    {
        std::vector<std::string> nodes;
        if (esp876::findVideoNodes(params.left_serial, nodes) && !nodes.empty()) {
            if (impl_->xu.open(nodes[0])) {
                impl_->color_path = nodes[0];
                where = impl_->color_path;
#if defined(__linux__)
                impl_->ctrl_fd = ::open(impl_->color_path.c_str(), O_RDWR);
#elif defined(_WIN32)
                impl_->controls.open(impl_->color_path);
#endif
            }
        } else {
            no_node = true;
        }
    }
    if (!impl_->xu.isOpen()) {
        // Say which of the two it was: nothing on the bus is not the same as a device
        // that is there and does not answer.
        if (no_node) {
            CNDCAM_MAKE_ERROR(StatusCode::DeviceNotFound, "CndUsbStereoSource",
                              "no eSP876 capture node found"
                                  << (params.left_serial.empty() ? "" : " for serial " + params.left_serial));
        } else {
            const int err = impl_->xu.lastError();
            CNDCAM_MAKE_ERROR(StatusCode::BackendError, "CndUsbStereoSource",
                              "the eSP876 capture node was found but does not answer Extension Unit queries"
                                  << (err ? ": " + xuErrorText(err) : std::string()));
        }
        return false;
    }

    impl_->buildModes();
    impl_->swap_lr = params.swap_lr;

    StereoOpenParams want = params;
    if (want.width <= 0) want.width = kDefaultEyeWidth;
    if (want.height <= 0) want.height = kDefaultEyeHeight;
    if (want.fps <= 0) want.fps = kDefaultFps;
    // XU starts on the first grab() or setCaptureMode(). The Windows SDK starts
    // below, on the thread that opens the source.
    impl_->eye_width = want.width;
    impl_->eye_height = want.height;
    impl_->fps = want.fps;
    impl_->mode = resolveStereoMode();
#if defined(__linux__) || defined(_WIN32)
    impl_->mode_byte = static_cast<std::uint8_t>(impl_->mode);
#endif
    impl_->streaming = false;

    // Record which entry of the mode list this is, so getCaptureMode() has an
    // answer and a failed switch has something to restore.
    impl_->active_mode = -1;
    for (const auto& m : impl_->modes) {
        if (m.colour_width == impl_->eye_width && m.colour_height == impl_->eye_height &&
            m.fps == impl_->fps && impl_->modeByteFor(m.id) == impl_->mode) {
            impl_->active_mode = m.id;
            break;
        }
    }

    // The source deliberately reports no focal length or baseline: it does not
    // know them, and inventing placeholders is how a wrong depth scale gets
    // downstream unnoticed. The calibration YAML the pipeline is opened with is
    // the single authority, or the module's own flash where it is decoded.
    impl_->intr = StereoIntrinsics{};
    impl_->intr.left.width = impl_->eye_width;
    impl_->intr.left.height = impl_->eye_height;
    impl_->intr.left.depth_scale = 0.001;
    // Names the model, not the coefficients: the raw pair really is described by
    // eight rational-polynomial terms -- that is what the chip stores -- but
    // this source reads no flash, so the coefficients stay zero and the
    // calibration remains the only place they come from. The rectified pair needs none by construction.
    impl_->intr.left.distortion_model = impl_->mode == esp876::DepthMode::kColorOnlyRectified
                                            ? DistortionModel::None
                                            : DistortionModel::RationalPolynomial;
    impl_->intr.right = impl_->intr.left;
    // Stated rather than left to the default, because the paragraph above is a
    // decision and not an omission: this face reports no model on purpose.
    impl_->intr.left.calibration_source = CalibrationSource::Unknown;
    impl_->intr.right.calibration_source = CalibrationSource::Unknown;
    impl_->intr.calibration_source = CalibrationSource::Unknown;


    impl_->seq = 0;
    impl_->firmware_version.clear();
    impl_->serial_number.clear();
    if (!impl_->color_path.empty() && impl_->xu.isOpen()) {
        if (!readEsp876FirmwareVersion(impl_->color_path, impl_->firmware_version))
            impl_->firmware_version.clear();
        impl_->serial_number = esp876::readUsbAttr(impl_->color_path, "serial");
    }
    impl_->open_flag = true;
    std::cout << "[CndUsbStereoSource] opened " << impl_->eye_width * 2 << "x"
              << impl_->eye_height << " @" << impl_->fps << " on " << where
              << " -> two " << impl_->eye_width << "x" << impl_->eye_height << " eyes ("
              << (impl_->mode == esp876::DepthMode::kColorOnlyRectified
                      ? "hardware-rectified, do NOT apply a calibration on top"
                      : "raw, apply the calibration")
              << "), " << (impl_->streaming ? "streaming" : "streams on first grab") << std::endl;
    return true;
#else
    (void)params;
    return false;
#endif
}

void CndUsbStereoSource::close() {
#if defined(CNDCAM_HAS_CND_USB_STEREO)
    impl_->stopStream();
    impl_->xu.close();
#if defined(__linux__)
    if (impl_->ctrl_fd >= 0) ::close(impl_->ctrl_fd);
    impl_->ctrl_fd = -1;
#elif defined(_WIN32)
    impl_->controls.close();
#endif
    impl_->open_flag = false;
    impl_->sensor_count = -1;
#endif
}

bool CndUsbStereoSource::isOpen() const {
#if defined(CNDCAM_HAS_CND_USB_STEREO)
    return impl_->open_flag;
#else
    return false;
#endif
}

StereoIntrinsics CndUsbStereoSource::intrinsics() const {
#if defined(CNDCAM_HAS_CND_USB_STEREO)
    return impl_->intr;
#else
    return StereoIntrinsics{};
#endif
}

bool CndUsbStereoSource::grab(StereoFrame& out) {
    beginOperation();
    const bool ok = grabImpl(out);
    if (ok) {
        last_status_ = Status::Ok();
    } else if (!isOpen()) {
        last_status_ = Status::Error(StatusCode::Disconnected, "device is not open (closed or lost)");
    } else {
        last_status_ = takeFailure(StatusCode::Timeout, "no frame delivered");
#if defined(CNDCAM_HAS_CND_USB_STEREO) && (defined(__linux__) || defined(_WIN32))
        // The capture node vanishing is an unplug, not a slow frame (see CndUsbAdapter::grab()).
        if (impl_->node.lost() && impl_->node.lostCode() == StatusCode::DeviceBusy) {
            // Windows only: another application has the camera. Log and close it
            // the way the Linux path does (S_FMT refused, see CndUsbAdapter::grab()).
            CNDCAM_LOG_WARN("CndUsbStereoSource", "start " << impl_->node.width() << "x"
                      << impl_->node.height() << " on " << impl_->node.path()
                      << ": Device or resource busy");
            CNDCAM_LOG_WARN("CndUsbStereoSource", impl_->eye_width * 2 << "x" << impl_->eye_height
                      << " @" << impl_->fps << " did not start streaming; closing");
            impl_->stopStream();
            impl_->open_flag = false;
            impl_->active_mode = -1;
            last_status_ = Status::Error(StatusCode::Disconnected, "device is not open (closed or lost)");
        } else if (impl_->node.lost()) {
            last_status_ = recordStatus(
                Status::Error(StatusCode::Disconnected,
                              "capture device lost: " + impl_->node.lostReason(),
                              impl_->node.lostErrno()),
                "CndUsbStereoSource");
            impl_->stopStream();
            impl_->open_flag = false;
            impl_->active_mode = -1;
        }
#endif
    }
    return ok;
}

bool CndUsbStereoSource::grabImpl(StereoFrame& out) {
#if defined(CNDCAM_HAS_CND_USB_STEREO)
    if (!impl_->open_flag) return false;
    if (!impl_->streaming) {
        StereoOpenParams p;
        p.width = impl_->eye_width;
        p.height = impl_->eye_height;
        p.fps = impl_->fps;
        p.swap_lr = impl_->swap_lr;
        if (!openWith(p, impl_->mode)) {
            CNDCAM_LOG_WARN("CndUsbStereoSource", p.width * 2 << "x" << p.height << " @"
                      << p.fps << " did not start streaming; closing");
            impl_->stopStream();
            impl_->open_flag = false;
            impl_->active_mode = -1;
            return false;
        }
    }

    cv::Mat left, right;
    std::uint64_t timestamp_ns = 0;
    if (impl_->xu.isOpen()) {
        const std::uint8_t* data = nullptr;
        std::size_t bytes = 0;
        const int index = impl_->node.dequeue(data, bytes, &timestamp_ns);
        if (index < 0) return false;

        const int w = impl_->node.width(), h = impl_->node.height();
        const bool mjpeg = impl_->node.isMjpeg();
        // Only an uncompressed frame has a size that can be checked against the
        // geometry; for MJPEG bytesused is the compressed length and the decoder is
        // what rejects a truncated frame.
        if (!mjpeg) {
            const std::size_t need = static_cast<std::size_t>(w) * h * 2;
            if (bytes < need) {
                CNDCAM_LOG_WARN("CndUsbStereoSource", "short frame: " << bytes << " bytes for " << w << "x"
                          << h);
                impl_->node.requeue(index);
                return false;
            }
        }

        // Convert each half separately, straight from its YUYV ROI into its own
        // packed Mat. Converting the whole 2560-wide frame and then cloning two
        // halves out of it gives bit-identical output but costs an extra 1.8 ms per
        // frame in the two 2.7 MB copies -- 11% of a 60 fps budget -- because a
        // cv::Mat ROI keeps the full 2560-wide stride and cannot be handed
        // downstream as packed rows. Splitting on the input side is safe here: the
        // half boundary at x = 1280 is even, so it lands on a YUYV pair boundary.
        //
        // The frame's first 16 bytes have had their LSBs overwritten by the embedded
        // frame counter, which is invisible at 8-bit display depth.
        const int half = w / 2;
        if (mjpeg) {
            // The USB 2.0 case, where the colour pin offers nothing else. Decoding
            // yields BGR already, so the halves are clones of ROIs -- there is no
            // conversion to fold the split into the way the YUYV path does.
            const cv::Mat encoded(1, static_cast<int>(bytes), CV_8UC1,
                                  const_cast<std::uint8_t*>(data));
            cv::Mat bgr = cv::imdecode(encoded, cv::IMREAD_COLOR);
            if (bgr.empty() || bgr.cols != w || bgr.rows != h) {
                CNDCAM_LOG_WARN("CndUsbStereoSource", "MJPEG decode gave "
                          << (bgr.empty()
                                  ? std::string("nothing")
                                  : std::to_string(bgr.cols) + "x" + std::to_string(bgr.rows))
                          << " for " << w << "x" << h << " (" << bytes << " bytes)");
                impl_->node.requeue(index);
                return false;
            }
            left = bgr(cv::Rect(0, 0, half, h)).clone();
            right = bgr(cv::Rect(half, 0, w - half, h)).clone();
        } else {
            const cv::Mat yuyv(h, w, CV_8UC2, const_cast<std::uint8_t*>(data));
            cv::cvtColor(yuyv(cv::Rect(0, 0, half, h)), left, cv::COLOR_YUV2BGR_YUYV);
            cv::cvtColor(yuyv(cv::Rect(half, 0, w - half, h)), right, cv::COLOR_YUV2BGR_YUYV);
        }
        impl_->node.requeue(index);
    } else {
        return false;
    }
    if (impl_->swap_lr) std::swap(left, right);

    detail::wrapStereoFrame(out, std::move(left), PixelFormat::BGR8, std::move(right),
                            PixelFormat::BGR8);
    out.intrinsics = impl_->intr;
    // One sensor exposure produced both eyes, so they share a timestamp exactly
    // rather than being paired after the fact -- pair_delta_ns is genuinely 0
    // here, not merely unmeasured.
    out.capture = StereoCaptureMeta{};
    out.capture.valid = timestamp_ns != 0;
    out.capture.left_timestamp_ns = timestamp_ns;
    out.capture.right_timestamp_ns = timestamp_ns;
    out.capture.left_sequence = impl_->seq;
    out.capture.right_sequence = impl_->seq;
    out.capture.pair_delta_ns = 0;
    out.setCaptureMeta(timestamp_ns != 0
                           ? timestamp_ns
                           : static_cast<std::uint64_t>(
                                 std::chrono::steady_clock::now().time_since_epoch().count()),
                       impl_->seq++);
    return true;
#else
    (void)out;
    return false;
#endif
}

void* CndUsbStereoSource::queryCapability(std::string_view id) {
    if (id == ICaptureModeControl::kId) return static_cast<ICaptureModeControl*>(this);
    if (id == ISensorExposureControl::kId) return static_cast<ISensorExposureControl*>(this);
    if (id == IExposureControl::kId) return static_cast<IExposureControl*>(this);
    if (id == IWhiteBalanceControl::kId) return static_cast<IWhiteBalanceControl*>(this);
    if (id == IStereoStreamInfo::kId) return static_cast<IStereoStreamInfo*>(this);
    if (id == IDeviceInfo::kId) return static_cast<IDeviceInfo*>(this);
    if (id == IDeviceTemperature::kId) return static_cast<IDeviceTemperature*>(this);
    return nullptr;
}

bool CndUsbStereoSource::readTemperature(double& celsius) {
    if (!impl_->open_flag) return false;
    return readModuleTemperature(impl_->xu, celsius);
}

namespace {
bool copyOut(const std::string& s, char* buf, std::size_t size) {
    if (!buf || s.empty() || size <= s.size()) return false;
    std::memcpy(buf, s.c_str(), s.size() + 1);
    return true;
}
}  // namespace

bool CndUsbStereoSource::getFirmwareVersion(char* buf, std::size_t size) {
    return copyOut(impl_->firmware_version, buf, size);
}

bool CndUsbStereoSource::getSerialNumber(char* buf, std::size_t size) {
    return copyOut(impl_->serial_number, buf, size);
}

int CndUsbStereoSource::sensorCount() {
#if defined(__linux__) || defined(_WIN32)
    if (!impl_->open_flag || !impl_->streaming) return 0;
    if (impl_->sensor_count <= 0) impl_->sensor_count = countS5k3luSensors(impl_->xu);
    return impl_->sensor_count;
#else
    return 0;
#endif
}

bool CndUsbStereoSource::readSensorExposure(int index, SensorExposure& out) {
#if defined(__linux__) || defined(_WIN32)
    if (index < 0 || index >= sensorCount()) return false;
    return readS5k3luExposure(impl_->xu, index, impl_->fps, out);
#else
    (void)index; (void)out;
    return false;
#endif
}

bool CndUsbStereoSource::getSensorGainRange(int index, double& min, double& max) {
#if defined(__linux__) || defined(_WIN32)
    if (index < 0 || index >= impl_->sensor_count) return false;
    return readS5k3luGainRange(impl_->xu, index, min, max);
#else
    (void)index; (void)min; (void)max;
    return false;
#endif
}

bool CndUsbStereoSource::setSensorGain(int index, double gain) {
#if defined(__linux__) || defined(_WIN32)
    if (index < 0 || index >= impl_->sensor_count) return false;
    return writeS5k3luGain(impl_->xu, index, gain);
#else
    (void)index; (void)gain;
    return false;
#endif
}

bool CndUsbStereoSource::getAnalogGainRange(int index, double& min, double& max) {
#if defined(__linux__) || defined(_WIN32)
    if (index < 0 || index >= impl_->sensor_count) return false;
    return readS5k3luAnalogRange(impl_->xu, index, min, max);
#else
    (void)index; (void)min; (void)max;
    return false;
#endif
}

bool CndUsbStereoSource::setAnalogGain(int index, double gain) {
#if defined(__linux__) || defined(_WIN32)
    if (index < 0 || index >= impl_->sensor_count || !impl_->aeOff()) return false;
    return writeS5k3luAnalogGain(impl_->xu, index, gain);
#else
    (void)index; (void)gain;
    return false;
#endif
}

bool CndUsbStereoSource::getDigitalGainRange(int index, double& min, double& max) {
#if defined(__linux__) || defined(_WIN32)
    if (index < 0 || index >= impl_->sensor_count) return false;
    min = 1.0;
    max = kS5k3luDigitalMax;
    return true;
#else
    (void)index; (void)min; (void)max;
    return false;
#endif
}

bool CndUsbStereoSource::setDigitalGain(int index, double gain) {
#if defined(__linux__) || defined(_WIN32)
    if (index < 0 || index >= impl_->sensor_count || !impl_->aeOff()) return false;
    return writeS5k3luDigitalGain(impl_->xu, index, gain);
#else
    (void)index; (void)gain;
    return false;
#endif
}

bool CndUsbStereoSource::getSensorExposureRange(int index, double& min_ms, double& max_ms) {
#if defined(__linux__) || defined(_WIN32)
    if (index < 0 || index >= impl_->sensor_count) return false;
    return readS5k3luExposureRange(impl_->xu, index, impl_->fps, min_ms, max_ms);
#else
    (void)index; (void)min_ms; (void)max_ms;
    return false;
#endif
}

bool CndUsbStereoSource::setSensorExposure(int index, double ms) {
#if defined(__linux__) || defined(_WIN32)
    if (index < 0 || index >= impl_->sensor_count || !impl_->aeOff()) return false;
    return writeS5k3luExposure(impl_->xu, index, impl_->fps, ms);
#else
    (void)index; (void)ms;
    return false;
#endif
}

// --- IExposureControl / IWhiteBalanceControl ---
//
// The colour pin's UVC controls, as CndUsbAdapter reads and writes them on the
// same module; its methods say why each step is there.
#if defined(__linux__)
namespace {
bool stereoCtrlRange(int fd, std::uint32_t id, ControlRange& range) {
    if (fd < 0) return false;
    v4l2_queryctrl q{};
    q.id = id;
    if (::ioctl(fd, VIDIOC_QUERYCTRL, &q) < 0 || (q.flags & V4L2_CTRL_FLAG_DISABLED)) return false;
    range.min = q.minimum;
    range.max = q.maximum;
    range.step = q.step > 0 ? q.step : 1;
    range.def = q.default_value;
    return true;
}

bool stereoCtrlGet(int fd, std::uint32_t id, int& value) {
    ControlRange r;
    if (!stereoCtrlRange(fd, id, r)) return false;
    v4l2_control c{};
    c.id = id;
    if (::ioctl(fd, VIDIOC_G_CTRL, &c) < 0) return false;
    value = c.value;
    return true;
}

bool stereoCtrlSet(int fd, std::uint32_t id, int value) {
    ControlRange r;
    if (!stereoCtrlRange(fd, id, r)) return false;
    v4l2_control c{};
    c.id = id;
    c.value = value;
    return ::ioctl(fd, VIDIOC_S_CTRL, &c) == 0;
}
}  // namespace
#endif

bool CndUsbStereoSource::getAutoExposure(bool& enabled) {
#if defined(__linux__)
    int v = 0;
    if (!stereoCtrlGet(impl_->ctrl_fd, kV4l2ExposureAuto, v)) return false;
    enabled = v != V4L2_EXPOSURE_MANUAL;
    return true;
#elif defined(_WIN32)
    win::UvcRange r;
    long v = 0;
    return impl_->controls.range(win::UvcControls::Control::kExposure, r) && r.can_auto &&
           impl_->controls.get(win::UvcControls::Control::kExposure, v, enabled);
#else
    (void)enabled;
    return false;
#endif
}

bool CndUsbStereoSource::getExposure(int& value) {
#if defined(__linux__)
    return stereoCtrlGet(impl_->ctrl_fd, kV4l2ExposureAbs, value);
#elif defined(_WIN32)
    long v = 0;
    bool automatic = false;
    if (!impl_->controls.get(win::UvcControls::Control::kExposure, v, automatic)) return false;
    value = exposureUnitsFromLog2(v);
    return true;
#else
    (void)value;
    return false;
#endif
}

bool CndUsbStereoSource::getExposureRange(ControlRange& range) {
    // The frame interval is the ceiling, as on the depth face.
    const auto capToFrame = [this](ControlRange& r) {
        if (impl_->fps <= 0) return;
        const float cap = static_cast<float>(kExposureUnitsPerSecond) / static_cast<float>(impl_->fps);
        if (r.max > cap) r.max = cap;
        if (r.max < r.min) r.max = r.min;
    };
#if defined(__linux__)
    if (!stereoCtrlRange(impl_->ctrl_fd, kV4l2ExposureAbs, range)) return false;
    int dynamic = 0;
    if (!(stereoCtrlGet(impl_->ctrl_fd, kV4l2DynFramerate, dynamic) && dynamic != 0)) capToFrame(range);
    return true;
#elif defined(_WIN32)
    long lo = 0, hi = 0, def = 0;
    {
        win::UvcRange r;
        if (!impl_->controls.range(win::UvcControls::Control::kExposure, r)) return false;
        lo = r.min; hi = r.max; def = r.def;
    }
    range.min = static_cast<float>(exposureUnitsFromLog2(lo));
    range.max = static_cast<float>(exposureUnitsFromLog2(hi));
    range.step = 1.0f;
    capToFrame(range);
    range.def = std::clamp(static_cast<float>(exposureUnitsFromLog2(def)), range.min, range.max);
    return true;
#else
    (void)range;
    (void)capToFrame;
    return false;
#endif
}

void CndUsbStereoSource::setAutoExposure(bool enabled) {
#if defined(__linux__)
    stereoCtrlSet(impl_->ctrl_fd, kV4l2ExposureAuto,
                  enabled ? V4L2_EXPOSURE_APERTURE_PRIORITY : V4L2_EXPOSURE_MANUAL);
#elif defined(_WIN32)
    long v = 0;
    bool automatic = false;
    if (impl_->controls.get(win::UvcControls::Control::kExposure, v, automatic))
        impl_->controls.set(win::UvcControls::Control::kExposure, v, enabled);
#else
    (void)enabled;
#endif
}

void CndUsbStereoSource::setExposure(int value) {
#if defined(__linux__)
    int mode = 0;
    if (stereoCtrlGet(impl_->ctrl_fd, kV4l2ExposureAuto, mode) && mode != V4L2_EXPOSURE_MANUAL)
        stereoCtrlSet(impl_->ctrl_fd, kV4l2ExposureAuto, V4L2_EXPOSURE_MANUAL);
    stereoCtrlSet(impl_->ctrl_fd, kV4l2ExposureAbs, value);
#elif defined(_WIN32)
    win::UvcRange r;
    if (impl_->controls.range(win::UvcControls::Control::kExposure, r))
        impl_->controls.set(win::UvcControls::Control::kExposure,
                            std::clamp(exposureLog2FromUnits(value), r.min, r.max), false);
#else
    (void)value;
#endif
}

bool CndUsbStereoSource::getAutoWhiteBalance(bool& enabled) {
#if defined(__linux__)
    int v = 0;
    if (!stereoCtrlGet(impl_->ctrl_fd, kV4l2AutoWb, v)) return false;
    enabled = v != 0;
    return true;
#elif defined(_WIN32)
    win::UvcRange r;
    long v = 0;
    return impl_->controls.range(win::UvcControls::Control::kWhiteBalance, r) && r.can_auto &&
           impl_->controls.get(win::UvcControls::Control::kWhiteBalance, v, enabled);
#else
    (void)enabled;
    return false;
#endif
}

bool CndUsbStereoSource::getWhiteBalance(int& value) {
#if defined(__linux__)
    return stereoCtrlGet(impl_->ctrl_fd, kV4l2WbTemp, value);
#elif defined(_WIN32)
    long v = 0;
    bool automatic = false;
    if (!impl_->controls.get(win::UvcControls::Control::kWhiteBalance, v, automatic)) return false;
    value = static_cast<int>(v);
    return true;
#else
    (void)value;
    return false;
#endif
}

bool CndUsbStereoSource::getWhiteBalanceRange(ControlRange& range) {
#if defined(__linux__)
    return stereoCtrlRange(impl_->ctrl_fd, kV4l2WbTemp, range);
#elif defined(_WIN32)
    long lo = 0, hi = 0, step = 0, def = 0;
    {
        win::UvcRange r;
        if (!impl_->controls.range(win::UvcControls::Control::kWhiteBalance, r)) return false;
        lo = r.min; hi = r.max; step = r.step; def = r.def;
    }
    range.min = static_cast<float>(lo);
    range.max = static_cast<float>(hi);
    range.step = static_cast<float>(step);
    range.def = static_cast<float>(def);
    return true;
#else
    (void)range;
    return false;
#endif
}

void CndUsbStereoSource::setAutoWhiteBalance(bool enabled) {
#if defined(__linux__)
    stereoCtrlSet(impl_->ctrl_fd, kV4l2AutoWb, enabled ? 1 : 0);
#elif defined(_WIN32)
    long v = 0;
    bool automatic = false;
    if (impl_->controls.get(win::UvcControls::Control::kWhiteBalance, v, automatic))
        impl_->controls.set(win::UvcControls::Control::kWhiteBalance, v, enabled);
#else
    (void)enabled;
#endif
}

void CndUsbStereoSource::setWhiteBalance(int value) {
#if defined(__linux__)
    int automatic = 0;
    if (stereoCtrlGet(impl_->ctrl_fd, kV4l2AutoWb, automatic) && automatic != 0)
        stereoCtrlSet(impl_->ctrl_fd, kV4l2AutoWb, 0);
    stereoCtrlSet(impl_->ctrl_fd, kV4l2WbTemp, value);
#elif defined(_WIN32)
    win::UvcRange r;
    if (impl_->controls.range(win::UvcControls::Control::kWhiteBalance, r))
        impl_->controls.set(win::UvcControls::Control::kWhiteBalance,
                            std::clamp(static_cast<long>(value), r.min, r.max), false);
#else
    (void)value;
#endif
}

bool CndUsbStereoSource::streamInfo(StereoStreamInfo& info) const {
#if defined(__linux__) || defined(_WIN32)
    if (!impl_->node.isOpen()) return false;
    info.width = impl_->node.width();
    info.height = impl_->node.height();
    info.pixel_format = impl_->node.isMjpeg() ? "MJPG" : "YUYV";
    return true;
#else
    (void)info;
    return false;
#endif
}

bool CndUsbStereoSource::listCaptureModes(std::vector<CaptureModeInfo>& out) {
#if defined(CNDCAM_HAS_CND_USB_STEREO)
    if (impl_->modes.empty()) return false;
    out = impl_->modes;
    return true;
#else
    (void)out;
    return false;
#endif
}

bool CndUsbStereoSource::getCaptureMode(int& id) {
#if defined(CNDCAM_HAS_CND_USB_STEREO)
    if (!impl_->open_flag || impl_->active_mode < 0) return false;
    id = impl_->active_mode;
    return true;
#else
    (void)id;
    return false;
#endif
}

bool CndUsbStereoSource::setCaptureMode(int id) {
#if defined(CNDCAM_HAS_CND_USB_STEREO)
    if (!impl_->open_flag) return false;
    if (id == impl_->active_mode) return true;
    const CaptureModeInfo* m = impl_->findMode(id);
    if (!m) return false;

    // Selecting the output mode is a register write that has to precede
    // Probe-and-Commit, so this is a restart. Remember enough to put the
    // previous mode back when the new one will not stream.
    const int previous = impl_->active_mode;
    StereoOpenParams p;
    p.width = m->colour_width;
    p.height = m->colour_height;
    p.fps = m->fps;
    p.swap_lr = impl_->swap_lr;
    const esp876::DepthMode wanted = impl_->modeByteFor(id);

    impl_->stopStream();
    if (!openWith(p, wanted)) {
        CNDCAM_LOG_WARN("CndUsbStereoSource", "mode " << id << " failed; restoring " << previous);
        const CaptureModeInfo* back = impl_->findMode(previous);
        if (back) {
            StereoOpenParams bp;
            bp.width = back->colour_width;
            bp.height = back->colour_height;
            bp.fps = back->fps;
            bp.swap_lr = impl_->swap_lr;
            if (openWith(bp, impl_->modeByteFor(previous))) return false;
        }
        impl_->open_flag = false;
        impl_->active_mode = -1;
        return false;
    }
    impl_->active_mode = id;
    std::cout << "[CndUsbStereoSource] mode -> " << m->description << std::endl;
    return true;
#else
    (void)id;
    return false;
#endif
}


// --- public: the module's own calibration -----------------------------------

bool scaleIntrinsicsToStream(Intrinsics& intr, int calib_w, int calib_h,
                             int stream_w, int stream_h) {
    if (calib_w <= 0 || calib_h <= 0 || stream_w <= 0 || stream_h <= 0) return false;
    if (calib_w == stream_w && calib_h == stream_h) return true;

    const double scale = std::max(static_cast<double>(stream_w) / calib_w,
                                  static_cast<double>(stream_h) / calib_h);
    const double crop_x = (calib_w * scale - stream_w) * 0.5;
    const double crop_y = (calib_h * scale - stream_h) * 0.5;
    const double cx = intr.cx * scale - crop_x;
    const double cy = intr.cy * scale - crop_y;

    // 10% of the frame: loose enough for a real lens, tight enough to catch a
    // model that does not belong to these pixels.
    if (std::fabs(cx - stream_w * 0.5) > stream_w * 0.10 ||
        std::fabs(cy - stream_h * 0.5) > stream_h * 0.10)
        return false;

    intr.fx *= scale;
    intr.fy *= scale;
    intr.cx = cx;
    intr.cy = cy;
    intr.width = stream_w;
    intr.height = stream_h;
    return true;
}

bool esp876CalibrationAvailable() {
#if defined(__linux__) || defined(_WIN32)
    return esp876::FlashReader::isAvailable();
#else
    return false;
#endif
}

bool decodeEsp876CalibrationBlock(const std::vector<std::uint8_t>& block,
                                  StereoRectifyParams& out) {
#if defined(__linux__) || defined(_WIN32)
    StereoRectifyParams p;
    if (!decodeStereoCalibrationFromFlashBlock(block, p)) return false;
    out = p;
    return true;
#else
    (void)block;
    (void)out;
    return false;
#endif
}

bool readEsp876RectifiedIntrinsics(const std::string& video_path,
                                   int frame_width, int frame_height, Intrinsics& out) {
#if defined(__linux__) || defined(_WIN32)
    if (!esp876::FlashReader::isAvailable()) return false;

    std::string path = video_path;
    if (path.empty()) {
        std::vector<std::string> nodes;
        if (!esp876::findVideoNodes(std::string(), nodes) || nodes.empty()) return false;
        path = nodes.front();
    }

    if (frame_width > 0 && frame_height > 0) {
        SlotModel sm;
        bool exact = false;
        if (!slotModelForStream(path, frame_width, frame_height, sm, exact)) return false;
        out = sm.intr;
        return true;
    }
    // No frame given: the first slot, in the frame it was written for.
    std::vector<std::uint8_t> blk;
    if (!readCalibrationBlock(path, blk)) return false;
    int sheet_w = 0, sheet_h = 0;
    if (const SpecSheet* sheet = specSheetOf(path)) specSlotFrame(*sheet, 0, sheet_w, sheet_h);
    SlotModel sm;
    if (!decodeSlotModel(blk, sm, sheet_w, sheet_h)) return false;
    out = sm.intr;
    return true;
#else
    (void)video_path; (void)frame_width; (void)frame_height; (void)out;
    return false;
#endif
}

#if defined(__linux__) || defined(_WIN32)
namespace {

// An empty path means the first eSP876 found. The colour pin is the one that
// answers Extension Unit queries, and findVideoNodes returns the pins in that
// order.
bool resolveEsp876Path(const std::string& video_path, std::string& path) {
    path = video_path;
    if (!path.empty()) return true;
    std::vector<std::string> nodes;
    if (!esp876::findVideoNodes(std::string(), nodes) || nodes.empty()) return false;
    path = nodes.front();
    return true;
}

// One slot's rig. The rectified frame comes from the product's sheet when there
// is one, from `rect_w`/`rect_h` when the caller already knows it, and from the
// principal point otherwise.
bool decodeEsp876Slot(const std::string& path, int slot, int rect_w, int rect_h,
                      StereoRectifyParams& out) {
    std::vector<std::uint8_t> blk;
    if (!readCalibrationSlot(path, slot, blk)) return false;
    if (rect_w <= 0 || rect_h <= 0) {
        rect_w = rect_h = 0;
        if (const SpecSheet* sheet = specSheetOf(path)) specSlotFrame(*sheet, slot, rect_w, rect_h);
    }
    StereoRectifyParams p;
    if (!decodeStereoCalibrationFromFlashBlock(blk, p, rect_w, rect_h)) return false;
    out = p;
    return true;
}

}  // namespace
#endif

bool findEsp876ControlNode(const std::string& serial, std::string& video_path) {
#if defined(__linux__) || defined(_WIN32)
    std::vector<std::string> nodes;
    if (!esp876::findVideoNodes(serial, nodes) || nodes.empty()) return false;
    video_path = nodes.front();
    return true;
#else
    (void)serial; (void)video_path;
    return false;
#endif
}

bool listEsp876CalibrationSlots(const std::string& video_path, std::vector<int>& slots) {
#if defined(__linux__) || defined(_WIN32)
    slots.clear();
    std::string path;
    if (!esp876::FlashReader::isAvailable() || !resolveEsp876Path(video_path, path)) return false;
    for (int slot = 0; slot < esp876::layout::kCalibSlots; ++slot) {
        std::vector<std::uint8_t> blk;
        if (!readCalibrationSlot(path, slot, blk)) break;
        slots.push_back(slot);
    }
    return !slots.empty();
#else
    (void)video_path; slots.clear();
    return false;
#endif
}

bool readEsp876SlotCalibration(const std::string& video_path, int slot,
                               StereoRectifyParams& out) {
#if defined(__linux__) || defined(_WIN32)
    std::string path;
    if (!esp876::FlashReader::isAvailable() || !resolveEsp876Path(video_path, path)) return false;
    return decodeEsp876Slot(path, slot, 0, 0, out);
#else
    (void)video_path; (void)slot; (void)out;
    return false;
#endif
}

bool readEsp876CalibrationForFrame(const std::string& video_path, int width, int height,
                                   StereoRectifyParams& out, int* slot_out) {
#if defined(__linux__) || defined(_WIN32)
    std::string path;
    if (width <= 0 || height <= 0) return false;
    if (!esp876::FlashReader::isAvailable() || !resolveEsp876Path(video_path, path)) return false;
    int slot = -1;
    if (const SpecSheet* sheet = specSheetOf(path)) {
        if (!specSlotForFrame(*sheet, width, height, slot)) return false;
    } else {
        // No sheet: the slot whose principal point says it was written for
        // this frame, in order, stopping at the first the module does not have.
        for (int s = 0; s < esp876::layout::kCalibSlots && slot < 0; ++s) {
            std::vector<std::uint8_t> blk;
            if (!readCalibrationSlot(path, s, blk)) break;
            SlotModel sm;
            if (decodeSlotModel(blk, sm) && sm.intr.width == width && sm.intr.height == height)
                slot = s;
        }
        if (slot < 0) return false;
    }
    if (!decodeEsp876Slot(path, slot, width, height, out)) return false;
    if (slot_out) *slot_out = slot;
    return true;
#else
    (void)video_path; (void)width; (void)height; (void)out; (void)slot_out;
    return false;
#endif
}

bool readEsp876SlotFiles(const std::string& video_path, int slot, Esp876SlotFiles& out) {
#if defined(__linux__) || defined(_WIN32)
    std::string path;
    if (!esp876::FlashReader::isAvailable() || !resolveEsp876Path(video_path, path)) return false;
    // Whole files, uncached: a backup has to be what the part holds now, and
    // the calibration cache keeps only the decoded prefix of a log.
    esp876::FlashReader fr;
    if (!fr.open(path)) return false;
    namespace L = esp876::layout;
    auto file = [slot](L::Region r) { return L::CalibFile{r, L::CalibGroup::kFactory, slot}; };
    Esp876SlotFiles f;
    f.slot = slot;
    if (!fr.read(file(L::Region::kCalibration), f.log) || f.log.empty()) return false;
    // The rest are optional; a refused read leaves the vector empty.
    if (!fr.read(file(L::Region::kZdTable), f.zd)) f.zd.clear();
    if (!fr.read(file(L::Region::kRectifyTable), f.rectify)) f.rectify.clear();
    if (!fr.read(file(L::Region::kYOffset), f.yoffset)) f.yoffset.clear();
    out = std::move(f);
    return true;
#else
    (void)video_path; (void)slot; (void)out;
    return false;
#endif
}

bool readEsp876FirmwareVersion(const std::string& video_path, std::string& out) {
#if defined(__linux__) || defined(_WIN32)
    std::string path;
    int index = -1;
    if (!esp876::FlashReader::isAvailable() || !resolveEsp876Path(video_path, path) ||
        !esp876::layout::deviceStringIndex(esp876::layout::DeviceString::kFirmwareVersion, index))
        return false;
    esp876::FlashReader fr;
    std::vector<std::uint8_t> block;
    if (!fr.open(path) || !fr.read(esp876::layout::Region::kDeviceStrings, block)) return false;
    const std::vector<std::string> strings = esp876::decodeDeviceStrings(block);
    if (index < 0 || static_cast<std::size_t>(index) >= strings.size() || strings[index].empty())
        return false;
    out = strings[index];
    return true;
#else
    (void)video_path; (void)out;
    return false;
#endif
}

bool readEsp876Sram(const std::string& video_path, std::uint16_t address, std::size_t length,
                    std::vector<std::uint8_t>& out) {
#if defined(__linux__) || defined(_WIN32)
    std::string path;
    if (!esp876::FlashReader::isAvailable() || !resolveEsp876Path(video_path, path)) return false;
    esp876::FlashReader fr;
    return fr.open(path) && fr.readSram(address, static_cast<std::uint32_t>(length), out);
#else
    (void)video_path; (void)address; (void)length; (void)out;
    return false;
#endif
}

bool writeEsp876Sram(const std::string& video_path, std::uint16_t address,
                     const std::vector<std::uint8_t>& data) {
#if defined(__linux__) || defined(_WIN32)
    std::string path;
    if (!esp876::FlashReader::isAvailable() || !resolveEsp876Path(video_path, path)) return false;
    esp876::FlashReader fr;
    return fr.open(path) && fr.writeSram(address, data);
#else
    (void)video_path; (void)address; (void)data;
    return false;
#endif
}

bool readEsp876Calibration(const std::string& video_path, StereoRectifyParams& out) {
#if defined(__linux__) || defined(_WIN32)
    if (!esp876::FlashReader::isAvailable()) return false;

    std::string path = video_path;
    if (path.empty()) {
        // The colour pin is the one that answers Extension Unit queries, and
        // findVideoNodes returns the pins in that order.
        std::vector<std::string> nodes;
        if (!esp876::findVideoNodes(std::string(), nodes) || nodes.empty()) return false;
        path = nodes.front();
    }

    std::vector<std::uint8_t> blk;
    if (!readCalibrationBlock(path, blk)) return false;

    // Slot 0's rectified frame, from the product's sheet when there is one.
    int rect_w = 0, rect_h = 0;
    if (const SpecSheet* sheet = specSheetOf(path)) specSlotFrame(*sheet, 0, rect_w, rect_h);

    StereoRectifyParams p;
    if (!decodeStereoCalibrationFromFlashBlock(blk, p, rect_w, rect_h)) return false;
    out = p;
    return true;
#else
    (void)video_path; (void)out;
    return false;
#endif
}

} // namespace cndcam
