// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "tegra_eye_capture.hpp"

#include <opencv2/imgproc.hpp>

#include <linux/videodev2.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>

namespace cndcam {
namespace {

// The CFA phase as a public pixel format, so a consumer handed a raw plane
// knows which colour sits at (0,0) without being told separately.
PixelFormat rawPixelFormat(TegraRawFormat::Cfa cfa) {
    switch (cfa) {
    case TegraRawFormat::Cfa::RGGB: return PixelFormat::BAYER_RGGB16;
    case TegraRawFormat::Cfa::GRBG: return PixelFormat::BAYER_GRBG16;
    case TegraRawFormat::Cfa::GBRG: return PixelFormat::BAYER_GBRG16;
    case TegraRawFormat::Cfa::BGGR: return PixelFormat::BAYER_BGGR16;
    }
    return PixelFormat::Unknown;
}

} // namespace

TegraEyeCapture::TegraEyeCapture() = default;
TegraEyeCapture::~TegraEyeCapture() { close(); }

bool TegraEyeCapture::fail(const char* operation) {
    error_ = std::string(operation) + ": " + std::strerror(errno);
    return false;
}

// The capture keeps its own last error; bring a new one over, so lastError()
// is the latest of either.
void TegraEyeCapture::takeCaptureError() {
    const std::string& e = capture_.lastError();
    if (e != capture_error_seen_) {
        capture_error_seen_ = e;
        error_ = e;
    }
}

bool TegraEyeCapture::open(const std::string& path, int width, int height, int fps,
                           int sensor_mode, int warmup_frames) {
    close();
    error_.clear();
    // Every buffer exported as a dma_buf, for the ISP to read in place.
    if (!capture_.open(path, width, height, fps, sensor_mode, warmup_frames, true)) {
        takeCaptureError();
        return false;
    }
    // What the first frames are shot at, until a write moves it.
    int gain = -1;
    if (!capture_.sensorControl(SensorControl::Gain, gain)) gain = -1;
    frame_gain_ = gain;
    int red = 256, blue = 256;
    if (!capture_.sensorBalance(red, blue)) red = blue = 256;
    frame_red_ = red;
    frame_blue_ = blue;
    int exported = 0;
    for (int i = 0; i < capture_.bufferCount(); ++i)
        if (capture_.buffer(i).dmabuf_fd >= 0) ++exported;
    std::fprintf(stderr, "[TegraEyeCapture] %s: %d of %d buffers exported as dma_buf\n",
                 path.c_str(), exported, capture_.bufferCount());
    return true;
}

bool TegraEyeCapture::start() {
    if (capture_.isOpen()) return true;
    if (!capture_.start()) {
        takeCaptureError();
        return false;
    }
    flushSchedule();
    return true;
}

void TegraEyeCapture::close() {
    capture_.stop();
    capture_.close();
}

bool TegraEyeCapture::isOpen() const { return capture_.isOpen(); }

nexell::swisp::BayerPattern TegraEyeCapture::pattern() const {
    switch (capture_.rawFormat().cfa) {
    case TegraRawFormat::Cfa::RGGB: return nexell::swisp::BayerPattern::Rggb;
    case TegraRawFormat::Cfa::GRBG: return nexell::swisp::BayerPattern::Grbg;
    case TegraRawFormat::Cfa::GBRG: return nexell::swisp::BayerPattern::Gbrg;
    case TegraRawFormat::Cfa::BGGR: return nexell::swisp::BayerPattern::Bggr;
    }
    return nexell::swisp::BayerPattern::Grbg;
}

// --------------------------------------------------------------- schedule --

bool TegraEyeCapture::scheduleWrite(Scheduled s) {
    if (!scheduling() || !have_sequence_.load()) return false;
    s.sequence = newest_sequence_.load() + static_cast<uint32_t>(apply_latency_.load());
    std::lock_guard<std::mutex> lock(schedule_mutex_);
    schedule_.push_back(s);
    return true;
}

void TegraEyeCapture::applyNow(const Scheduled& s) {
    switch (s.kind) {
    case Scheduled::Kind::Gain:
        frame_gain_ = s.a;
        break;
    case Scheduled::Kind::Balance:
        frame_red_ = s.a;
        frame_blue_ = s.b;
        break;
    }
}

// Everything due by `sequence`, in the order written. The sequence wraps, so
// due is a signed difference rather than a comparison.
void TegraEyeCapture::takeDue(uint32_t sequence) {
    std::lock_guard<std::mutex> lock(schedule_mutex_);
    size_t kept = 0;
    for (size_t i = 0; i < schedule_.size(); ++i) {
        if (static_cast<int32_t>(sequence - schedule_[i].sequence) >= 0) {
            applyNow(schedule_[i]);
        } else {
            schedule_[kept++] = schedule_[i];
        }
    }
    schedule_.resize(kept);
}

// A new stream numbers its frames from zero again, and what was waiting for
// the old numbering would wait for the wrong frame.
void TegraEyeCapture::flushSchedule() {
    std::lock_guard<std::mutex> lock(schedule_mutex_);
    for (const Scheduled& s : schedule_) applyNow(s);
    schedule_.clear();
    have_sequence_ = false;
}

void TegraEyeCapture::setSensorApplyLatency(int frames) {
    apply_latency_ = frames < 0 ? -1 : frames;
    // Back to following G_CTRL: nothing may stay held for a frame that will
    // no longer look for it.
    if (frames < 0) {
        const bool had = have_sequence_.load();
        flushSchedule();
        have_sequence_ = had;
    }
}

// The gain the frame being prepared was shot at. G_CTRL is answered from the
// V4L2 core's own copy, which is the value last written, ahead of the sensor;
// scheduled, the gain is the one this frame was shot at instead.
int TegraEyeCapture::frameGain() const {
    if (scheduling() && frame_gain_ >= 0) return frame_gain_;
    int gain = 0;
    return capture_.sensorControl(SensorControl::Gain, gain) ? gain : -1;
}

// ----------------------------------------------------------------- frames --

int TegraEyeCapture::maxHeld() const { return capture_.maxHeld(); }
int TegraEyeCapture::held() const { return capture_.held(); }

bool TegraEyeCapture::dequeue(TegraV4l2Held& held, int timeout_ms) {
    if (!capture_.dequeue(held, timeout_ms)) {
        takeCaptureError();
        return false;
    }
    newest_sequence_ = held.sequence;
    have_sequence_ = true;
    return true;
}

void TegraEyeCapture::release(TegraV4l2Held& held) {
    capture_.release(held);
    takeCaptureError();
}

bool TegraEyeCapture::probe(int timeout_ms) {
    TegraV4l2Held held;
    if (!dequeue(held, timeout_ms)) return false;
    release(held);
    return true;
}

bool TegraEyeCapture::prepare(const TegraV4l2Held& held, TegraEyeInput& in) {
    if (!capture_.isOpen() || !held.valid() || held.index >= capture_.bufferCount()) return false;
    // Writes scheduled for this frame or earlier take effect now.
    if (scheduling()) takeDue(held.sequence);

    in.timestamp_ns = held.timestamp_ns;
    in.sequence = held.sequence;
    in.monotonic_timestamp = held.monotonic_timestamp;
    in.dropped = held.dropped;
    in.wait_started_ns = held.wait_started_ns;
    in.dequeued_ns = held.dequeued_ns;

    const TegraV4l2Buffer buffer = capture_.buffer(held.index);
    const size_t pitch = static_cast<size_t>(capture_.bytesPerLine());
    const TegraRawFormat& raw = capture_.rawFormat();
    if (buffer.dmabuf_fd >= 0) {
        in.raw = nexell::swisp::Buffer::fromDmaBuf(buffer.dmabuf_fd, capture_.width(),
                                                   capture_.height(), pitch);
    } else {
        in.raw = nexell::swisp::Buffer::fromHost(buffer.data, capture_.width(), capture_.height(),
                                                 pitch);
    }
    in.sensor.gain = frameGain();
    in.sensor.red_balance = frame_red_;
    in.sensor.blue_balance = frame_blue_;
    int exposure = 0;
    in.sensor.exposure_us = capture_.sensorControl(SensorControl::ExposureUs, exposure) ? exposure : 0;

    // Take the mosaic before anything touches it, and copy rather than wrap:
    // the mapping goes back to the driver once the ISP has read it.
    if (want_raw_ && raw.valid) {
        const cv::Mat mosaic(capture_.height(), capture_.width(), CV_16UC1,
                             const_cast<void*>(buffer.data), pitch);
        mosaic.copyTo(in.raw_copy);
        in.raw_format = rawPixelFormat(raw.cfa);
    } else {
        in.raw_copy.release();
        in.raw_format = PixelFormat::Unknown;
    }
    return true;
}

bool TegraEyeCapture::convertYuv(const TegraV4l2Held& held, PixelFormat output, cv::Mat& out) {
    if (!capture_.isOpen() || !held.valid() || capture_.rawFormat().valid) return false;
    const TegraV4l2Buffer buffer = capture_.buffer(held.index);
    cv::Mat yuv(capture_.height(), capture_.width(), CV_8UC2, const_cast<void*>(buffer.data),
                static_cast<size_t>(capture_.bytesPerLine()));
    const int code = capture_.pixelFormat() == V4L2_PIX_FMT_UYVY
                         ? (output == PixelFormat::GRAY8 ? cv::COLOR_YUV2GRAY_UYVY
                                                         : cv::COLOR_YUV2BGR_UYVY)
                         : (output == PixelFormat::GRAY8 ? cv::COLOR_YUV2GRAY_YUYV
                                                         : cv::COLOR_YUV2BGR_YUYV);
    cv::cvtColor(yuv, out, code);
    return true;
}

// ----------------------------------------------------------------- sensor --

bool TegraEyeCapture::setSensorBalance(int red, int blue) {
    if (!capture_.setSensorBalance(red, blue)) return false;
    Scheduled s{};
    s.kind = Scheduled::Kind::Balance;
    s.a = red;
    s.b = blue;
    if (!scheduleWrite(s)) applyNow(s);
    return true;
}

bool TegraEyeCapture::sensorBalance(int& red, int& blue) { return capture_.sensorBalance(red, blue); }

bool TegraEyeCapture::sensorSubdevControl(uint32_t id, int& value) {
    return capture_.sensorSubdevControl(id, value);
}

bool TegraEyeCapture::setSensorSubdevControl(uint32_t id, int value) {
    return capture_.setSensorSubdevControl(id, value);
}

bool TegraEyeCapture::sensorControl(SensorControl which, int& value) const {
    return capture_.sensorControl(which, value);
}

bool TegraEyeCapture::sensorControlRange(SensorControl which, ControlRange& range) const {
    TegraControlRange r;
    if (!capture_.sensorControlRange(which, r)) return false;
    range.min = static_cast<float>(r.min);
    range.max = static_cast<float>(r.max);
    range.step = static_cast<float>(r.step);
    range.def = static_cast<float>(r.def);
    return true;
}

bool TegraEyeCapture::setSensorControl(SensorControl which, int value) {
    if (!capture_.setSensorControl(which, value)) return false;
    // Only the gain moves the ISP; exposure time changes no model.
    if (which == SensorControl::Gain) {
        Scheduled s{};
        s.kind = Scheduled::Kind::Gain;
        s.a = value;
        if (!scheduleWrite(s)) frame_gain_ = value;
    }
    return true;
}

bool TegraEyeCapture::sensorModeRange(int& min, int& max) const {
    return capture_.sensorModeRange(min, max);
}

bool TegraEyeCapture::sensorMode(int& mode) const { return capture_.sensorMode(mode); }

// ------------------------------------------------------------------ state --

int TegraEyeCapture::width() const { return capture_.width(); }
int TegraEyeCapture::height() const { return capture_.height(); }
double TegraEyeCapture::actualFps() const { return capture_.actualFps(); }
std::string TegraEyeCapture::pixelFormatName() const { return capture_.pixelFormatName(); }
const std::string& TegraEyeCapture::lastError() const { return error_; }

std::vector<MemoryItem> TegraEyeCapture::memoryUsage() const {
    std::vector<MemoryItem> out;
    const size_t bytes = capture_.bufferBytes();
    if (bytes > 0) out.push_back({"capture buffers (V4L2)", bytes, capture_.bufferCount(), false});
    return out;
}

} // namespace cndcam
