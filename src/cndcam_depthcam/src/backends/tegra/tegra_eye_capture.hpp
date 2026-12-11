// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// tegra_eye_capture.hpp - one eye of the GMSL camera: the capture, and the
// sensor state each frame was shot at.
//
// The capture (TegraV4l2Capture) only dequeues and requeues buffers and drives
// the sensor's controls. This class adds what the Nexell SW ISP needs to know
// about each frame it is handed:
//   * the buffer to read -- its dma_buf when the capture exported one, so the
//     ISP reads it in place, else the mapping,
//   * the gain and balance it was shot at: a write to either is held back
//     until the frame that shows it (setSensorApplyLatency(), libcamera's
//     DelayedControls), so the ISP's noise model and black switch with the
//     sensor rather than ahead of it,
//   * a copy of the mosaic, when asked, and YUV input converted on the CPU,
//     which needs no ISP.
#pragma once

#include "cndcam/depth_capabilities.hpp"   // ControlRange
#include "cndcam/types.hpp"
#include "nexell/swisp/types.hpp"
#include "tegra_v4l2_capture.hpp"

#include <opencv2/core.hpp>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace cndcam {

// One held buffer, ready for the ISP.
struct TegraEyeInput {
    nexell::swisp::Buffer raw;           // The mosaic: DmaBuf, or Host when not exported.
    nexell::swisp::SensorState sensor;   // What it was shot at.
    // A copy of the mosaic, CV_16UC1, when setWantRaw(true): the mapping goes
    // back to the driver once the ISP has read it.
    cv::Mat raw_copy;
    PixelFormat raw_format = PixelFormat::Unknown;
    uint64_t timestamp_ns = 0;
    uint32_t sequence = 0;
    bool monotonic_timestamp = false;
    int dropped = 0;                     // TegraV4l2Held::dropped.
    uint64_t wait_started_ns = 0;
    uint64_t dequeued_ns = 0;
};

class TegraEyeCapture {
public:
    using SensorControl = TegraV4l2Capture::SensorControl;

    TegraEyeCapture();
    ~TegraEyeCapture();
    TegraEyeCapture(const TegraEyeCapture&) = delete;
    TegraEyeCapture& operator=(const TegraEyeCapture&) = delete;

    // TegraV4l2Capture::open(), every buffer exported as a dma_buf.
    bool open(const std::string& path, int width, int height, int fps, int sensor_mode = -1,
              int warmup_frames = 2);
    bool start();
    void close();
    bool isOpen() const;

    // Raw Bayer input (the ISP's); false for YUV.
    bool isRaw() const { return capture_.rawFormat().valid; }
    int bits() const { return capture_.rawFormat().bits; }
    nexell::swisp::BayerPattern pattern() const;
    // Keep a copy of each frame's mosaic in TegraEyeInput::raw_copy.
    void setWantRaw(bool on) { want_raw_ = on; }
    bool wantRaw() const { return want_raw_; }

    // How many frames a sensor write takes to reach the picture. Left alone
    // (-1) a frame takes the gain from G_CTRL and the balance as last written
    // -- but G_CTRL answers with the value last written, which the sensor only
    // shows a couple of frames later. At 0 or more, a gain written through
    // setSensorControl() and a balance through setSensorBalance() are each
    // scheduled for the frame `frames` after the newest one dequeued, and
    // prepare() applies them when it reaches that frame's sequence. Writes
    // made before the first frame apply at once.
    void setSensorApplyLatency(int frames);

    // --- the sensor, through the capture ---
    bool setSensorBalance(int red, int blue);
    bool sensorBalance(int& red, int& blue);
    bool sensorSubdevControl(uint32_t id, int& value);
    bool setSensorSubdevControl(uint32_t id, int value);
    bool sensorControl(SensorControl which, int& value) const;
    bool sensorControlRange(SensorControl which, ControlRange& range) const;
    bool setSensorControl(SensorControl which, int value);
    bool sensorModeRange(int& min, int& max) const;
    bool sensorMode(int& mode) const;
    bool hasBoardTemperature() const { return capture_.hasBoardTemperature(); }
    int  boardTemperature(int& millicelsius) const { return capture_.boardTemperature(millicelsius); }

    // --- frames ---
    // dequeue(), then prepare() for the ISP and release() once it has read
    // the buffer -- not one line earlier: requeuing while the GPU still reads
    // lets the VI write the next frame into it. At most maxHeld() buffers may
    // be held at once.
    bool dequeue(TegraV4l2Held& held, int timeout_ms);
    bool prepare(const TegraV4l2Held& held, TegraEyeInput& in);
    void release(TegraV4l2Held& held);
    // YUV input: the held buffer converted on the CPU, BGR8 or GRAY8.
    bool convertYuv(const TegraV4l2Held& held, PixelFormat output, cv::Mat& out);
    // One frame dequeued and given back: proof the device delivers.
    bool probe(int timeout_ms);
    int  maxHeld() const;
    int  held() const;

    int width() const;
    int height() const;
    double actualFps() const;
    std::string pixelFormatName() const;
    const std::string& lastError() const;
    std::vector<MemoryItem> memoryUsage() const;

    TegraV4l2Capture& capture() { return capture_; }

private:
    // Sensor writes held back until the frame that shows them. The writers
    // are the 3A loops' and the panel's threads, the reader prepare()'s.
    struct Scheduled {
        enum class Kind { Gain, Balance } kind = Kind::Gain;
        uint32_t sequence = 0;   // First frame the write applies to.
        int a = 0, b = 0;        // Gain in a; or red, blue.
    };
    bool scheduling() const { return apply_latency_.load() >= 0; }
    bool scheduleWrite(Scheduled s);
    void applyNow(const Scheduled& s);
    void takeDue(uint32_t sequence);
    void flushSchedule();
    int frameGain() const;
    bool fail(const char* operation);
    void takeCaptureError();

    TegraV4l2Capture capture_;
    bool want_raw_ = false;

    std::atomic<int> apply_latency_{-1};          // -1: follow G_CTRL at once.
    std::atomic<bool> have_sequence_{false};      // A frame has been dequeued.
    std::atomic<uint32_t> newest_sequence_{0};    // Of the newest dequeued frame.
    std::mutex schedule_mutex_;
    std::vector<Scheduled> schedule_;
    std::atomic<int> frame_gain_{-1};
    std::atomic<int> frame_red_{256};
    std::atomic<int> frame_blue_{256};

    std::string error_;
    std::string capture_error_seen_;
};

} // namespace cndcam
