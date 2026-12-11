// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// tegra_v4l2_capture.hpp - V4L2 MMAP capture for the Tegra VI, direct rather
// than through OpenCV or GStreamer. Capture only: buffers, timestamps and the
// sensor's controls. It knows nothing of an ISP -- whoever converts the frames
// (TegraEyeCapture, for the Nexell SW ISP, or any other program) dequeues a
// buffer here, reads it in place, and gives it back.
//
// Self-contained: Linux and the C++ standard library only, so it can be
// compiled straight into another program (tegra_v4l2_capture.cpp beside it).
//
// The buffer dance itself -- REQBUFS, QUERYBUF, mmap, QBUF, DQBUF, poll -- is
// the kernel's and would read the same on any SoC. Almost nothing else here
// would. The sensor_mode control comes from tegra-v4l2-camera.h; the raw
// samples arrive MSB-aligned with the low bits filled in by the VI; the buffer
// timestamps sit on the VI's own clock; the first frame of every stream comes
// back flagged in error; the sensor's subdev has to be found behind a node the
// VI names "vi-output, <sensor>".
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace cndcam {

// What a raw Bayer fourcc implies. The fourcc already carries the sample depth
// and the CFA phase, so a consumer that changes format does not also have to
// remember a shift and a white level to match.
//
// The white level is the part worth spelling out: the Tegra VI delivers the
// sample MSB-aligned inside its 16-bit container, so 10-bit saturates at
// 1023 << 6 = 65472, not at 1023.
struct TegraRawFormat {
    enum class Cfa { RGGB, GRBG, GBRG, BGGR };
    bool  valid = false;        // False for YUV formats.
    int   bits = 0;             // Sample depth; the container is 16 bits either way.
    float white_level = 0.0f;   // Raw value at which output saturates.
    Cfa   cfa = Cfa::GRBG;      // Colour of the top-left pixel.
};

// A control's advertised range, as VIDIOC_QUERY_EXT_CTRL reports it.
struct TegraControlRange {
    int64_t min = 0, max = 0, step = 1, def = 0;
};

// A buffer the caller has dequeued and still holds.
//
// The driver cannot refill it until it comes back, and a GPU consumer reads
// the dma_buf in place, so holding one is what lets a frame wait between
// stages without being copied out. Whoever takes one must release() it;
// dropping it on the floor loses a buffer for the session.
//
// `index` is -1 when nothing is held. Everything else is what pairing needs --
// the timestamp above all -- and is known at dequeue time, before a pixel has
// been looked at.
struct TegraV4l2Held {
    int      index = -1;
    uint64_t timestamp_ns = 0;
    uint32_t sequence = 0;
    bool     monotonic_timestamp = false;
    // Frames the dequeue threw away to reach this one (warm-up, error flags,
    // the drain to the newest). They still happened: a control loop waiting
    // for a commit to reach the sensor has to count them.
    int      dropped = 0;
    // steady_clock nanoseconds (CLOCK_MONOTONIC). Not comparable with
    // timestamp_ns: the VI stamps buffers on its own clock, measured 27.8 s
    // ahead of CLOCK_MONOTONIC on a Jetson Orin despite the monotonic flag.
    uint64_t wait_started_ns = 0;   // dequeue() called.
    uint64_t dequeued_ns = 0;
    bool valid() const { return index >= 0; }
};

// One capture buffer: its mapping, and its dma_buf when exported.
struct TegraV4l2Buffer {
    const void* data = nullptr;
    size_t      size = 0;
    int         dmabuf_fd = -1;   // open(..., export_dmabuf); -1 otherwise.
};

// The sensor mode a node is currently in, without opening it for capture.
//
// Needed before a format is negotiated, not after: on Tegra the mode fixes the
// readout geometry, and asking VIDIOC_S_FMT for anything else gets a size the
// driver substitutes rather than an error. False when the node has no such
// control (a UVC camera).
bool probeSensorMode(const std::string& path, int& mode);

// One sensor mode as the driver lists it.
struct TegraSensorModeInfo {
    int index = -1;          // The sensor_mode value.
    int width = 0;
    int height = 0;
    std::vector<int> fps;    // Ascending.
};

// The sensor modes a node offers, read from its driver (VIDIOC_ENUM_FRAMESIZES
// and VIDIOC_ENUM_FRAMEINTERVALS on its first format) without opening it for
// capture. The frame-size order is taken as the sensor_mode index; the s5k3lu
// driver lists its modes in that order. Empty when the node does not open,
// has no sensor_mode control (a UVC camera takes its size from S_FMT, not a
// mode) or lists a size that is not discrete.
std::vector<TegraSensorModeInfo> querySensorModes(const std::string& path);

class TegraV4l2Capture {
public:
    TegraV4l2Capture();
    ~TegraV4l2Capture();
    TegraV4l2Capture(const TegraV4l2Capture&) = delete;
    TegraV4l2Capture& operator=(const TegraV4l2Capture&) = delete;

    // Opens the node, sets the sensor mode, negotiates a format (UYVY, YUYV,
    // then 10/12/16-bit Bayer, from what the device advertises) and queues the
    // buffers. Does not start streaming.
    //
    // `sensor_mode` is the driver's mode index, or -1 to leave it alone. Tegra
    // VI sensors need it set before VIDIOC_S_FMT: the format ioctl reports
    // success and then hands back the mode's own resolution.
    //
    // `warmup_frames` is how many frames dequeue() throws away after
    // STREAMON. The VI flags the first frame of every stream, and about half
    // the time that frame is also shifted down by one line -- with a Bayer
    // period of 2 a one-line shift inverts the CFA phase and the picture comes
    // out magenta. Two is enough; the driver's own error flag is honoured
    // whatever this is set to.
    //
    // `export_dmabuf` exports every buffer as a dma_buf (VIDIOC_EXPBUF,
    // read-write) for a consumer that imports it, for a raw Bayer format
    // only; buffer(i).dmabuf_fd stays -1 where it fails.
    bool open(const std::string& path, int width, int height, int fps, int sensor_mode = -1,
              int warmup_frames = 2, bool export_dmabuf = false);
    bool start();
    // VIDIOC_STREAMOFF, buffers kept. close() calls it.
    void stop();
    void close();
    bool isOpen() const;   // Open and streaming.

    // Returns the newest frame the driver has ready, not the oldest queued
    // one, and skips frames the driver flagged or the warm-up covers. Buffers
    // dropped on the way are requeued untouched. At most maxHeld() buffers may
    // be held at once: the driver needs the rest to keep streaming, and asking
    // past that fails rather than starving it. dequeue() and release() may be
    // called from different threads.
    bool dequeue(TegraV4l2Held& held, int timeout_ms);
    void release(TegraV4l2Held& held);
    int  maxHeld() const;
    int  held() const;
    // The mapping of buffer `index` (TegraV4l2Held::index), valid until close().
    TegraV4l2Buffer buffer(int index) const;
    int  bufferCount() const;

    // What VIDIOC_S_FMT actually settled on, which is not always what was
    // asked for. Zero before open().
    int width() const;
    int height() const;
    int bytesPerLine() const;
    uint32_t pixelFormat() const;        // The fourcc.
    const TegraRawFormat& rawFormat() const;
    double actualFps() const;
    // For a person to read: "GRBG 10-bit" for raw Bayer, the four letters
    // otherwise. Empty before open().
    std::string pixelFormatName() const;

    // Sensor exposure/gain, in the driver's own units, on the video node. The
    // range comes from the device rather than from a table. The first write
    // turns override_enable on (without it the sensor keeps the mode's
    // values); close() turns it off again.
    enum class SensorControl { Gain, ExposureUs };
    bool sensorControl(SensorControl which, int& value) const;
    bool sensorControlRange(SensorControl which, TegraControlRange& range) const;
    bool setSensorControl(SensorControl which, int value);
    // The Tegra sensor_mode control: the range the device tree defines (false
    // when absent -- a UVC camera), and the mode the driver is actually in,
    // read back after open().
    bool sensorModeRange(int& min, int& max) const;
    bool sensorMode(int& mode) const;

    // The camera board's temperature sensor, the camera_board_temperature
    // control. hasBoardTemperature(): whether this node has the control (an
    // ES board has none; on a CS board one node has it). boardTemperature():
    // the reading in milli-degrees Celsius and 0, or the read's errno -- EINVAL no
    // such control, ENODEV the link is down, EIO the sensor did not answer,
    // ERANGE a reading outside -55..125 C.
    bool hasBoardTemperature() const;
    int  boardTemperature(int& millicelsius) const;

    // The sensor's subdev, which the VI names: the per-colour digital gain
    // (red/blue balance, x256 codes) and any other control by V4L2 id. False
    // when there is no such subdev or control. Not synchronised with frames.
    bool setSensorBalance(int red, int blue);
    bool sensorBalance(int& red, int& blue);
    bool sensorSubdevControl(uint32_t id, int& value);
    bool setSensorSubdevControl(uint32_t id, int value);

    const std::string& lastError() const;
    // The mapped buffers' total size and count.
    size_t bufferBytes() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cndcam
