// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// The capture pins on Windows: where Linux opens a /dev/video node, mmaps its
// buffers and polls it, this reads a stream of the device's Media Foundation
// source.
//
// Both pins are streams of one media source (see esp876_uvc_win.hpp), and a
// source is read through one source reader, so the two pins share a reader.
// It is asynchronous because a synchronous ReadSample has no timeout: a pin
// that is started and then delivers nothing -- what an over-budget mode does on
// a USB 2.0 link -- would block its caller forever, which is exactly what the
// Linux node's poll() bound exists to prevent. Each delivered frame is copied
// out of the source's buffer at once, so a caller that holds a frame never
// holds up the source's own small buffer pool.
#if defined(_WIN32)

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace cndcam {
namespace esp876 {
namespace win {

// One entry of a pin's format list. Only YUY2 (the label both pins use, with
// raw depth under it on the depth pin) and MJPG are listed.
struct PinFormat {
    int width = 0, height = 0;
    int fps = 0;
    bool mjpeg = false;
};

// What a pin offers, read from the device; empty when it cannot be opened.
std::vector<PinFormat> listFormats(const std::string& node_path);

class CapturePin {
public:
    CapturePin();
    ~CapturePin();
    CapturePin(const CapturePin&) = delete;
    CapturePin& operator=(const CapturePin&) = delete;

    // Commits the format. The size must be offered exactly; the rate is the
    // one asked for when offered, otherwise the nearest the size has, and
    // fps() says which.
    bool open(const std::string& node_path, int width, int height, int fps, bool mjpeg);
    bool streamOn();
    // Waits up to `timeout_ms` for a frame. Returns a slot to requeue, or -1
    // on timeout (`*timed_out` set) or on a stream error. The data stays valid
    // until the slot is requeued or the pin is closed. `timestamp_ns` is the
    // source's sample time.
    int dequeue(int timeout_ms, const std::uint8_t*& data, std::size_t& bytes,
                std::uint64_t* timestamp_ns, bool* timed_out);
    void requeue(int slot);
    void close();

    bool isOpen() const;
    // The HRESULT that ended this pin's delivery while streaming (an unplug, or
    // another error Media Foundation does not recover from); 0 while it runs.
    long streamError() const;
    int width() const;
    int height() const;
    int fps() const;
    bool isMjpeg() const;

    struct Impl;

private:
    std::unique_ptr<Impl> impl_;
};

}  // namespace win
}  // namespace esp876
}  // namespace cndcam

#endif  // _WIN32
