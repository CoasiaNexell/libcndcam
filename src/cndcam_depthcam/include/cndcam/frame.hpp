// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/export.hpp"
#include "cndcam/image_buffer.hpp"
#include "cndcam/stream_profile.hpp"
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace cndcam {

// High-level StreamFrame class encapsulating an individual stream's image buffer and metadata.
class StreamFrame {
public:
    StreamFrame() = default;

    // `holder` owns the pixel memory `buffer` points into (Frame::holder). Keep it
    // with the frame: a queued or user-held frame must not dangle when the camera
    // moves on to the next one.
    StreamFrame(StreamProfile profile, ImageBuffer buffer, uint64_t frame_number = 0, uint64_t timestamp_us = 0,
                std::shared_ptr<void> holder = nullptr)
        : profile_(profile), buffer_(std::move(buffer)), frame_number_(frame_number),
          timestamp_us_(timestamp_us), holder_(std::move(holder)) {}

    bool isValid() const { return !buffer_.empty(); }
    explicit operator bool() const { return isValid(); }

    StreamType type() const { return profile_.type; }
    StreamFormat format() const { return profile_.format; }
    int width() const { return buffer_.width; }
    int height() const { return buffer_.height; }
    int strideBytes() const { return buffer_.stride; }
    size_t sizeBytes() const { return static_cast<size_t>(buffer_.stride * buffer_.height); }

    const uint8_t* data() const { return buffer_.data; }

    uint64_t frameNumber() const { return frame_number_; }
    uint64_t timestampUs() const { return timestamp_us_; }
    const StreamProfile& profile() const { return profile_; }
    const ImageBuffer& buffer() const { return buffer_; }

private:
    StreamProfile profile_;
    ImageBuffer   buffer_;
    uint64_t      frame_number_ = 0;
    uint64_t      timestamp_us_ = 0;
    std::shared_ptr<void> holder_;   // Keeps buffer_'s memory alive.
};

// Specialized DepthFrame providing convenient depth query methods.
class DepthFrame : public StreamFrame {
public:
    DepthFrame() = default;
    DepthFrame(StreamFrame frame) : StreamFrame(std::move(frame)) {}

    // Get distance at (x, y) in meters.
    float getDistance(int x, int y) const {
        if (!isValid() || x < 0 || x >= width() || y < 0 || y >= height()) {
            return 0.0f;
        }
        if (format() == StreamFormat::Z16) {
            const uint16_t* ptr = reinterpret_cast<const uint16_t*>(data() + y * strideBytes());
            return ptr[x] * 0.001f; // millimeters to meters
        }
        return 0.0f;
    }
};

// Specialized VideoFrame for color / infrared images.
class VideoFrame : public StreamFrame {
public:
    VideoFrame() = default;
    VideoFrame(StreamFrame frame) : StreamFrame(std::move(frame)) {}

    int bytesPerPixel() const {
        switch (format()) {
        case StreamFormat::RGB8:
        case StreamFormat::BGR8:  return 3;
        case StreamFormat::YUYV:  return 2;
        case StreamFormat::GRAY8: return 1;
        default: return 1;
        }
    }
};

// Container for synchronized multi-stream frames (e.g. Color + Depth).
class FrameSet {
public:
    FrameSet() = default;

    void addFrame(StreamFrame frame) {
        frames_.push_back(std::move(frame));
    }

    bool empty() const { return frames_.empty(); }
    size_t size() const { return frames_.size(); }

    StreamFrame getFrame(StreamType type) const {
        for (const auto& f : frames_) {
            if (f.type() == type) return f;
        }
        return StreamFrame();
    }

    DepthFrame getDepthFrame() const {
        StreamFrame f = getFrame(StreamType::Depth);
        return DepthFrame(std::move(f));
    }

    VideoFrame getColorFrame() const {
        StreamFrame f = getFrame(StreamType::Color);
        return VideoFrame(std::move(f));
    }

    bool hasDepth() const { return getFrame(StreamType::Depth).isValid(); }
    bool hasColor() const { return getFrame(StreamType::Color).isValid(); }

    const std::vector<StreamFrame>& frames() const { return frames_; }

private:
    std::vector<StreamFrame> frames_;
};

} // namespace cndcam
