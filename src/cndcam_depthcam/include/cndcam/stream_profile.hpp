// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/export.hpp"
#include <cstdint>
#include <string>
#include <string_view>

namespace cndcam {

enum class StreamType : int {
    Any = 0,
    Color,
    Depth,
    Left,
    Right,
    Infrared
};

inline std::string_view toString(StreamType type) {
    switch (type) {
    case StreamType::Any:      return "Any";
    case StreamType::Color:    return "Color";
    case StreamType::Depth:    return "Depth";
    case StreamType::Left:     return "Left";
    case StreamType::Right:    return "Right";
    case StreamType::Infrared: return "Infrared";
    }
    return "Unknown";
}

enum class StreamFormat : int {
    Any = 0,
    Z16,        // 16-bit linear depth (typically in millimeters)
    RGB8,       // 24-bit RGB
    BGR8,       // 24-bit BGR
    YUYV,       // YUV 4:2:2 packed
    GRAY8,      // 8-bit grayscale
    DISP32F     // 32-bit float disparity
};

inline std::string_view toString(StreamFormat format) {
    switch (format) {
    case StreamFormat::Any:     return "Any";
    case StreamFormat::Z16:     return "Z16";
    case StreamFormat::RGB8:    return "RGB8";
    case StreamFormat::BGR8:    return "BGR8";
    case StreamFormat::YUYV:    return "YUYV";
    case StreamFormat::GRAY8:   return "GRAY8";
    case StreamFormat::DISP32F: return "DISP32F";
    }
    return "Unknown";
}

// StreamProfile describes one supported video/depth streaming configuration.
struct StreamProfile {
    StreamType   type = StreamType::Any;
    StreamFormat format = StreamFormat::Any;
    int          width = 0;
    int          height = 0;
    int          fps = 0;
    int          index = 0;

    bool matches(const StreamProfile& other) const {
        if (other.type != StreamType::Any && type != other.type) return false;
        if (other.format != StreamFormat::Any && format != other.format) return false;
        if (other.width > 0 && width != other.width) return false;
        if (other.height > 0 && height != other.height) return false;
        if (other.fps > 0 && fps != other.fps) return false;
        return true;
    }
};

} // namespace cndcam
