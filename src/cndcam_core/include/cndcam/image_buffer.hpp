// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include <cstdint>

namespace cndcam {

// Unify color and depth pixel formats in one enum so each buffer is self-describing.
// This avoids exposing OpenCV types in public headers and preserves ABI stability.
enum class PixelFormat : int {
    Unknown = 0,
    // --- color ---
    BGR8,    // 8bit x3, B,G,R
    RGB8,    // 8bit x3, R,G,B
    YUYV,    // 4:2:2 packed (YUV)
    NV12,    // 4:2:0 semi-planar
    GRAY8,   // 8bit x1
    // --- depth ---
    Z16,     // 16-bit unsigned raw units, converted to meters with depth_scale.
    DEPTH_F32, // 32bit float, meters
    // --- raw CFA, before any ISP ---
    //
    // One 16-bit container per photosite, the sample MSB-aligned inside it the
    // way the Tegra VI delivers it: 10-bit data saturates at 1023 << 6, not at
    // 1023. The name states the colour of the top-left pixel, which is the V4L2
    // fourcc convention and NOT OpenCV's -- OpenCV names the second and third
    // colours of the second row, one pixel over, so GBRG here is BayerGR to
    // cv::cvtColor. Getting that wrong swaps red and blue instead of failing.
    //
    // Appended at the end on purpose: these are new values an older consumer
    // never sees, so the enum stays ABI-compatible.
    BAYER_GRBG16,
    BAYER_RGGB16,
    BAYER_BGGR16,
    BAYER_GBRG16,
    DISPARITY_F32 // 32-bit float disparity in model output pixels
};

// Non-owning view of pixel memory.
// FrameMeta::holder manages the underlying memory lifetime.
struct ImageBuffer {
    const uint8_t* data   = nullptr; // Non-owning pointer to the first pixel.
    int            width  = 0;
    int            height = 0;
    int            stride = 0;        // Bytes per row (row pitch).
    PixelFormat    format = PixelFormat::Unknown;

    bool empty() const { return data == nullptr || width == 0 || height == 0; }
};

// Non-owning view of CUDA pitch-linear memory. The owning Frame/Rectifier keeps
// the allocation alive; core deliberately exposes no CUDA or OpenCV types.
struct CudaImageBuffer {
    const void* data = nullptr;
    int width = 0;
    int height = 0;
    int stride = 0;
    PixelFormat format = PixelFormat::Unknown;
    int device_id = 0;

    bool empty() const { return data == nullptr || width == 0 || height == 0; }
};

} // namespace cndcam
