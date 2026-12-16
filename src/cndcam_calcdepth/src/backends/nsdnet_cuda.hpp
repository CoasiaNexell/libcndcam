// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// CUDA kernels for the NSDNet backend's zero-copy path, so a rectified frame
// reaches the viewer without the CPU touching a pixel.
//
// The CPU path spends, measured on an Orin at 960x540, 0.49 ms converting,
// 4.69 ms packing the input tensor and 5.57 ms turning disparity into metric
// depth -- 10.75 ms of a 40.44 ms frame. The engine itself is 21.0 ms of that
// and is a floor, so this is the part worth moving to the GPU.
//
// Deliberately free of CUDA types: the backend
// translation unit then needs no CUDA headers and stays compilable on a host
// without a CUDA toolkit. `stream` is a cudaStream_t passed as void*.
#include <cstddef>
#include <cstdint>

namespace cndcam {
namespace detail {

// Write one rectified 8-bit 3-channel image into an NCHW float32 tensor slot,
// normalized exactly as nsdnet::packOneImage() does on the CPU: value/255, then
// optional (v - mean) / std. The letterbox remainder gets normalize(0), which
// only differs from 0 once mean/std is enabled.
//
// `dst` is the base of one engine input tensor, sized 3 * tensor_h * tensor_w.
// `dst_channel_base` selects the first model channel (3 for the right image of a
// channel-concat engine) and `x_offset` the column offset inside each plane
// (per_image_w for the right image of a side-by-side engine). `content_w/h` is
// the sub-region carrying pixels; the source must already be that size.
//
// `swap_rb` maps model channel c onto source channel (2 - c) instead of c. Pass
// (model wants RGB) != (source is RGB).
bool launchNsdnetPackKernel(const void* src, std::size_t src_pitch,
                            int content_w, int content_h,
                            float* dst, int tensor_h, int tensor_w,
                            int dst_channel_base, int x_offset, int per_image_w,
                            bool swap_rb, bool mean_std_en,
                            const float mean[3], const float stddev[3],
                            void* stream);

// Zero the box and low-confidence pixels before any disparity or depth consumer.
bool launchNsdnetConfidenceMask(float* disparity, const float* confidence, int stride,
                                int width, int height, int box_right, float threshold, void* stream);

// Turn a dense float32 disparity map into Z16 millimetre depth plus a binary
// confidence, mirroring the backend's disparityToDepth(): Z = fxb_mm / d, with
// anything non-positive or past the uint16 range marked invalid (0).
// `disparity` is the engine output buffer, contiguous with no row padding.
//
// fxb_mm is a double and the division is done in double, deliberately. The host
// path divides in double and truncates, and fx*baseline*1000 is not exactly
// representable -- a baseline of 0.06 m gives 57599.999999999996, not 57600 --
// so narrowing it to float rounds the deficit away and flips the truncation on
// every pixel that lands near an integer. That was 20% of them. The cost is one
// double division per pixel, which measures as noise next to the engine.
bool launchNsdnetDepthKernel(const float* disparity, int disp_w, int disp_h,
                             uint16_t* depth, std::size_t depth_pitch,
                             uint8_t* confidence, std::size_t confidence_pitch,
                             int width, int height, double fxb_mm, void* stream,
                             double dd_model_px = 0.0);

} // namespace detail
} // namespace cndcam
