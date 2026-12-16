// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "nsdnet_cuda.hpp"

#include <cuda_runtime.h>

namespace cndcam {
namespace detail {
namespace {

// One thread per destination pixel, writing all three planes. Reading the source
// pixel once for three channel writes is why this is not three separate passes.
__global__ void packKernel(const uchar3* __restrict__ src, std::size_t src_pitch,
                           int content_w, int content_h,
                           float* __restrict__ dst, int tensor_h, int tensor_w,
                           int dst_channel_base, int x_offset, int per_image_w,
                           bool swap_rb, bool mean_std_en,
                           float mean0, float mean1, float mean2,
                           float inv_std0, float inv_std1, float inv_std2) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= per_image_w || y >= tensor_h) return;

    const std::size_t plane = static_cast<std::size_t>(tensor_h) *
                              static_cast<std::size_t>(tensor_w);
    const std::size_t offset = static_cast<std::size_t>(y) *
                                   static_cast<std::size_t>(tensor_w) +
                               static_cast<std::size_t>(x + x_offset);

    const float mean[3] = {mean0, mean1, mean2};
    const float inv_std[3] = {inv_std0, inv_std1, inv_std2};

    // Outside the content region the reference pads the pixel buffer with zeros
    // and normalizes afterwards, so the pad value is normalize(0), not 0.
    if (x >= content_w || y >= content_h) {
        for (int c = 0; c < 3; ++c) {
            const float pad = mean_std_en ? ((0.0f - mean[c]) * inv_std[c]) : 0.0f;
            dst[(dst_channel_base + c) * plane + offset] = pad;
        }
        return;
    }

    const uchar3 pixel = *reinterpret_cast<const uchar3*>(
        reinterpret_cast<const uint8_t*>(src) +
        static_cast<std::size_t>(y) * src_pitch +
        static_cast<std::size_t>(x) * sizeof(uchar3));
    const float ch[3] = {static_cast<float>(pixel.x),
                         static_cast<float>(pixel.y),
                         static_cast<float>(pixel.z)};

    for (int c = 0; c < 3; ++c) {
        const int src_c = swap_rb ? (2 - c) : c;
        float v = ch[src_c] * (1.0f / 255.0f);
        if (mean_std_en) v = (v - mean[c]) * inv_std[c];
        dst[(dst_channel_base + c) * plane + offset] = v;
    }
}

__global__ void confidenceMaskKernel(float* disparity, const float* confidence, int stride,
                                     int width, int height, int box_right, float threshold) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= width || y >= height) return;
    const std::size_t i = static_cast<std::size_t>(y) * stride + x;
    if (x <= box_right) {
        disparity[i] = 0.0f;
    } else if (threshold > 0) {
        const float value = confidence[i];
        if (isfinite(value) && value < threshold) disparity[i] = 0.0f;
    }
}

__global__ void depthKernel(const float* __restrict__ disparity, int disp_w,
                            uint16_t* __restrict__ depth, std::size_t depth_pitch,
                            uint8_t* __restrict__ confidence,
                            std::size_t confidence_pitch,
                            int width, int height, double fxb_mm, double dd_model_px) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= width || y >= height) return;

    const double raw_d = disparity[static_cast<std::size_t>(y) *
                                       static_cast<std::size_t>(disp_w) +
                                   static_cast<std::size_t>(x)];
    // Double, to match the host path's arithmetic exactly -- see the header.
    const double d = raw_d > 0.0 ? (raw_d - dd_model_px) : 0.0;
    const double z = d > 0.0 ? fxb_mm / d : 0.0;
    const bool valid = z > 0.0 && z < 65535.0;

    auto* zrow = reinterpret_cast<uint16_t*>(
        reinterpret_cast<uint8_t*>(depth) + static_cast<std::size_t>(y) * depth_pitch);
    zrow[x] = valid ? static_cast<uint16_t>(z) : 0;
    if (confidence) {
        auto* crow = reinterpret_cast<uint8_t*>(confidence) +
                     static_cast<std::size_t>(y) * confidence_pitch;
        crow[x] = valid ? 255 : 0;
    }
}

} // namespace

bool launchNsdnetPackKernel(const void* src, std::size_t src_pitch,
                            int content_w, int content_h,
                            float* dst, int tensor_h, int tensor_w,
                            int dst_channel_base, int x_offset, int per_image_w,
                            bool swap_rb, bool mean_std_en,
                            const float mean[3], const float stddev[3],
                            void* stream) {
    if (!src || !dst || per_image_w <= 0 || tensor_h <= 0) return false;
    // Reciprocals up front: the kernel would otherwise divide per pixel per channel.
    const float inv0 = (stddev[0] != 0.0f) ? 1.0f / stddev[0] : 1.0f;
    const float inv1 = (stddev[1] != 0.0f) ? 1.0f / stddev[1] : 1.0f;
    const float inv2 = (stddev[2] != 0.0f) ? 1.0f / stddev[2] : 1.0f;

    const dim3 block(32, 8);
    const dim3 grid((per_image_w + block.x - 1) / block.x,
                    (tensor_h + block.y - 1) / block.y);
    packKernel<<<grid, block, 0, static_cast<cudaStream_t>(stream)>>>(
        static_cast<const uchar3*>(src), src_pitch, content_w, content_h,
        dst, tensor_h, tensor_w, dst_channel_base, x_offset, per_image_w,
        swap_rb, mean_std_en, mean[0], mean[1], mean[2], inv0, inv1, inv2);
    return cudaGetLastError() == cudaSuccess;
}

bool launchNsdnetConfidenceMask(float* disparity, const float* confidence, int stride,
                                int width, int height, int box_right, float threshold, void* stream) {
    const dim3 block(32, 8);
    const dim3 grid((width + block.x - 1) / block.x,
                    (height + block.y - 1) / block.y);
    confidenceMaskKernel<<<grid, block, 0, static_cast<cudaStream_t>(stream)>>>(
        disparity, confidence, stride, width, height, box_right, threshold);
    return cudaGetLastError() == cudaSuccess;
}

bool launchNsdnetDepthKernel(const float* disparity, int disp_w, int disp_h,
                             uint16_t* depth, std::size_t depth_pitch,
                             uint8_t* confidence, std::size_t confidence_pitch,
                             int width, int height, double fxb_mm, void* stream,
                             double dd_model_px) {
    if (!disparity || !depth || width <= 0 || height <= 0 ||
        width > disp_w || height > disp_h)
        return false;
    const dim3 block(32, 8);
    const dim3 grid((width + block.x - 1) / block.x,
                    (height + block.y - 1) / block.y);
    depthKernel<<<grid, block, 0, static_cast<cudaStream_t>(stream)>>>(
        disparity, disp_w, depth, depth_pitch, confidence, confidence_pitch,
        width, height, fxb_mm, dd_model_px);
    return cudaGetLastError() == cudaSuccess;
}

} // namespace detail
} // namespace cndcam
