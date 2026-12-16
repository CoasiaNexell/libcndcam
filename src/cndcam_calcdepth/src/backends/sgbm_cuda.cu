// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "sgbm_cuda.hpp"

#include <cuda_runtime.h>
#include <cstdint>

namespace cndcam {
namespace detail {

namespace {

__global__ void sgbmDepthKernel(const uint8_t* disp, size_t disp_step, int dw, int dh,
                                uint8_t* depth, size_t depth_step,
                                uint8_t* disparity, size_t disparity_step,
                                uint8_t* conf, size_t conf_step,
                                int ow, int oh, int full_w, int full_h, int crop_x,
                                float fxb_mm, float sx, float dd_compute_px) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= ow || y >= oh) return;
    // Nearest sample of the compute-size map, as the CPU path's INTER_NEAREST resize.
    const int fx = x + crop_x;
    int sxi = static_cast<int>(static_cast<long long>(fx) * dw / full_w);
    int syi = static_cast<int>(static_cast<long long>(y) * dh / full_h);
    sxi = sxi < dw ? sxi : dw - 1;
    syi = syi < dh ? syi : dh - 1;
    const short raw = reinterpret_cast<const short*>(disp + syi * disp_step)[sxi];
    uint16_t z = 0;
    float dpx = 0.0f;
    const float raw_d = raw / 16.0f;   // pixels at the compute resolution
    if (raw_d > 0.0f) {
        const float d = raw_d - dd_compute_px;
        if (d > 0.0f) {
            const float zz = fxb_mm / d;
            if (zz > 0.0f && zz < 65535.0f) {
                z = static_cast<uint16_t>(zz);
                dpx = d / sx;
            }
        }
    }
    reinterpret_cast<uint16_t*>(depth + y * depth_step)[x] = z;
    reinterpret_cast<float*>(disparity + y * disparity_step)[x] = dpx;
    conf[y * conf_step + x] = z ? 255 : 0;
}

} // namespace

bool launchSgbmDepthKernel(const void* disp, size_t disp_step, int dw, int dh,
                           void* depth, size_t depth_step,
                           void* disparity, size_t disparity_step,
                           void* conf, size_t conf_step,
                           int ow, int oh, int full_w, int full_h, int crop_x,
                           double fxb_mm, double sx, void* stream,
                           double dd_compute_px) {
    if (!disp || !depth || !disparity || !conf || ow <= 0 || oh <= 0 || dw <= 0 || dh <= 0)
        return false;
    const dim3 block(32, 8);
    const dim3 grid((ow + block.x - 1) / block.x, (oh + block.y - 1) / block.y);
    sgbmDepthKernel<<<grid, block, 0, static_cast<cudaStream_t>(stream)>>>(
        static_cast<const uint8_t*>(disp), disp_step, dw, dh,
        static_cast<uint8_t*>(depth), depth_step,
        static_cast<uint8_t*>(disparity), disparity_step,
        static_cast<uint8_t*>(conf), conf_step,
        ow, oh, full_w, full_h, crop_x, static_cast<float>(fxb_mm), static_cast<float>(sx),
        static_cast<float>(dd_compute_px));
    return cudaGetLastError() == cudaSuccess;
}

} // namespace detail
} // namespace cndcam
