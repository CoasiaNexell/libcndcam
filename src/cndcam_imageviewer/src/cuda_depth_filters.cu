// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cuda_depth_filters.hpp"

#include "cndcam/disparity_filter_cuda.hpp"

#include <opencv2/core/cuda.hpp>

#include <cuda_runtime.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace cndcam {
namespace viewer {
namespace detail {

namespace {

// A pitched device plane that only grows, so a rotation that swaps the two
// sides or a decimation that is switched off does not reallocate every frame.
struct Plane {
    void* data = nullptr;
    std::size_t pitch = 0;
    std::size_t row_bytes = 0;   // Capacity.
    int rows = 0;                // Capacity.

    bool ensure(std::size_t need_row_bytes, int need_rows) {
        if (data && need_row_bytes <= row_bytes && need_rows <= rows) return true;
        release();
        if (cudaMallocPitch(&data, &pitch, need_row_bytes, static_cast<std::size_t>(need_rows)) !=
            cudaSuccess) {
            data = nullptr;
            return false;
        }
        row_bytes = need_row_bytes;
        rows = need_rows;
        return true;
    }
    void release() {
        if (data) cudaFree(data);
        *this = Plane{};
    }
    std::size_t bytes() const { return data ? pitch * static_cast<std::size_t>(rows) : 0; }
};

template <class T>
__device__ __forceinline__ T* rowPtr(void* base, std::size_t pitch, int y) {
    return reinterpret_cast<T*>(static_cast<uint8_t*>(base) + static_cast<std::size_t>(y) * pitch);
}
template <class T>
__device__ __forceinline__ const T* rowPtr(const void* base, std::size_t pitch, int y) {
    return reinterpret_cast<const T*>(static_cast<const uint8_t*>(base) +
                                      static_cast<std::size_t>(y) * pitch);
}

// cv::rotate: 1 = 90 CW, 2 = 90 CCW, 3 = 180. dst is h x w for the first two.
template <class T>
__global__ void rotateKernel(const void* src, std::size_t src_pitch, int w, int h,
                             void* dst, std::size_t dst_pitch, int code) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;   // dst column
    const int y = blockIdx.y * blockDim.y + threadIdx.y;   // dst row
    const int dst_w = code == 3 ? w : h;
    const int dst_h = code == 3 ? h : w;
    if (x >= dst_w || y >= dst_h) return;
    int sx, sy;
    if (code == 1) { sy = h - 1 - x; sx = y; }
    else if (code == 2) { sy = x; sx = w - 1 - y; }
    else { sy = h - 1 - y; sx = w - 1 - x; }
    rowPtr<T>(dst, dst_pitch, y)[x] = rowPtr<T>(src, src_pitch, sy)[sx];
}

// ---------------------------------------------------------------- colour --

// cv::resize(INTER_AREA) at an integer factor: the mean of each n x n block.
// OpenCV's 8-bit path at a factor of 2 rounds (sum + 2) >> 2; any other factor
// goes through sum * (1.f / area) rounded to nearest even, and so does this.
__global__ void areaDecimateKernel(const void* src, std::size_t src_pitch, int src_w, int src_h,
                                   void* dst, std::size_t dst_pitch, int dst_w, int dst_h, int n) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= dst_w || y >= dst_h) return;
    int sum[3] = {0, 0, 0};
    int count = 0;
    for (int dy = 0; dy < n; ++dy) {
        const int sy = y * n + dy;
        if (sy >= src_h) break;
        const uint8_t* row = rowPtr<uint8_t>(src, src_pitch, sy);
        for (int dx = 0; dx < n; ++dx) {
            const int sx = x * n + dx;
            if (sx >= src_w) break;
            for (int k = 0; k < 3; ++k) sum[k] += row[sx * 3 + k];
            ++count;
        }
    }
    uint8_t* out = rowPtr<uint8_t>(dst, dst_pitch, y) + x * 3;
    if (n == 2 && count == 4) {
        for (int k = 0; k < 3; ++k) out[k] = static_cast<uint8_t>((sum[k] + 2) >> 2);
    } else {
        const float scale = 1.f / static_cast<float>(count);
        for (int k = 0; k < 3; ++k)
            out[k] = static_cast<uint8_t>(min(max(__float2int_rn(sum[k] * scale), 0), 255));
    }
}

struct Uchar3 { uint8_t v[3]; };

dim3 grid2d(int w, int h, dim3 block) {
    return dim3((w + block.x - 1) / block.x, (h + block.y - 1) / block.y);
}

// cvRound of a double, which is what saturate_cast<int> does with a size.
int roundSize(double v) { return static_cast<int>(std::lrint(v)); }

} // namespace

struct CudaFilters {
    // Depth chain working maps, reused across frames (create() reallocates
    // only on a size change).
    cv::cuda::GpuMat disparity, small, depth_out;
    cndcam::depthfilter::cuda::TemporalFilter temporal;
    Plane color[2];
};

CudaFilters* createCudaFilters() { return new CudaFilters; }

void destroyCudaFilters(CudaFilters* f) {
    if (!f) return;
    for (Plane& p : f->color) p.release();
    delete f;
}

namespace {

cv::cuda::GpuMat wrap(const CudaImageBuffer& b, int type) {
    return cv::cuda::GpuMat(b.height, b.width, type, const_cast<void*>(b.data),
                            static_cast<std::size_t>(b.stride));
}

} // namespace

Status filterCudaDepth(CudaFilters* f, const CudaImageBuffer& in, double depth_scale, const depthfilter::DispScale& scale,
                       const DispFilterSettings& s, CudaImageBuffer* out) {
    namespace dc = cndcam::depthfilter::cuda;
    if (!f || !out || in.empty() || in.format != PixelFormat::Z16)
        return Status::Error(StatusCode::InvalidParam, "filterCudaDepth: needs Z16 device depth");
    const cv::cuda::GpuMat z = wrap(in, CV_16UC1);
    if (Status st = dc::toDisparity(z, depth_scale, scale, f->disparity); !st) return st;

    cv::cuda::GpuMat* d = &f->disparity;
    if (s.decimation && s.decimation_magnitude > 1) {
        if (Status st = dc::decimate(*d, s.decimation_magnitude, f->small); !st) return st;
        d = &f->small;
    }
    if (s.threshold) {
        if (Status st = dc::threshold(*d, scale, s.threshold_min_m, s.threshold_max_m); !st) return st;
    }
    if (s.edge) {
        if (Status st = dc::edgePreserving(*d, s.edge_params); !st) return st;
    }
    if (s.holeFillOn()) {
        if (Status st = dc::holeFill(*d, s.hole); !st) return st;
    }
    if (s.temporal) {
        if (Status st = f->temporal.setParams(s.temporal_params); !st) return st;
        if (Status st = f->temporal.process(*d); !st) return st;
    }
    if (Status st = dc::toDepth(*d, scale, depth_scale, f->depth_out); !st) return st;
    const cudaError_t err = cudaGetLastError();
    if (err != cudaSuccess)
        return Status::Error(StatusCode::BackendError, std::string("filterCudaDepth: ") +
                             cudaGetErrorString(err), static_cast<int>(err));
    *out = CudaImageBuffer{f->depth_out.data, f->depth_out.cols, f->depth_out.rows,
                           static_cast<int>(f->depth_out.step), PixelFormat::Z16, 0};
    return Status::Ok();
}

bool filterCudaColor(CudaFilters* f, const CudaImageBuffer& in, const ColorFilterSettings& s,
                     CudaImageBuffer* out) {
    if (!f || !out || in.empty() || in.format != PixelFormat::BGR8) return false;
    const dim3 block(32, 8);
    const void* src = in.data;
    std::size_t src_pitch = static_cast<std::size_t>(in.stride);
    int w = in.width, h = in.height;
    int next = 0;
    if (s.decimation && s.decimation_magnitude > 1) {
        const double scale = 1.0 / s.decimation_magnitude;
        const int dw = roundSize(w * scale), dh = roundSize(h * scale);
        if (dw <= 0 || dh <= 0) return false;
        Plane& p = f->color[next];
        if (!p.ensure(static_cast<std::size_t>(dw) * 3, dh)) return false;
        areaDecimateKernel<<<grid2d(dw, dh, block), block>>>(src, src_pitch, w, h, p.data, p.pitch,
                                                            dw, dh, s.decimation_magnitude);
        src = p.data;
        src_pitch = p.pitch;
        w = dw;
        h = dh;
        next = 1 - next;
    }
    if (s.rotation >= 1 && s.rotation <= 3) {
        const int rw = s.rotation == 3 ? w : h, rh = s.rotation == 3 ? h : w;
        Plane& p = f->color[next];
        if (!p.ensure(static_cast<std::size_t>(rw) * 3, rh)) return false;
        rotateKernel<Uchar3><<<grid2d(rw, rh, block), block>>>(src, src_pitch, w, h, p.data,
                                                               p.pitch, s.rotation);
        src = p.data;
        src_pitch = p.pitch;
        w = rw;
        h = rh;
    }
    if (cudaGetLastError() != cudaSuccess) return false;
    *out = CudaImageBuffer{const_cast<void*>(src), w, h, static_cast<int>(src_pitch),
                           PixelFormat::BGR8, 0};
    return true;
}

std::size_t cudaFiltersBytes(const CudaFilters* f, int* count) {
    std::size_t total = 0;
    int n = 0;
    if (f) {
        for (const Plane* p : {&f->color[0], &f->color[1]}) {
            if (!p->data) continue;
            total += p->bytes();
            ++n;
        }
        for (const cv::cuda::GpuMat* m : {&f->disparity, &f->small, &f->depth_out}) {
            if (m->empty()) continue;
            total += m->step * static_cast<std::size_t>(m->rows);
            ++n;
        }
    }
    if (count) *count = n;
    return total;
}

} // namespace detail
} // namespace viewer
} // namespace cndcam
