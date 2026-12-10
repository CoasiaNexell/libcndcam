// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Device versions of the disparity filters. Each kernel mirrors the host
// implementation in disparity_*.cpp step for step; see
// disparity_filter_cuda.hpp for the parity contract.
#include "cndcam/disparity_filter_cuda.hpp"

#include "param_checks.hpp"

#include <opencv2/core/cuda_stream_accessor.hpp>

#include <cuda_runtime.h>

#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>

namespace cndcam::depthfilter::cuda {

namespace {

constexpr int kMaxSubsampleBlock = 8 * 8;

// ------------------------------------------------------------- helpers --

Status cudaFailure(const char* fn, cudaError_t err) {
    return Status::Error(StatusCode::BackendError,
                         std::string(fn) + ": " + cudaGetErrorString(err), static_cast<int>(err));
}

Status lastError(const char* fn) {
    const cudaError_t err = cudaGetLastError();
    return err == cudaSuccess ? Status::Ok() : cudaFailure(fn, err);
}

// The library's own stream-ordered memory pool on the current device. It
// keeps freed memory (release threshold unlimited) so per-frame scratch is
// recycled instead of going back to the driver each time; it is separate from
// the device's default pool, whose settings belong to the application.
cudaMemPool_t scratchPool(cudaError_t& err) {
    static std::mutex mtx;
    static std::map<int, cudaMemPool_t> pools;
    int dev = 0;
    err = cudaGetDevice(&dev);
    if (err != cudaSuccess) return nullptr;
    std::lock_guard<std::mutex> lk(mtx);
    auto it = pools.find(dev);
    if (it != pools.end()) return it->second;
    cudaMemPoolProps props = {};
    props.allocType = cudaMemAllocationTypePinned;
    props.location.type = cudaMemLocationTypeDevice;
    props.location.id = dev;
    cudaMemPool_t pool = nullptr;
    err = cudaMemPoolCreate(&pool, &props);
    if (err != cudaSuccess) return nullptr;
    uint64_t keep = UINT64_MAX;
    cudaMemPoolSetAttribute(pool, cudaMemPoolAttrReleaseThreshold, &keep);
    pools.emplace(dev, pool);
    return pool;
}

// Stream-ordered scratch memory: freed on the same stream when it goes out of
// scope, so it never races with work still queued on another stream.
class Scratch {
public:
    Scratch(size_t bytes, cudaStream_t s) : stream_(s) {
        cudaMemPool_t pool = scratchPool(err_);
        if (pool) err_ = cudaMallocFromPoolAsync(&ptr_, bytes, pool, s);
        if (err_ != cudaSuccess) ptr_ = nullptr;
    }
    ~Scratch() {
        if (ptr_) cudaFreeAsync(ptr_, stream_);
    }
    Scratch(const Scratch&) = delete;
    Scratch& operator=(const Scratch&) = delete;
    template <class T> T* as() const { return static_cast<T*>(ptr_); }
    cudaError_t error() const { return err_; }

private:
    void* ptr_ = nullptr;
    cudaStream_t stream_;
    cudaError_t err_ = cudaSuccess;
};

struct View {
    uint8_t* data;
    size_t step;
    int cols, rows;
    template <class T> __device__ T* row(int y) const {
        return reinterpret_cast<T*>(data + static_cast<size_t>(y) * step);
    }
};

View view(const cv::cuda::GpuMat& m) {
    return View{const_cast<uint8_t*>(m.data), m.step, m.cols, m.rows};
}

dim3 grid2d(int w, int h, dim3 b) { return dim3((w + b.x - 1) / b.x, (h + b.y - 1) / b.y); }
const dim3 kBlock(32, 8);

__device__ __forceinline__ bool isValid(float v) { return v > 0.0f && isfinite(v); }

Status checkGpuDisparity(const cv::cuda::GpuMat& d, const char* fn) {
    return detail::checkDisparityShape(d.empty(), d.type(), fn);
}

// ------------------------------------------------------------ convert --

__global__ void toDisparityKernel(View z, View d, double k) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x, y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= z.cols || y >= z.rows) return;
    const uint16_t v = z.row<uint16_t>(y)[x];
    d.row<float>(y)[x] = v ? static_cast<float>(k / v) : 0.0f;
}

__global__ void toDepthKernel(View d, View z, double k) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x, y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= d.cols || y >= d.rows) return;
    const float v = d.row<float>(y)[x];
    uint16_t r = 0;
    if (v > 0.0f) {
        const double raw = floor(k / v + 0.5);
        if (raw >= 1.0 && raw <= 65535.0) r = static_cast<uint16_t>(raw);
    }
    z.row<uint16_t>(y)[x] = r;
}

// -------------------------------------------------------------- common --

// Invalid -> exactly 0.
__global__ void sanitizeKernel(View d) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x, y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= d.cols || y >= d.rows) return;
    float& v = d.row<float>(y)[x];
    if (!isValid(v)) v = 0.0f;
}

Status sanitize(cv::cuda::GpuMat& d, cudaStream_t s, const char* fn) {
    sanitizeKernel<<<grid2d(d.cols, d.rows, kBlock), kBlock, 0, s>>>(view(d));
    return lastError(fn);
}

// ----------------------------------------------------------- holeFill --

// One thread per line: rows when `vertical` is false, else columns. The
// same loop as fillHoleLine() in disparity_spatial.cpp.
__global__ void holeFillLineKernel(View v, bool vertical, float max_diff, int max_width) {
    const int line = blockIdx.x * blockDim.x + threadIdx.x;
    const int lines = vertical ? v.cols : v.rows;
    if (line >= lines) return;
    const std::ptrdiff_t pitch = static_cast<std::ptrdiff_t>(v.step / sizeof(float));
    float* d = vertical ? v.row<float>(0) + line : v.row<float>(line);
    const std::ptrdiff_t step = vertical ? pitch : 1;
    const int n = vertical ? v.rows : v.cols;
    int i = 0;
    while (i < n) {
        if (d[i * step] != 0.0f) { ++i; continue; }
        const int start = i;
        while (i < n && d[i * step] == 0.0f) ++i;
        if (start == 0 || i == n) continue;
        const int width = i - start;
        if (max_width > 0 && width > max_width) continue;
        const float a = d[(start - 1) * step], b = d[i * step];
        if (fabsf(a - b) <= max_diff) {
            const float span = static_cast<float>(width + 1);
            for (int k = 1; k <= width; ++k)
                d[(start + k - 1) * step] = a + (b - a) * (static_cast<float>(k) / span);
        } else {
            const float far = a < b ? a : b;
            for (int k = start; k < i; ++k) d[k * step] = far;
        }
    }
}

// ---------------------------------------------------- decimate, threshold --

__global__ void decimateKernel(View src, View dst, int factor) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x, y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= dst.cols || y >= dst.rows) return;
    const int off = factor / 2;
    const float v = src.row<float>(y * factor + off)[x * factor + off];
    dst.row<float>(y)[x] = isValid(v) ? v : 0.0f;
}

__global__ void thresholdKernel(View d, double lo, double hi) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x, y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= d.cols || y >= d.rows) return;
    float& f = d.row<float>(y)[x];
    if (!isValid(f)) { f = 0.0f; return; }
    const double v = f;
    if ((lo > 0.0 && v < lo) || (hi > 0.0 && v > hi)) f = 0.0f;
}

// ------------------------------------------------------- edgePreserving --

__global__ void diffuseKernel(View prev, View out, float inv_s2, float lambda) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x, y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= prev.cols || y >= prev.rows) return;
    const float* c = prev.row<float>(y);
    const float v = c[x];
    if (v == 0.0f) { out.row<float>(y)[x] = 0.0f; return; }
    float flow = 0.0f;
    auto pull = [&](float n) {
        if (n == 0.0f) return;
        const float diff = n - v;
        flow += expf(-diff * diff * inv_s2) * diff;
    };
    // Same neighbour order as the host: left, right, up, down.
    if (x > 0) pull(c[x - 1]);
    if (x + 1 < prev.cols) pull(c[x + 1]);
    if (y > 0) pull(prev.row<float>(y - 1)[x]);
    if (y + 1 < prev.rows) pull(prev.row<float>(y + 1)[x]);
    out.row<float>(y)[x] = v + lambda * flow;
}

// ------------------------------------------- subsample, applySubsampled --

__global__ void subsampleKernel(View src, View dst, int factor) {
    const int bx = blockIdx.x * blockDim.x + threadIdx.x, by = blockIdx.y * blockDim.y + threadIdx.y;
    if (bx >= dst.cols || by >= dst.rows) return;
    float vals[kMaxSubsampleBlock];
    int n = 0;
    const int y0 = by * factor, y1 = min(y0 + factor, src.rows);
    const int x0 = bx * factor, x1 = min(x0 + factor, src.cols);
    for (int y = y0; y < y1; ++y) {
        const float* row = src.row<float>(y);
        for (int x = x0; x < x1; ++x) {
            const float v = row[x];
            if (!isValid(v)) continue;
            // Insertion sort as we go.
            int i = n++;
            while (i > 0 && vals[i - 1] > v) { vals[i] = vals[i - 1]; --i; }
            vals[i] = v;
        }
    }
    dst.row<float>(by)[bx] = n ? vals[n / 2] : 0.0f;
}

__global__ void applySubsampledKernel(View d, View small, int factor, float threshold, bool fill) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x, y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= d.cols || y >= d.rows) return;
    const float inv = 1.0f / static_cast<float>(factor);
    const float fy = (y + 0.5f) * inv - 0.5f;
    const int y0 = static_cast<int>(floorf(fy));
    const float wy = fy - y0;
    const float fx = (x + 0.5f) * inv - 0.5f;
    const int x0 = static_cast<int>(floorf(fx));
    const float wx = fx - x0;
    float acc = 0.0f, wsum = 0.0f;
    for (int j = 0; j < 2; ++j) {
        const int yy = min(max(y0 + j, 0), small.rows - 1);
        const float wyj = j ? wy : 1.0f - wy;
        const float* s = small.row<float>(yy);
        for (int i = 0; i < 2; ++i) {
            const int xx = min(max(x0 + i, 0), small.cols - 1);
            const float w = wyj * (i ? wx : 1.0f - wx);
            const float v = s[xx];
            if (w > 0.0f && isValid(v)) { acc += w * v; wsum += w; }
        }
    }
    float& p = d.row<float>(y)[x];
    if (wsum <= 0.0f) {
        if (!isValid(p)) p = 0.0f;
        return;
    }
    const float up = acc / wsum;
    if (isValid(p)) {
        if (fabsf(p - up) < threshold) p = up;
    } else {
        p = fill ? up : 0.0f;
    }
}

// ------------------------------------------------------------- temporal --

__global__ void temporalKernel(View d, View prev, View missed, float a, float reset, int persist) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x, y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= d.cols || y >= d.rows) return;
    float& cur = d.row<float>(y)[x];
    float& pv = prev.row<float>(y)[x];
    uint8_t& miss = missed.row<uint8_t>(y)[x];
    const float c = cur;
    if (isValid(c)) {
        float out = c;
        if (pv > 0.0f && fabsf(c - pv) < reset) out = a * c + (1.0f - a) * pv;
        cur = out;
        pv = out;
        miss = 0;
    } else if (pv > 0.0f && miss < persist) {
        cur = pv;
        ++miss;
    } else {
        cur = 0.0f;
        pv = 0.0f;
        miss = 0;
    }
}

} // namespace

// ================================================================ API ==

bool available() {
    int n = 0;
    return cudaGetDeviceCount(&n) == cudaSuccess && n > 0;
}

Status toDisparity(const cv::cuda::GpuMat& depth, double depth_scale, const DispScale& scale,
                   cv::cuda::GpuMat& disparity, cv::cuda::Stream& stream) {
    if (depth.empty() || depth.type() != CV_16UC1)
        return Status::Error(StatusCode::InvalidParam, "toDisparity: depth must be a non-empty CV_16UC1");
    if (Status st = detail::checkConvert(depth_scale, scale, "toDisparity"); !st) return st;
    disparity.create(depth.size(), CV_32FC1);
    const cudaStream_t s = cv::cuda::StreamAccessor::getStream(stream);
    toDisparityKernel<<<grid2d(depth.cols, depth.rows, kBlock), kBlock, 0, s>>>(
        view(depth), view(disparity), scale.fb_px_mm / (depth_scale * 1000.0));
    return lastError("toDisparity");
}

Status toDepth(const cv::cuda::GpuMat& disparity, const DispScale& scale, double depth_scale,
               cv::cuda::GpuMat& depth, cv::cuda::Stream& stream) {
    if (Status st = checkGpuDisparity(disparity, "toDepth"); !st) return st;
    if (Status st = detail::checkConvert(depth_scale, scale, "toDepth"); !st) return st;
    depth.create(disparity.size(), CV_16UC1);
    const cudaStream_t s = cv::cuda::StreamAccessor::getStream(stream);
    toDepthKernel<<<grid2d(disparity.cols, disparity.rows, kBlock), kBlock, 0, s>>>(
        view(disparity), view(depth), scale.fb_px_mm / (depth_scale * 1000.0));
    return lastError("toDepth");
}

Status holeFill(cv::cuda::GpuMat& disparity, const HoleFillParams& p, cv::cuda::Stream& stream) {
    if (Status st = checkGpuDisparity(disparity, "holeFill"); !st) return st;
    if (Status st = detail::checkHoleFill(p); !st) return st;
    const cudaStream_t s = cv::cuda::StreamAccessor::getStream(stream);
    if (Status st = sanitize(disparity, s, "holeFill"); !st) return st;
    const int line = 128;
    holeFillLineKernel<<<(disparity.rows + line - 1) / line, line, 0, s>>>(view(disparity), false,
                                                                          p.max_diff_px, p.max_width);
    holeFillLineKernel<<<(disparity.cols + line - 1) / line, line, 0, s>>>(view(disparity), true,
                                                                          p.max_diff_px, p.max_width);
    return lastError("holeFill");
}

Status decimate(const cv::cuda::GpuMat& disparity, int factor, cv::cuda::GpuMat& out,
                cv::cuda::Stream& stream) {
    if (Status st = checkGpuDisparity(disparity, "decimate"); !st) return st;
    if (Status st = detail::checkDecimate(disparity.cols, disparity.rows, factor); !st) return st;
    if (factor == 1) {
        disparity.copyTo(out, stream);
        return Status::Ok();
    }
    out.create((disparity.rows / factor) & ~3, (disparity.cols / factor) & ~3, CV_32FC1);
    const cudaStream_t s = cv::cuda::StreamAccessor::getStream(stream);
    decimateKernel<<<grid2d(out.cols, out.rows, kBlock), kBlock, 0, s>>>(view(disparity), view(out),
                                                                       factor);
    return lastError("decimate");
}

Status threshold(cv::cuda::GpuMat& disparity, const DispScale& scale, double min_m, double max_m,
                 cv::cuda::Stream& stream) {
    if (Status st = checkGpuDisparity(disparity, "threshold"); !st) return st;
    if (Status st = detail::checkThreshold(scale, min_m, max_m); !st) return st;
    double lo = 0.0, hi = 0.0;
    detail::thresholdBand(scale, min_m, max_m, lo, hi);
    const cudaStream_t s = cv::cuda::StreamAccessor::getStream(stream);
    thresholdKernel<<<grid2d(disparity.cols, disparity.rows, kBlock), kBlock, 0, s>>>(view(disparity),
                                                                                   lo, hi);
    return lastError("threshold");
}

Status edgePreserving(cv::cuda::GpuMat& disparity, const EdgePreservingParams& p,
                      cv::cuda::Stream& stream) {
    if (Status st = checkGpuDisparity(disparity, "edgePreserving"); !st) return st;
    if (Status st = detail::checkEdgePreserving(p); !st) return st;
    const cudaStream_t s = cv::cuda::StreamAccessor::getStream(stream);
    if (Status st = sanitize(disparity, s, "edgePreserving"); !st) return st;

    // Ping-pong between the caller's map and one scratch plane of its shape.
    const size_t bytes = disparity.step * disparity.rows;
    Scratch other(bytes, s);
    if (other.error()) return cudaFailure("edgePreserving", other.error());
    View a = view(disparity);
    View b{other.as<uint8_t>(), disparity.step, disparity.cols, disparity.rows};
    const float inv_s2 = 1.0f / (p.sigma_px * p.sigma_px);
    const dim3 g = grid2d(disparity.cols, disparity.rows, kBlock);
    for (int it = 0; it < p.iterations; ++it) {
        diffuseKernel<<<g, kBlock, 0, s>>>(a, b, inv_s2, p.lambda);
        std::swap(a, b);
    }
    if (a.data != disparity.data) {
        const cudaError_t err = cudaMemcpyAsync(disparity.data, a.data, bytes, cudaMemcpyDeviceToDevice, s);
        if (err != cudaSuccess) return cudaFailure("edgePreserving", err);
    }
    return lastError("edgePreserving");
}

Status subsample(const cv::cuda::GpuMat& disparity, int factor, cv::cuda::GpuMat& small,
                 cv::cuda::Stream& stream) {
    if (Status st = checkGpuDisparity(disparity, "subsample"); !st) return st;
    if (Status st = detail::checkSubsampleFactor(factor, "subsample"); !st) return st;
    small.create((disparity.rows + factor - 1) / factor, (disparity.cols + factor - 1) / factor, CV_32FC1);
    const cudaStream_t s = cv::cuda::StreamAccessor::getStream(stream);
    subsampleKernel<<<grid2d(small.cols, small.rows, kBlock), kBlock, 0, s>>>(view(disparity), view(small),
                                                                           factor);
    return lastError("subsample");
}

Status applySubsampled(cv::cuda::GpuMat& disparity, const cv::cuda::GpuMat& small, int factor,
                       const ApplySubsampledParams& p, cv::cuda::Stream& stream) {
    if (Status st = checkGpuDisparity(disparity, "applySubsampled"); !st) return st;
    if (Status st = checkGpuDisparity(small, "applySubsampled"); !st) return st;
    if (Status st = detail::checkApplySubsampled(disparity.cols, disparity.rows, small.cols, small.rows,
                                                 factor, p);
        !st)
        return st;
    const cudaStream_t s = cv::cuda::StreamAccessor::getStream(stream);
    applySubsampledKernel<<<grid2d(disparity.cols, disparity.rows, kBlock), kBlock, 0, s>>>(
        view(disparity), view(small), factor, p.threshold_px, p.fill_holes);
    return lastError("applySubsampled");
}

// ------------------------------------------------------- TemporalFilter --

struct TemporalFilter::Impl {
    TemporalParams params;
    Status param_status;
    cv::cuda::GpuMat prev;     // CV_32FC1
    cv::cuda::GpuMat missed;   // CV_8UC1
    bool fresh = true;         // History must be cleared before use.
};

TemporalFilter::TemporalFilter(const TemporalParams& params) : impl_(std::make_unique<Impl>()) {
    impl_->params = params;
    impl_->param_status = detail::checkTemporal(params);
}
TemporalFilter::~TemporalFilter() = default;
TemporalFilter::TemporalFilter(TemporalFilter&&) noexcept = default;
TemporalFilter& TemporalFilter::operator=(TemporalFilter&&) noexcept = default;

void TemporalFilter::reset() { impl_->fresh = true; }

Status TemporalFilter::setParams(const TemporalParams& params) {
    if (Status st = detail::checkTemporal(params); !st) return st;
    impl_->params = params;
    impl_->param_status = Status::Ok();
    return Status::Ok();
}

TemporalParams TemporalFilter::params() const { return impl_->params; }

Status TemporalFilter::process(cv::cuda::GpuMat& disparity, cv::cuda::Stream& stream) {
    Impl& m = *impl_;
    if (!m.param_status) return m.param_status;
    if (Status st = checkGpuDisparity(disparity, "TemporalFilter::process"); !st) return st;
    if (m.prev.size() != disparity.size()) {
        m.prev.create(disparity.size(), CV_32FC1);
        m.missed.create(disparity.size(), CV_8UC1);
        m.fresh = true;
    }
    if (m.fresh) {
        m.prev.setTo(cv::Scalar::all(0), stream);
        m.missed.setTo(cv::Scalar::all(0), stream);
        m.fresh = false;
    }
    const cudaStream_t s = cv::cuda::StreamAccessor::getStream(stream);
    temporalKernel<<<grid2d(disparity.cols, disparity.rows, kBlock), kBlock, 0, s>>>(
        view(disparity), view(m.prev), view(m.missed), m.params.alpha, m.params.reset_threshold_px,
        m.params.hole_persist_frames);
    return lastError("TemporalFilter::process");
}

} // namespace cndcam::depthfilter::cuda
