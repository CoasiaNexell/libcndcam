// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cuda_gl_texture.hpp"

#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>
#include <cuda_gl_interop.h>
#include <cuda_runtime.h>

#include <mutex>

namespace cndcam {
namespace viewer {
namespace detail {

struct CudaGlTexture {
    GLuint pbo = 0;
    cudaGraphicsResource* resource = nullptr;
    int width = 0;
    int height = 0;
    // The GL texture has to be given this size again before the next upload:
    // the host path shares the texture and gives it a size of its own.
    bool respecify = false;
    // stageCudaBgr()'s copies, in memory this texture owns.
    //
    // Three, because the two sides run on different threads and neither should
    // wait for the other: the producer stages into one slot while the GL
    // thread is uploading another, and the third is what keeps a stage from
    // ever landing on the slot being read. With one slot the two overlap
    // silently -- the picture tears halfway down, and nothing reports it.
    //
    // `staged_ready` is the newest finished slot, `staged_in_use` the one GL is
    // uploading right now, and the producer fills whatever is neither
    // (`staged_write`). The indices are touched under `staged_mutex`, which is
    // held only while they move, never across the copy or the upload. With three there
    // is always such a slot, so neither side ever waits.
    static constexpr int kStagedSlots = 3;
    void* staged[kStagedSlots] = {nullptr, nullptr, nullptr};
    std::size_t staged_bytes[kStagedSlots] = {0, 0, 0};
    CudaImageBuffer staged_image[kStagedSlots];
    int staged_write = 0;
    int staged_ready = -1;        // -1 until the first stage completes.
    int staged_in_use = -1;
    std::mutex staged_mutex;
};

namespace {

// Widest image stageCudaBgr() keeps; see there.
constexpr int kMaxStagedWidth = 2048;

__device__ uchar4 jet(float value) {
    value = fminf(1.0f, fmaxf(0.0f, value));
    const float r = fminf(1.0f, fmaxf(0.0f, 1.5f - fabsf(4.0f * value - 3.0f)));
    const float g = fminf(1.0f, fmaxf(0.0f, 1.5f - fabsf(4.0f * value - 2.0f)));
    const float b = fminf(1.0f, fmaxf(0.0f, 1.5f - fabsf(4.0f * value - 1.0f)));
    return make_uchar4(static_cast<unsigned char>(255.0f * r),
                       static_cast<unsigned char>(255.0f * g),
                       static_cast<unsigned char>(255.0f * b), 255);
}

__global__ void bgrToRgba(const uint8_t* src, std::size_t pitch,
                          uchar4* dst, int width, int height) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= width || y >= height) return;
    const uint8_t* pixel = src + y * pitch + x * 3;
    dst[y * width + x] = make_uchar4(pixel[2], pixel[1], pixel[0], 255);
}

// One output pixel: the mean of a factor x factor block of the BGR source.
__global__ void downscaleBgr(const uint8_t* src, std::size_t src_pitch,
                             uint8_t* dst, std::size_t dst_pitch,
                             int width, int height, int factor) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= width || y >= height) return;
    unsigned int b = 0, g = 0, r = 0;
    for (int dy = 0; dy < factor; ++dy) {
        const uint8_t* row = src + static_cast<std::size_t>(y * factor + dy) * src_pitch +
                             static_cast<std::size_t>(x * factor) * 3;
        for (int dx = 0; dx < factor; ++dx) {
            b += row[dx * 3];
            g += row[dx * 3 + 1];
            r += row[dx * 3 + 2];
        }
    }
    const unsigned int n = static_cast<unsigned int>(factor * factor);
    uint8_t* out = dst + static_cast<std::size_t>(y) * dst_pitch + static_cast<std::size_t>(x) * 3;
    out[0] = static_cast<uint8_t>((b + n / 2) / n);
    out[1] = static_cast<uint8_t>((g + n / 2) / n);
    out[2] = static_cast<uint8_t>((r + n / 2) / n);
}

__global__ void depthToRgba(const uint8_t* src, std::size_t pitch,
                            uchar4* dst, int width, int height,
                            float depth_scale, float min_m, float max_m) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= width || y >= height) return;
    const auto* row = reinterpret_cast<const uint16_t*>(src + y * pitch);
    const uint16_t raw = row[x];
    if (raw == 0) {
        dst[y * width + x] = make_uchar4(0, 0, 0, 255);
        return;
    }
    const float meters = raw * depth_scale;
    dst[y * width + x] = jet((meters - min_m) / fmaxf(max_m - min_m, 0.001f));
}

bool prepare(CudaGlTexture* texture, GLuint gl_texture, int width, int height,
             uchar4** mapped) {
    if (!texture || !mapped || gl_texture == 0) return false;
    if (texture->width != width || texture->height != height) {
        if (texture->resource) cudaGraphicsUnregisterResource(texture->resource);
        if (texture->pbo) glDeleteBuffers(1, &texture->pbo);
        texture->resource = nullptr;
        glGenBuffers(1, &texture->pbo);
        glBindBuffer(GL_PIXEL_UNPACK_BUFFER, texture->pbo);
        glBufferData(GL_PIXEL_UNPACK_BUFFER,
                     static_cast<GLsizeiptr>(width) * height * sizeof(uchar4),
                     nullptr, GL_STREAM_DRAW);
        glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
        if (cudaGraphicsGLRegisterBuffer(&texture->resource, texture->pbo,
                                        cudaGraphicsRegisterFlagsWriteDiscard) != cudaSuccess)
            return false;
        texture->width = width;
        texture->height = height;
        texture->respecify = true;
    }
    if (texture->respecify) {
        glBindTexture(GL_TEXTURE_2D, gl_texture);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        texture->respecify = false;
    }
    if (cudaGraphicsMapResources(1, &texture->resource) != cudaSuccess) return false;
    std::size_t bytes = 0;
    return cudaGraphicsResourceGetMappedPointer(
               reinterpret_cast<void**>(mapped), &bytes, texture->resource) == cudaSuccess;
}

bool finish(CudaGlTexture* texture, GLuint gl_texture) {
    // The default stream only, which is where the conversion kernels above
    // were launched. A device-wide synchronise would also wait out every other
    // stream -- the capture ISP and the TensorRT engine run on their own -- and
    // hold the render thread for as long as an inference takes.
    if (cudaGetLastError() != cudaSuccess || cudaStreamSynchronize(nullptr) != cudaSuccess) {
        cudaGraphicsUnmapResources(1, &texture->resource);
        return false;
    }
    if (cudaGraphicsUnmapResources(1, &texture->resource) != cudaSuccess) return false;
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, texture->pbo);
    glBindTexture(GL_TEXTURE_2D, gl_texture);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, texture->width, texture->height,
                    GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    return true;
}

} // namespace

CudaGlTexture* createCudaGlTexture() { return new CudaGlTexture; }

void cudaGlTextureResized(CudaGlTexture* texture) {
    if (texture) texture->respecify = true;
}

void destroyCudaGlTexture(CudaGlTexture* texture) {
    if (!texture) return;
    if (texture->resource) cudaGraphicsUnregisterResource(texture->resource);
    if (texture->pbo) glDeleteBuffers(1, &texture->pbo);
    for (int i = 0; i < CudaGlTexture::kStagedSlots; ++i) {
        if (texture->staged[i]) cudaFree(texture->staged[i]);
    }
    delete texture;
}

bool uploadCudaBgr(CudaGlTexture* texture, GLuint gl_texture,
                   const CudaImageBuffer& image) {
    if (image.empty() || image.format != PixelFormat::BGR8) return false;
    uchar4* mapped = nullptr;
    if (!prepare(texture, gl_texture, image.width, image.height, &mapped)) return false;
    const dim3 block(32, 8);
    const dim3 grid((image.width + block.x - 1) / block.x,
                    (image.height + block.y - 1) / block.y);
    bgrToRgba<<<grid, block>>>(static_cast<const uint8_t*>(image.data), image.stride,
                               mapped, image.width, image.height);
    return finish(texture, gl_texture);
}

bool stageCudaBgr(CudaGlTexture* texture, const CudaImageBuffer& image) {
    if (!texture || image.empty() || image.format != PixelFormat::BGR8 ||
        image.stride < image.width * 3)
        return false;

    int slot = 0;
    {
        std::lock_guard<std::mutex> lock(texture->staged_mutex);
        slot = texture->staged_write;
    }

    // A frame wider than a screen is staged smaller, by a whole factor so
    // each output pixel is a plain block mean. It is only ever drawn scaled
    // down into a panel, and at full size its copy, conversion and texture
    // upload cost about 8 ms of GPU a 4000x3000 pair -- the margin the
    // capture needed to hold 28 fps (MEASURED 2026-11-02).
    const int factor = (image.width + kMaxStagedWidth - 1) / kMaxStagedWidth;
    const int out_w = image.width / factor;
    const int out_h = image.height / factor;
    const std::size_t pitch = factor == 1 ? static_cast<std::size_t>(image.stride)
                                          : static_cast<std::size_t>(out_w) * 3;
    const std::size_t capacity = pitch * out_h;
    if (capacity > texture->staged_bytes[slot]) {
        if (texture->staged[slot]) cudaFree(texture->staged[slot]);
        texture->staged[slot] = nullptr;
        texture->staged_bytes[slot] = 0;
        texture->staged_image[slot] = CudaImageBuffer{};
        if (cudaMalloc(&texture->staged[slot], capacity) != cudaSuccess) return false;
        texture->staged_bytes[slot] = capacity;
    }
    if (factor == 1) {
        // Up to the last pixel of the last row: the source's allocation need
        // not pad that row out to the full pitch.
        const std::size_t bytes = pitch * (image.height - 1) + image.width * 3;
        if (cudaMemcpy(texture->staged[slot], image.data, bytes,
                       cudaMemcpyDeviceToDevice) != cudaSuccess)
            return false;
    } else {
        const dim3 block(32, 8);
        const dim3 grid((out_w + block.x - 1) / block.x, (out_h + block.y - 1) / block.y);
        downscaleBgr<<<grid, block>>>(static_cast<const uint8_t*>(image.data),
                                      static_cast<std::size_t>(image.stride),
                                      static_cast<uint8_t*>(texture->staged[slot]), pitch,
                                      out_w, out_h, factor);
        // Finished before the slot is published, as the copy above is.
        if (cudaGetLastError() != cudaSuccess || cudaStreamSynchronize(nullptr) != cudaSuccess)
            return false;
    }
    texture->staged_image[slot] = image;
    texture->staged_image[slot].data = texture->staged[slot];
    texture->staged_image[slot].width = out_w;
    texture->staged_image[slot].height = out_h;
    texture->staged_image[slot].stride = static_cast<int>(pitch);

    // Publish only now: the copy above is finished before anything points at
    // the slot, so a reader never sees one half written. Then pick the next
    // slot to fill -- neither what was just published nor what GL is reading.
    std::lock_guard<std::mutex> lock(texture->staged_mutex);
    texture->staged_ready = slot;
    for (int i = 1; i <= CudaGlTexture::kStagedSlots; ++i) {
        const int candidate = (slot + i) % CudaGlTexture::kStagedSlots;
        if (candidate != texture->staged_ready && candidate != texture->staged_in_use) {
            texture->staged_write = candidate;
            break;
        }
    }
    return true;
}

bool uploadStagedBgr(CudaGlTexture* texture, GLuint gl_texture, int* width, int* height) {
    if (!texture) return false;
    int slot = -1;
    {
        std::lock_guard<std::mutex> lock(texture->staged_mutex);
        slot = texture->staged_ready;
        if (slot < 0) return false;
        // Claim it for the upload, so the producer fills a different one. The
        // claim is what makes the third slot earn its place: without it a
        // stage could land on the slot being read.
        texture->staged_in_use = slot;
        if (texture->staged_write == slot) {
            for (int i = 1; i <= CudaGlTexture::kStagedSlots; ++i) {
                const int candidate = (slot + i) % CudaGlTexture::kStagedSlots;
                if (candidate != texture->staged_ready) {
                    texture->staged_write = candidate;
                    break;
                }
            }
        }
    }
    const bool ok = uploadCudaBgr(texture, gl_texture, texture->staged_image[slot]);
    if (ok) {
        if (width) *width = texture->staged_image[slot].width;
        if (height) *height = texture->staged_image[slot].height;
    }
    {
        std::lock_guard<std::mutex> lock(texture->staged_mutex);
        texture->staged_in_use = -1;
    }
    return ok;
}

bool downloadCudaDepth(const CudaImageBuffer& image, void* dst, size_t dst_stride) {
    if (image.empty() || image.format != PixelFormat::Z16 || dst == nullptr) return false;
    const size_t row_bytes = static_cast<size_t>(image.width) * sizeof(uint16_t);
    if (dst_stride < row_bytes) return false;
    return cudaMemcpy2D(dst, dst_stride, image.data,
                        static_cast<size_t>(image.stride), row_bytes,
                        static_cast<size_t>(image.height),
                        cudaMemcpyDeviceToHost) == cudaSuccess;
}

size_t cudaGlTextureBytes(const CudaGlTexture* texture, size_t* staged_bytes, int* staged_count) {
    if (staged_bytes) *staged_bytes = 0;
    if (staged_count) *staged_count = 0;
    if (!texture) return 0;
    for (int i = 0; i < CudaGlTexture::kStagedSlots; ++i) {
        if (!texture->staged[i]) continue;
        if (staged_bytes) *staged_bytes += texture->staged_bytes[i];
        if (staged_count) ++*staged_count;
    }
    return texture->pbo ? static_cast<size_t>(texture->width) * texture->height * sizeof(uchar4)
                        : 0;
}

bool uploadCudaDepth(CudaGlTexture* texture, GLuint gl_texture,
                     const CudaImageBuffer& image, float depth_scale,
                     float min_depth_m, float max_depth_m) {
    if (image.empty() || image.format != PixelFormat::Z16) return false;
    uchar4* mapped = nullptr;
    if (!prepare(texture, gl_texture, image.width, image.height, &mapped)) return false;
    const dim3 block(32, 8);
    const dim3 grid((image.width + block.x - 1) / block.x,
                    (image.height + block.y - 1) / block.y);
    depthToRgba<<<grid, block>>>(static_cast<const uint8_t*>(image.data), image.stride,
                                 mapped, image.width, image.height, depth_scale,
                                 min_depth_m, max_depth_m);
    return finish(texture, gl_texture);
}

} // namespace detail
} // namespace viewer
} // namespace cndcam
