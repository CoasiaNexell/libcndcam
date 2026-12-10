// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "cndcam/image_buffer.hpp"

namespace cndcam {
namespace viewer {
namespace detail {

struct CudaGlTexture;
CudaGlTexture* createCudaGlTexture();
void destroyCudaGlTexture(CudaGlTexture* texture);
// The host path has given the GL texture another size: the next upload sizes
// it again, even when the device image is the size it last was.
void cudaGlTextureResized(CudaGlTexture* texture);
bool uploadCudaBgr(CudaGlTexture* texture, unsigned int gl_texture,
                   const CudaImageBuffer& image);
// Copies a BGR8 image into device memory the texture owns, for a source that
// only lends its buffers for a frame or two -- reduced by a whole factor when
// it is wider than a screen, so the staged size can be smaller than the
// image's. No GL; any thread, as long as uploadStagedBgr() on the same
// texture is not running at the same time.
bool stageCudaBgr(CudaGlTexture* texture, const CudaImageBuffer& image);
// uploadCudaBgr() on the staged copy. GL thread.
bool uploadStagedBgr(CudaGlTexture* texture, unsigned int gl_texture,
                     int* width, int* height);
bool uploadCudaDepth(CudaGlTexture* texture, unsigned int gl_texture,
                     const CudaImageBuffer& image, float depth_scale,
                     float min_depth_m, float max_depth_m);
// A Z16 depth image back to the host, row by row. The device path draws depth
// without ever reading a pixel, so this exists for the one thing that has to:
// the distance under the cursor. No GL and no texture -- it is a plain copy.
bool downloadCudaDepth(const CudaImageBuffer& image, void* dst, size_t dst_stride);
// Device memory the texture holds: its pixel buffer, and the copies
// stageCudaBgr() keeps (0 when the texture has never been staged into).
size_t cudaGlTextureBytes(const CudaGlTexture* texture, size_t* staged_bytes, int* staged_count);

} // namespace detail
} // namespace viewer
} // namespace cndcam
