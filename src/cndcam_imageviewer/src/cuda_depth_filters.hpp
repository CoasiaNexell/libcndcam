// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "cndcam/image_buffer.hpp"
#include "disparity_chain.hpp"

#include <cstddef>

namespace cndcam {
namespace viewer {
namespace detail {

// The panels' post-processing for a frame that arrives on the device: depth
// through cndcam_depthfilter's device filters with the same settings and order
// as the host path (disparity_chain.hpp), colour decimation and rotation as the
// worker does them. Results live in device memory this object owns, so the
// producer's buffers are only read.
//
// Everything runs on the legacy default stream, like the rest of the viewer's
// device work: the frame it reads may still be being written on a blocking
// stream (the depth engine's), and the default stream is what orders the two.
// GL thread only.

struct ColorFilterSettings {
    bool decimation = false;
    int decimation_magnitude = 2;
    int rotation = 0;

    bool any() const { return decimation || rotation != 0; }
};

struct CudaFilters;
CudaFilters* createCudaFilters();
void destroyCudaFilters(CudaFilters* filters);

// Z16 in, Z16 out (smaller when decimation is on). `out` views memory the filters own and
// stays valid until the next call. The Status names the failing step.
Status filterCudaDepth(CudaFilters* filters, const CudaImageBuffer& depth, double depth_scale,
                       const depthfilter::DispScale& scale, const DispFilterSettings& settings,
                       CudaImageBuffer* out);
// BGR8 in, BGR8 out; the same contract.
bool filterCudaColor(CudaFilters* filters, const CudaImageBuffer& color,
                     const ColorFilterSettings& settings, CudaImageBuffer* out);

// Device memory the filters hold: working planes and the temporal state.
std::size_t cudaFiltersBytes(const CudaFilters* filters, int* count);

} // namespace detail
} // namespace viewer
} // namespace cndcam
