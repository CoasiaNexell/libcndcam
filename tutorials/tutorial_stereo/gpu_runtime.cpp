// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "gpu_runtime.hpp"

#if defined(CNDCAM_TUTORIAL_CUDA_RUNTIME)
// CMake defines this only when CUDA::cudart is available. Other tutorial input
// modes can still compile without CUDA headers; camera/before_isp rejects it.
#include <cuda_runtime_api.h>
#endif

bool cudaRuntimeLinked() {
#if defined(CNDCAM_TUTORIAL_CUDA_RUNTIME)
    return true;
#else
    return false;
#endif
}

bool synchronizeCudaDevice() {
#if defined(CNDCAM_TUTORIAL_CUDA_RUNTIME)
    // NSDNet uses a non-default TensorRT stream; wait for all output kernels,
    // not just default-stream work, before timing or recycling input slots.
    return cudaDeviceSynchronize() == cudaSuccess;
#else
    return false;
#endif
}
