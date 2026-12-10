// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "cndcam/calc_depth_factory.hpp"
#include "backends/sgbm_stereo_backend.hpp"
#include "backends/sgbm_cuda.hpp"
#if defined(CNDCAM_HAS_NSDNET)
#include "backends/nsdnet_stereo_backend.hpp"
#endif
#include <iostream>

namespace cndcam {

std::unique_ptr<ICalcDepth> createCalcDepth(std::string_view backend) {
    if (backend == "sgbm") {
        // SGBM: rectified left/right -> software disparity -> metric depth.
        // Temporary production backend until the AI depth model arrives.
        return std::make_unique<SgbmStereoBackend>();
    }
    if (backend == "nsdnet" || backend == "ai" || backend == "external") {
        // NSDNet: rectified left/right -> TensorRT disparity -> metric depth.
#if defined(CNDCAM_HAS_NSDNET)
        return std::make_unique<NsdnetStereoBackend>();
#else
        CNDCAM_LOG_WARN("createCalcDepth", "NSDNet (TensorRT) backend was not enabled at build time");
        return nullptr;
#endif
    }
    CNDCAM_LOG_WARN("createCalcDepth", "unknown backend: " << backend);
    return nullptr;
}

bool sgbmCudaAvailable() { return detail::SgbmCuda::available(); }

} // namespace cndcam
