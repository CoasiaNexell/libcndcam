// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/export.hpp"
#include "cndcam/icalc_depth.hpp"
#include <memory>
#include <string_view>

namespace cndcam {

// backend: "sgbm"     - Actual SGBM depth computation (rectified pair to disparity
//                       to distance; temporary until the AI model is available).
//          "external" - Wrapper for an external team's algorithm (AI model);
//                       planned for later and currently returns nullptr.
// Unknown backends return nullptr.
CNDCAM_API std::unique_ptr<ICalcDepth> createCalcDepth(std::string_view backend = "sgbm");

// Whether the "sgbm" backend computes on CUDA here: this build has the CUDA
// path (CNDCAM_WITH_CUDA and OpenCV's cudastereo module) and a CUDA device is
// present. For information; the backend decides by itself.
CNDCAM_API bool sgbmCudaAvailable();

} // namespace cndcam
