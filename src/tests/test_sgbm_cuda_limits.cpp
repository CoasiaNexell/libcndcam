// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
//
// When the SGBM backend's CUDA path drops 8 paths to 4: the size the matcher
// actually sees (after the downscale) and its disparity count against the
// 8-path buffer limit. Plain arithmetic, so it runs without CUDA.
#include "check.hpp"
#include "backends/sgbm_cuda_limits.hpp"

using cndcam::detail::sgbmCudaEightPathsFit;
using cndcam::detail::sgbmCudaMatchSize;

namespace {

bool fitsAt(int w, int h, double downscale, int disparities) {
    int mw = 0, mh = 0;
    sgbmCudaMatchSize(w, h, downscale, mw, mh);
    return sgbmCudaEightPathsFit(mw, mh, disparities);
}

}  // namespace

NXTEST_CASE(sgbm_cuda_limits) {
    // 128 disparities: 1920x1080 is just under INT_MAX, the CNS modes above it over.
    CHECK(sgbmCudaEightPathsFit(1920, 1080, 128));
    CHECK(!sgbmCudaEightPathsFit(1920, 1440, 128));
    CHECK(!sgbmCudaEightPathsFit(2000, 1500, 128));
    CHECK(sgbmCudaEightPathsFit(1280, 720, 128));
    // 64 disparities halve the buffer; 256 double it.
    CHECK(sgbmCudaEightPathsFit(2000, 1500, 64));
    CHECK(!sgbmCudaEightPathsFit(1920, 1080, 256));
    CHECK(sgbmCudaEightPathsFit(1280, 720, 256));
    // The boundary itself: 2^31 - 1 entries fit, one row more does not.
    CHECK(sgbmCudaEightPathsFit(1, 2097151, 128));      // 2147482624
    CHECK(!sgbmCudaEightPathsFit(1, 2097152, 128));     // 2147483648
    // No int overflow in the product itself.
    CHECK(!sgbmCudaEightPathsFit(65535, 65535, 256));

    // The downscale decides the size matched.
    int mw = 0, mh = 0;
    sgbmCudaMatchSize(2000, 1500, 0.5, mw, mh);
    CHECK(mw == 1000 && mh == 750);
    sgbmCudaMatchSize(1920, 1440, 1.0, mw, mh);
    CHECK(mw == 1920 && mh == 1440);
    sgbmCudaMatchSize(1921, 1081, 0.5, mw, mh);         // rounds as cv::resize does
    CHECK(mw == 961 && mh == 541);
    CHECK(fitsAt(2000, 1500, 0.5, 128));
    CHECK(fitsAt(1920, 1440, 0.5, 128));
    CHECK(!fitsAt(1920, 1440, 1.0, 128));
    CHECK(fitsAt(1920, 1440, 0.5, 256));                // 960x720x256x8
    CHECK(!fitsAt(2000, 1500, 0.75, 256));
    return nxtest::report("sgbm_cuda_limits");
}
