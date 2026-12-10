// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// depth_metrics: verify metric computation and percentile-based evaluation.
#include "cndcam/depth_metrics.hpp"
#include "check.hpp"
#include <vector>
#include <cstdint>

using namespace cndcam;

static ImageBuffer makeZ16(const std::vector<uint16_t>& buf, int w, int h) {
    ImageBuffer b;
    b.data   = reinterpret_cast<const uint8_t*>(buf.data());
    b.width  = w;
    b.height = h;
    b.stride = w * 2;
    b.format = PixelFormat::Z16;
    return b;
}

NXTEST_CASE(depth_metrics) {
    const double scale = 0.001; // 1 unit = 1mm

    // 1) Uniform 1000 (=1 m): all metrics are 1.0, stddev is 0, PASS.
    {
        std::vector<uint16_t> buf(100, 1000);
        auto m = computeDepthMetrics(makeZ16(buf, 10, 10), scale);
        CHECK(m.total_pixels == 100);
        CHECK(m.valid_pixels == 100);
        CHECK_NEAR(m.valid_ratio, 1.0, 1e-9);
        CHECK_NEAR(m.mean_m,   1.0, 1e-9);
        CHECK_NEAR(m.median_m, 1.0, 1e-9);
        CHECK_NEAR(m.p01_m,    1.0, 1e-9);
        CHECK_NEAR(m.p99_m,    1.0, 1e-9);
        CHECK_NEAR(m.stddev_m, 0.0, 1e-9);
        CHECK(evaluate(m, {}).pass);
    }

    // 2) Half invalid (0): valid_ratio is 0.5 and the valid samples average 2 m.
    {
        std::vector<uint16_t> buf(100, 0);
        for (int i = 0; i < 50; ++i) buf[i] = 2000;
        auto m = computeDepthMetrics(makeZ16(buf, 10, 10), scale);
        CHECK_NEAR(m.valid_ratio, 0.5, 1e-9);
        CHECK_NEAR(m.mean_m, 2.0, 1e-9);
    }

    // 3) One outlier (20 m): max is 20 m, but p99 is 1 m, so percentile evaluation passes.
    {
        std::vector<uint16_t> buf(100, 1000);
        buf[99] = 20000; // 20 m, beyond the 16 m range.
        auto m = computeDepthMetrics(makeZ16(buf, 10, 10), scale);
        CHECK_NEAR(m.max_m, 20.0, 1e-9);
        CHECK(m.p99_m <= 1.0 + 1e-9);   // Ignore a small number of outliers.
        CHECK(evaluate(m, {}).pass);    // This would fail if absolute max were used.
    }

    // 4) All zero (invalid): FAIL.
    {
        std::vector<uint16_t> buf(100, 0);
        auto m = computeDepthMetrics(makeZ16(buf, 10, 10), scale);
        CHECK(m.valid_pixels == 0);
        CHECK(!evaluate(m, {}).pass);
    }

    // 5) 10% valid: below the default min_valid of 0.3, so FAIL.
    {
        std::vector<uint16_t> buf(100, 0);
        for (int i = 0; i < 10; ++i) buf[i] = 1000;
        auto m = computeDepthMetrics(makeZ16(buf, 10, 10), scale);
        CHECK_NEAR(m.valid_ratio, 0.1, 1e-9);
        CHECK(!evaluate(m, {}).pass);
    }

    // 6) Empty buffer: all metrics are zero, so FAIL.
    {
        ImageBuffer empty;
        auto m = computeDepthMetrics(empty, scale);
        CHECK(m.total_pixels == 0);
        CHECK(!evaluate(m, {}).pass);
    }

    return nxtest::report("depth_metrics");
}
