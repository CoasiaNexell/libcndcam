// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Host <-> device parity for the disparity filters (V2): the same synthetic
// inputs through cndcam/disparity_filter.hpp and disparity_filter_cuda.hpp.
// Integer-valued results (validity masks, hole runs, block picks, depth
// units) must match exactly; float values within kValueTol. Exits 77 (skip)
// without a CUDA device.
#include "check.hpp"

#include "cndcam/disparity_filter.hpp"
#include "cndcam/disparity_filter_cuda.hpp"

#include <opencv2/core.hpp>

#include <cstdint>
#include <cstdio>
#include <functional>
#include <random>

namespace df = cndcam::depthfilter;
namespace dc = cndcam::depthfilter::cuda;

namespace {

constexpr double kValueTol = 1e-3;   // px; values are tens of px

// A scene with planes, a slanted surface, edges, holes, impulses and noise.
cv::Mat makeScene(int w, int h, unsigned seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<float> noise(0.0f, 0.4f);
    std::uniform_real_distribution<float> u(0.0f, 1.0f);
    cv::Mat d(h, w, CV_32FC1);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            float v = x < w / 3 ? 30.0f + 0.02f * x : (y < h / 2 ? 80.0f : 45.0f + 0.01f * y);
            v += noise(rng);
            if (u(rng) < 0.04f) v = 0.0f;
            if (u(rng) < 0.01f) v += 25.0f;
            d.at<float>(y, x) = v;
        }
    d(cv::Rect(w / 2, h / 3, w / 10, h / 8)).setTo(0.0f);
    return d;
}

// Masks equal, values within tolerance. Reports the first difference.
bool same(const cv::Mat& host, const cv::Mat& dev, const char* what) {
    if (host.size() != dev.size() || host.type() != dev.type()) {
        std::printf("  %s: shape differs\n", what);
        return false;
    }
    int mask_diff = 0;
    double max_diff = 0.0;
    for (int y = 0; y < host.rows; ++y)
        for (int x = 0; x < host.cols; ++x) {
            const double a = host.type() == CV_32FC1 ? host.at<float>(y, x) : host.at<uint16_t>(y, x);
            const double b = dev.type() == CV_32FC1 ? dev.at<float>(y, x) : dev.at<uint16_t>(y, x);
            if ((a == 0.0) != (b == 0.0)) { ++mask_diff; continue; }
            max_diff = std::max(max_diff, std::fabs(a - b));
        }
    const double tol = host.type() == CV_32FC1 ? kValueTol : 0.0;
    std::printf("  %-34s mask diff %d, max value diff %.3g\n", what, mask_diff, max_diff);
    return mask_diff == 0 && max_diff <= tol;
}

// Runs `host` on a copy and `dev` on an upload of the same input, compares.
void inPlace(const char* what, const cv::Mat& in, const std::function<cndcam::Status(cv::Mat&)>& host,
             const std::function<cndcam::Status(cv::cuda::GpuMat&)>& dev) {
    cv::Mat h = in.clone();
    CHECK(host(h).ok());
    cv::cuda::GpuMat g(in);
    CHECK(dev(g).ok());
    cv::Mat back;
    g.download(back);
    CHECK(same(h, back, what));
}

} // namespace

NXTEST_CASE(disparity_filter_cuda) {
    if (!dc::available()) {
        std::printf("[SKIP] disparity_filter_cuda: no CUDA device\n");
        return 77;
    }
    const cv::Mat d = makeScene(641, 363, 1);   // odd sizes on purpose
    const df::DispScale scale{28000.0};

    {   // Conversions: exact.
        cv::Mat z;
        CHECK(df::toDepth(d, scale, 0.001, z).ok());
        cv::cuda::GpuMat gd(d), gz;
        CHECK(dc::toDepth(gd, scale, 0.001, gz).ok());
        cv::Mat zb;
        gz.download(zb);
        CHECK(same(z, zb, "toDepth"));
        cv::Mat dh;
        CHECK(df::toDisparity(z, 0.001, scale, dh).ok());
        cv::cuda::GpuMat gdd;
        CHECK(dc::toDisparity(cv::cuda::GpuMat(z), 0.001, scale, gdd).ok());
        cv::Mat db;
        gdd.download(db);
        CHECK(cv::countNonZero(dh != db) == 0);
    }

    for (float diff : {0.5f, 2.0f})
        for (int width : {0, 6, 16}) {
            df::HoleFillParams p;
            p.max_diff_px = diff;
            p.max_width = width;
            char name[64];
            std::snprintf(name, sizeof(name), "holeFill diff=%.1f width=%d", diff, width);
            inPlace(name, d, [&](cv::Mat& m) { return df::holeFill(m, p); },
                    [&](cv::cuda::GpuMat& m) { return dc::holeFill(m, p); });
        }

    inPlace("threshold", d, [&](cv::Mat& m) { return df::threshold(m, scale, 0.4, 0.9); },
            [&](cv::cuda::GpuMat& m) { return dc::threshold(m, scale, 0.4, 0.9); });

    for (int it : {1, 4}) {
        df::EdgePreservingParams p;
        p.iterations = it;
        inPlace("edgePreserving", d, [&](cv::Mat& m) { return df::edgePreserving(m, p); },
                [&](cv::cuda::GpuMat& m) { return dc::edgePreserving(m, p); });
    }

    for (int f : {2, 3, 4}) {
        cv::Mat hs;
        CHECK(df::decimate(d, f, hs).ok());
        cv::cuda::GpuMat gs;
        CHECK(dc::decimate(cv::cuda::GpuMat(d), f, gs).ok());
        cv::Mat bs;
        gs.download(bs);
        CHECK(same(hs, bs, "decimate"));

        CHECK(df::subsample(d, f, hs).ok());
        CHECK(dc::subsample(cv::cuda::GpuMat(d), f, gs).ok());
        gs.download(bs);
        CHECK(same(hs, bs, "subsample"));

        df::ApplySubsampledParams ap;
        ap.fill_holes = f == 3;
        inPlace("applySubsampled", d, [&](cv::Mat& m) { return df::applySubsampled(m, hs, f, ap); },
                [&](cv::cuda::GpuMat& m) { return dc::applySubsampled(m, cv::cuda::GpuMat(hs), f, ap); });
    }

    {   // Temporal over a sequence, including holes and a jump.
        df::TemporalFilter th;
        dc::TemporalFilter tg;
        bool ok = true;
        for (unsigned i = 0; i < 8; ++i) {
            cv::Mat frame = makeScene(d.cols, d.rows, 100 + i);
            if (i == 5) frame += 20.0f;
            cv::Mat h = frame.clone();
            CHECK(th.process(h).ok());
            cv::cuda::GpuMat g(frame);
            CHECK(tg.process(g).ok());
            cv::Mat b;
            g.download(b);
            ok = same(h, b, "TemporalFilter frame") && ok;
        }
        CHECK(ok);
    }

    // Parameter checks are shared with the host.
    cv::cuda::GpuMat g(d);
    df::HoleFillParams bad;
    bad.max_diff_px = -1.0f;
    CHECK(dc::holeFill(g, bad).code() == cndcam::StatusCode::InvalidParam);

    return nxtest::report("disparity_filter_cuda");
}
