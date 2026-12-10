// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Unit tests for the disparity-domain filters in cndcam_depthfilter
// (cndcam/disparity_filter.hpp). Synthetic inputs only; no device, no files.
#include "check.hpp"

#include "cndcam/disparity_filter.hpp"

#include <opencv2/core.hpp>

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace df = cndcam::depthfilter;

namespace {

void testScale() {
    const df::DispScale s = df::DispScale::fromCalibration(1000.0, 0.02);
    CHECK_NEAR(s.fb_px_mm, 20000.0, 1e-9);
    CHECK(s.valid());
    CHECK(!df::DispScale{}.valid());
}

void testToDisparity() {
    const df::DispScale s{20000.0};
    cv::Mat z(2, 3, CV_16UC1);
    z.at<uint16_t>(0, 0) = 1000;   // 1 m -> 20 px
    z.at<uint16_t>(0, 1) = 0;      // invalid stays invalid
    z.at<uint16_t>(0, 2) = 400;    // 0.4 m -> 50 px
    z.at<uint16_t>(1, 0) = 1;
    z.at<uint16_t>(1, 1) = 65535;
    z.at<uint16_t>(1, 2) = 2000;
    cv::Mat d;
    CHECK(df::toDisparity(z, 0.001, s, d).ok());
    CHECK(d.type() == CV_32FC1 && d.size() == z.size());
    CHECK_NEAR(d.at<float>(0, 0), 20.0, 1e-5);
    CHECK(d.at<float>(0, 1) == 0.0f);
    CHECK_NEAR(d.at<float>(0, 2), 50.0, 1e-5);
    CHECK_NEAR(d.at<float>(1, 0), 20000.0, 1e-2);
    CHECK_NEAR(d.at<float>(1, 2), 10.0, 1e-5);

    // A depth unit of 0.1 mm: raw 10000 = 1 m = 20 px.
    cv::Mat z2(1, 1, CV_16UC1, cv::Scalar(10000));
    CHECK(df::toDisparity(z2, 0.0001, s, d).ok());
    CHECK_NEAR(d.at<float>(0, 0), 20.0, 1e-5);
}

void testToDepth() {
    const df::DispScale s{20000.0};
    cv::Mat d(1, 6, CV_32FC1);
    d.at<float>(0, 0) = 20.0f;      // 1000 mm
    d.at<float>(0, 1) = 0.0f;       // invalid
    d.at<float>(0, 2) = -3.0f;      // invalid
    d.at<float>(0, 3) = std::numeric_limits<float>::quiet_NaN();
    d.at<float>(0, 4) = 0.1f;       // 200000 mm: does not fit in 16 bits
    d.at<float>(0, 5) = 30.0f;      // 666.67 mm -> 667
    cv::Mat z;
    CHECK(df::toDepth(d, s, 0.001, z).ok());
    CHECK(z.type() == CV_16UC1 && z.size() == d.size());
    CHECK(z.at<uint16_t>(0, 0) == 1000);
    CHECK(z.at<uint16_t>(0, 1) == 0);
    CHECK(z.at<uint16_t>(0, 2) == 0);
    CHECK(z.at<uint16_t>(0, 3) == 0);
    CHECK(z.at<uint16_t>(0, 4) == 0);
    CHECK(z.at<uint16_t>(0, 5) == 667);
}

void testRoundTrip() {
    // Every 16-bit depth from 100 mm to 20 m comes back unchanged.
    const df::DispScale s = df::DispScale::fromCalibration(1400.0, 0.02);
    cv::Mat z(1, 19901, CV_16UC1);
    for (int i = 0; i < z.cols; ++i) z.at<uint16_t>(0, i) = static_cast<uint16_t>(100 + i);
    cv::Mat d, back;
    CHECK(df::toDisparity(z, 0.001, s, d).ok());
    CHECK(df::toDepth(d, s, 0.001, back).ok());
    CHECK(cv::countNonZero(z != back) == 0);
}

void testBadInput() {
    const df::DispScale s{20000.0};
    cv::Mat out;
    CHECK(df::toDisparity(cv::Mat(), 0.001, s, out).code() == cndcam::StatusCode::InvalidParam);
    CHECK(df::toDisparity(cv::Mat(2, 2, CV_32FC1), 0.001, s, out).code() == cndcam::StatusCode::InvalidParam);
    CHECK(df::toDisparity(cv::Mat(2, 2, CV_16UC1), 0.0, s, out).code() == cndcam::StatusCode::InvalidParam);
    CHECK(df::toDisparity(cv::Mat(2, 2, CV_16UC1), 0.001, df::DispScale{}, out).code() ==
          cndcam::StatusCode::InvalidParam);
    CHECK(df::toDepth(cv::Mat(2, 2, CV_16UC1), s, 0.001, out).code() == cndcam::StatusCode::InvalidParam);
    CHECK(df::toDepth(cv::Mat(2, 2, CV_32FC1), s, -1.0, out).code() == cndcam::StatusCode::InvalidParam);
}

cv::Mat flat(int w, int h, float v) { return cv::Mat(h, w, CV_32FC1, cv::Scalar(v)); }

bool near(float a, float b) { return std::fabs(a - b) < 1e-4f; }

cv::Mat row(std::initializer_list<float> v) {
    cv::Mat m(1, static_cast<int>(v.size()), CV_32FC1);
    int i = 0;
    for (float f : v) m.at<float>(0, i++) = f;
    return m;
}

void testHoleFill() {
    // Sides within max_diff_px: a ramp between them.
    cv::Mat d = row({50, 0, 0, 0, 51});
    CHECK(df::holeFill(d).ok());
    CHECK(near(d.at<float>(0, 1), 50.25f) && near(d.at<float>(0, 2), 50.5f) && near(d.at<float>(0, 3), 50.75f));

    // Sides further apart: the farther (smaller) side.
    d = row({50, 0, 0, 52});
    CHECK(df::holeFill(d).ok());
    CHECK(d.at<float>(0, 1) == 50.0f && d.at<float>(0, 2) == 50.0f);
    d = row({60, 0, 0, 52});
    CHECK(df::holeFill(d).ok());
    CHECK(d.at<float>(0, 1) == 52.0f);
    df::HoleFillParams wide;
    wide.max_diff_px = 2.0f;
    d = row({50, 0, 52});
    CHECK(df::holeFill(d, wide).ok());
    CHECK(near(d.at<float>(0, 1), 51.0f));

    // Runs touching the border are not filled.
    d = row({0, 0, 50, 50, 0});
    CHECK(df::holeFill(d).ok());
    CHECK(d.at<float>(0, 0) == 0.0f && d.at<float>(0, 4) == 0.0f);

    // max_width: default 16; 0 = any length.
    d = cv::Mat(1, 20, CV_32FC1, cv::Scalar(0.0f));
    d.at<float>(0, 0) = 50.0f; d.at<float>(0, 19) = 50.0f;   // a run of 18
    CHECK(df::holeFill(d).ok());
    CHECK(d.at<float>(0, 9) == 0.0f);
    df::HoleFillParams any;
    any.max_width = 0;
    CHECK(df::holeFill(d, any).ok());
    CHECK(near(d.at<float>(0, 9), 50.0f));
    d = row({50, 0, 0, 0, 50, 0, 50});
    df::HoleFillParams narrow;
    narrow.max_width = 2;
    CHECK(df::holeFill(d, narrow).ok());
    CHECK(d.at<float>(0, 1) == 0.0f && d.at<float>(0, 5) == 50.0f);

    // Columns after rows: a hole open to the left and right border in its row
    // is filled from above and below.
    d = cv::Mat(5, 3, CV_32FC1, cv::Scalar(40.0f));
    d.row(2).setTo(0.0f);
    CHECK(df::holeFill(d).ok());
    CHECK(near(d.at<float>(2, 0), 40.0f) && near(d.at<float>(2, 2), 40.0f));
    // ... and a ramp vertically too.
    d = cv::Mat(5, 1, CV_32FC1, cv::Scalar(0.0f));
    d.at<float>(0, 0) = 40.0f; d.at<float>(4, 0) = 40.8f;
    CHECK(df::holeFill(d).ok());
    CHECK(near(d.at<float>(2, 0), 40.4f));

    narrow.max_width = -1;
    CHECK(df::holeFill(d, narrow).code() == cndcam::StatusCode::InvalidParam);
}

void testDecimate() {
    cv::Mat d(480, 640, CV_32FC1);
    for (int y = 0; y < d.rows; ++y)
        for (int x = 0; x < d.cols; ++x) d.at<float>(y, x) = 1000.0f * y + x + 1;
    struct Case { int f, w, h; };
    for (const Case c : {Case{2, 320, 240}, Case{3, 212, 160}, Case{4, 160, 120}, Case{8, 80, 60}}) {
        cv::Mat out;
        CHECK(df::decimate(d, c.f, out).ok());
        CHECK(out.cols == c.w && out.rows == c.h);
        const int o = c.f / 2;
        CHECK(out.at<float>(0, 0) == d.at<float>(o, o));
        CHECK(out.at<float>(c.h - 1, c.w - 1) == d.at<float>((c.h - 1) * c.f + o, (c.w - 1) * c.f + o));
    }
    cv::Mat out;
    CHECK(df::decimate(d, 1, out).ok() && out.size() == d.size());
    CHECK(df::decimate(d, 9, out).code() == cndcam::StatusCode::InvalidParam);
    CHECK(df::decimate(cv::Mat(4, 4, CV_32FC1, cv::Scalar(1)), 8, out).code() ==
          cndcam::StatusCode::InvalidParam);
}

void testThreshold() {
    const df::DispScale s{20000.0};
    // 20 px = 1 m, 40 px = 0.5 m, 10 px = 2 m, 5 px = 4 m.
    cv::Mat d = row({40, 20, 10, 5, 0});
    CHECK(df::threshold(d, s, 0.5, 2.0).ok());
    CHECK(d.at<float>(0, 0) == 40.0f && d.at<float>(0, 1) == 20.0f && d.at<float>(0, 2) == 10.0f);
    CHECK(d.at<float>(0, 3) == 0.0f);
    d = row({40, 20, 10, 5});
    CHECK(df::threshold(d, s, 0.6, 0.0).ok());   // no far limit
    CHECK(d.at<float>(0, 0) == 0.0f && d.at<float>(0, 3) == 5.0f);
    CHECK(df::threshold(d, s, 2.0, 1.0).code() == cndcam::StatusCode::InvalidParam);
    CHECK(df::threshold(d, s, -1.0, 1.0).code() == cndcam::StatusCode::InvalidParam);
}

void testEdgePreserving() {
    // Small bumps are pulled in, a 100 px edge does not move, holes stay.
    cv::Mat d(20, 40, CV_32FC1);
    for (int y = 0; y < d.rows; ++y)
        for (int x = 0; x < d.cols; ++x) d.at<float>(y, x) = x < 20 ? 200.0f : 100.0f;
    d.at<float>(10, 5) = 202.0f;
    d.at<float>(3, 30) = 0.0f;
    df::EdgePreservingParams p;
    p.iterations = 3;
    CHECK(df::edgePreserving(d, p).ok());
    CHECK(d.at<float>(10, 5) < 201.0f && d.at<float>(10, 5) > 200.0f);
    CHECK(std::fabs(d.at<float>(10, 19) - 200.0f) < 1e-3);
    CHECK(std::fabs(d.at<float>(10, 20) - 100.0f) < 1e-3);
    CHECK(d.at<float>(3, 30) == 0.0f);
    CHECK(std::fabs(d.at<float>(3, 31) - 100.0f) < 1e-6);   // a hole pulls nothing

    // One step, by hand: centre 10, right neighbour 12, others 10.
    cv::Mat s = flat(3, 3, 10.0f);
    s.at<float>(1, 2) = 12.0f;
    df::EdgePreservingParams one;
    CHECK(df::edgePreserving(s, one).ok());
    const float expect = 10.0f + 0.1f * std::exp(-4.0f / (3.84f * 3.84f)) * 2.0f;
    CHECK_NEAR(s.at<float>(1, 1), expect, 1e-5);

    p = {};
    p.lambda = 0.3f;
    CHECK(df::edgePreserving(d, p).code() == cndcam::StatusCode::InvalidParam);
    p = {};
    p.iterations = 0;
    CHECK(df::edgePreserving(d, p).code() == cndcam::StatusCode::InvalidParam);
}

void testSubsample() {
    cv::Mat d(7, 10, CV_32FC1, cv::Scalar(10.0f));
    d.at<float>(0, 0) = 50.0f;            // one stray value in the first 3x3 block
    d(cv::Rect(3, 0, 3, 3)).setTo(0.0f);  // a fully invalid block
    d.at<float>(6, 9) = 30.0f;            // the partial corner block (1 x 1)
    cv::Mat small;
    CHECK(df::subsample(d, 3, small).ok());
    CHECK(small.cols == 4 && small.rows == 3);
    CHECK(small.at<float>(0, 0) == 10.0f);
    CHECK(small.at<float>(0, 1) == 0.0f);
    CHECK(small.at<float>(2, 3) == 30.0f);
    CHECK(df::subsample(d, 1, small).code() == cndcam::StatusCode::InvalidParam);
}

void testApplySubsampled() {
    // A noisy plane gets the smooth small map; an edge pixel far from it
    // keeps its own value; holes stay unless fill_holes.
    cv::Mat d(12, 12, CV_32FC1, cv::Scalar(20.0f));
    d.at<float>(5, 5) = 20.5f;
    d.at<float>(6, 6) = 40.0f;
    d.at<float>(2, 2) = 0.0f;
    cv::Mat small(4, 4, CV_32FC1, cv::Scalar(20.0f));
    cv::Mat full = d.clone();
    CHECK(df::applySubsampled(full, small, 3).ok());
    CHECK(full.at<float>(5, 5) == 20.0f);
    CHECK(full.at<float>(6, 6) == 40.0f);
    CHECK(full.at<float>(2, 2) == 0.0f);
    full = d.clone();
    df::ApplySubsampledParams fill;
    fill.fill_holes = true;
    CHECK(df::applySubsampled(full, small, 3, fill).ok());
    CHECK(full.at<float>(2, 2) == 20.0f);

    // Bilinear between block centres: small 0..3 ramp over columns, factor 2.
    cv::Mat d2(2, 8, CV_32FC1, cv::Scalar(10.0f)), s2(1, 4, CV_32FC1);
    for (int i = 0; i < 4; ++i) s2.at<float>(0, i) = 10.0f + i;
    CHECK(df::applySubsampled(d2, s2, 2).ok());
    CHECK_NEAR(d2.at<float>(0, 2), 10.75f, 1e-5);   // x=2 -> 0.75 in small coords
    CHECK_NEAR(d2.at<float>(0, 0), 10.0f, 1e-5);    // clamped at the border

    cv::Mat wrong(3, 3, CV_32FC1);
    CHECK(df::applySubsampled(d, wrong, 3).code() == cndcam::StatusCode::InvalidParam);
}

void testTemporal() {
    df::TemporalFilter tf;   // alpha 0.4, reset 2 px, persist 1
    auto frame = [](float v) { return cv::Mat(2, 2, CV_32FC1, cv::Scalar(v)); };
    cv::Mat f = frame(20.0f);
    CHECK(tf.process(f).ok() && f.at<float>(0, 0) == 20.0f);   // first frame passes
    f = frame(21.0f);
    CHECK(tf.process(f).ok());
    CHECK_NEAR(f.at<float>(0, 0), 20.4f, 1e-5);                  // EMA on the last output
    f = frame(21.0f);
    CHECK(tf.process(f).ok());
    CHECK_NEAR(f.at<float>(0, 0), 20.64f, 1e-5);
    f = frame(40.0f);
    CHECK(tf.process(f).ok() && f.at<float>(0, 0) == 40.0f);   // a change of 2 px or more: restart
    f = frame(0.0f);
    CHECK(tf.process(f).ok() && f.at<float>(0, 0) == 40.0f);   // held one frame
    f = frame(0.0f);
    CHECK(tf.process(f).ok() && f.at<float>(0, 0) == 0.0f);    // then dropped
    f = frame(30.0f);
    CHECK(tf.process(f).ok() && f.at<float>(0, 0) == 30.0f);   // no stale history

    // An impulse decays and does not come back.
    df::TemporalFilter t2;
    std::vector<float> out;
    for (float v : {20.0f, 20.0f, 21.5f, 20.0f, 20.0f, 20.0f, 20.0f}) {
        cv::Mat g = frame(v);
        t2.process(g);
        out.push_back(g.at<float>(0, 0));
    }
    CHECK_NEAR(out[2], 20.6f, 1e-5);
    for (size_t i = 3; i < out.size(); ++i) CHECK(out[i] < out[i - 1]);

    // The default reset is 2 px: 1.9 px still blends, 2 px restarts.
    {
        df::TemporalFilter t;
        cv::Mat g = frame(20.0f); t.process(g);
        g = frame(21.9f); t.process(g);
        CHECK_NEAR(g.at<float>(0, 0), 20.76f, 1e-5);
        g = frame(23.0f); t.process(g);
        CHECK(g.at<float>(0, 0) == 23.0f);
    }

    // A new size starts over; reset() forgets.
    cv::Mat big(4, 4, CV_32FC1, cv::Scalar(50.0f));
    CHECK(t2.process(big).ok() && big.at<float>(0, 0) == 50.0f);
    t2.reset();
    cv::Mat b2(4, 4, CV_32FC1, cv::Scalar(51.0f));
    CHECK(t2.process(b2).ok() && b2.at<float>(0, 0) == 51.0f);

    df::TemporalParams bad;
    bad.alpha = 0.0f;
    df::TemporalFilter t3(bad);
    cv::Mat g = frame(1.0f);
    CHECK(t3.process(g).code() == cndcam::StatusCode::InvalidParam);
    CHECK(t3.setParams({}).ok() && t3.process(g).ok());
    bad = {};
    bad.hole_persist_frames = 9;
    CHECK(t3.setParams(bad).code() == cndcam::StatusCode::InvalidParam);
}

} // namespace

NXTEST_CASE(disparity_filter) {
    testSubsample();
    testApplySubsampled();
    testTemporal();
    testEdgePreserving();
    testScale();
    testToDisparity();
    testToDepth();
    testRoundTrip();
    testBadInput();
    testHoleFill();
    testDecimate();
    testThreshold();
    return nxtest::report("disparity_filter");
}
