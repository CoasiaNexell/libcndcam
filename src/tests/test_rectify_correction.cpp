// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Recalibration: the correction's arithmetic and storage, and the estimator
// against synthetic misalignment it has to find.
#include "check.hpp"
#include "cndcam/recalibration_session.hpp"
#include "cndcam/rectify.hpp"
#include "cndcam/rectify_correction.hpp"
#include "cndcam/rectify_params.hpp"

#include <algorithm>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

using namespace cndcam;

namespace {

CameraIntrinsics eye(double fx, double cx, double cy) {
    CameraIntrinsics c;
    c.width = 2000; c.height = 1500;
    c.fx = fx; c.fy = fx; c.cx = cx; c.cy = cy;
    c.num_dist = 8;
    c.dist[0] = 0.02; c.dist[1] = -0.01;
    return c;
}

cv::Mat K(const CameraIntrinsics& c) {
    return cv::Mat(cv::Matx33d(c.fx, 0, c.cx, 0, c.fy, c.cy, 0, 0, 1));
}

// A CNS100-like calibration with one native mode.
StereoCalibration makeCalibration() {
    StereoCalibration c;
    c.identity.serial_num = "L6-TEST";
    c.identity.stereo_model = "cns100";
    c.distortion_model = DistortionModel::RationalPolynomial;
    c.sensor_width = 2000; c.sensor_height = 1500;
    c.solve_window[2] = 2000; c.solve_window[3] = 1500;
    c.left = eye(793.2, 986.8, 747.5);
    c.right = eye(792.2, 986.0, 761.8);
    cv::Mat R, rvec = cv::Mat(cv::Vec3d(-0.0006, 0.0037, 0.0021));
    cv::Rodrigues(rvec, R);
    cv::Mat T = cv::Mat(cv::Vec3d(-0.0589, 0.0002, 0.0004));
    cv::Mat D1(1, 8, CV_64F, c.left.dist), D2(1, 8, CV_64F, c.right.dist);
    cv::Mat R1, R2, P1, P2, Q;
    cv::stereoRectify(K(c.left), D1, K(c.right), D2, cv::Size(2000, 1500), R, T, R1, R2, P1, P2, Q,
                      cv::CALIB_ZERO_DISPARITY, -1);
    std::copy(R.ptr<double>(), R.ptr<double>() + 9, c.R);
    std::copy(T.ptr<double>(), T.ptr<double>() + 3, c.T);
    std::copy(R1.ptr<double>(), R1.ptr<double>() + 9, c.R1);
    std::copy(R2.ptr<double>(), R2.ptr<double>() + 9, c.R2);
    c.baseline_m = cv::norm(T);
    CalibrationMode m;
    m.sensor_mode = 1;
    m.read[2] = 2000; m.read[3] = 1500;
    m.rect_width = 2000; m.rect_height = 1500;
    m.rect_f = P1.at<double>(0, 0);
    m.rect_cx = P1.at<double>(0, 2);
    m.rect_cy = P1.at<double>(1, 2);
    c.modes.push_back(m);
    return c;
}

// Blurred noise: texture everywhere, nothing that repeats.
cv::Mat texture(int w, int h, unsigned seed) {
    cv::Mat n(h, w, CV_32F);
    cv::RNG rng(seed);
    rng.fill(n, cv::RNG::NORMAL, 0.0, 1.0);
    cv::GaussianBlur(n, n, cv::Size(0, 0), 2.0);
    cv::Mat out;
    cv::normalize(n, n, 0, 255, cv::NORM_MINMAX);
    n.convertTo(out, CV_8U);
    return out;
}

ImageBuffer gray(const cv::Mat& m) {
    ImageBuffer b;
    b.data = m.data; b.width = m.cols; b.height = m.rows;
    b.stride = static_cast<int>(m.step); b.format = PixelFormat::GRAY8;
    return b;
}

bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

void testMatrixAndCompose() {
    RectifyCorrection c;
    c.pitch_rad = 0.002; c.roll_rad = -0.001; c.vscale = 0.003;
    double M[9];
    rectifyCorrectionMatrix(c, M);
    // A ray (u, v, 1) moves down by pitch*(1 + v^2) + roll*u + vscale*v and
    // across by pitch*u*v - roll*v, to first order; what is left is products of
    // the terms, 1e-5 here.
    const double u = 0.3, v = -0.2;
    const double x = M[0] * u + M[1] * v + M[2], y = M[3] * u + M[4] * v + M[5], z = M[6] * u + M[7] * v + M[8];
    CHECK_NEAR(y / z - v, c.pitch_rad * (1 + v * v) + c.roll_rad * u + c.vscale * v, 2e-5);
    CHECK_NEAR(x / z - u, c.pitch_rad * u * v - c.roll_rad * v, 2e-5);
    RectifyCorrection id;
    rectifyCorrectionMatrix(id, M);
    for (int i = 0; i < 9; ++i) CHECK_NEAR(M[i], (i % 4 == 0) ? 1.0 : 0.0, 1e-15);
    const RectifyCorrection s = composeRectifyCorrections(c, c);
    CHECK_NEAR(s.pitch_rad, 0.004, 1e-15);
    CHECK_NEAR(s.vscale, 0.006, 1e-15);
}

// Rectified pair with a known row error: right(x, y) shows left(x + d, y + delta),
// delta = f * (pitch*(1 + v^2) + roll*u + vscale*v) at the right-eye point.
void testEstimatorFindsMisalignment() {
    const int w = 1280, h = 960;
    const double f = 800, cx = 640, cy = 480;
    StereoRectifyParams p;
    p.left.width = p.right.width = w; p.left.height = p.right.height = h;
    p.rect_width = w; p.rect_height = h;
    const double P[12] = {f, 0, cx, 0, 0, f, cy, 0, 0, 0, 1, 0};
    std::copy(P, P + 12, p.P1);
    std::copy(P, P + 12, p.P2);

    RectifyCorrection truth;
    truth.pitch_rad = 1.6 / f;   // 1.6 px
    truth.roll_rad = 0.0025;     // 1.6 px at the edges
    truth.vscale = 0.003;        // 1.4 px at the edges
    const cv::Mat left = texture(w, h, 7);
    cv::Mat mx(h, w, CV_32F), my(h, w, CV_32F);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const double u = (x - cx) / f, v = (y - cy) / f;
            const double d = 30.0 + 40.0 * x / w;   // disparity varies across the scene
            mx.at<float>(y, x) = static_cast<float>(x + d);
            my.at<float>(y, x) = static_cast<float>(
                y + f * (truth.pitch_rad * (1 + v * v) + truth.roll_rad * u + truth.vscale * v));
        }
    cv::Mat right;
    cv::remap(left, right, mx, my, cv::INTER_CUBIC, cv::BORDER_REFLECT);

    Recalibrator rc(p);
    CHECK(rc.ready());
    CHECK(rc.addRectifiedPair(gray(left), gray(right)));
    const RecalibrationEstimate e = rc.estimate();
    std::printf("  estimator: ok %d, %d/%d matches, dy rms %.3f -> %.3f px, pitch %.4f px roll %.5f vscale %.5f\n",
                e.ok, e.inliers, e.samples, e.dy_rms_before, e.dy_rms_after, e.delta.pitch_rad * f,
                e.delta.roll_rad, e.delta.vscale);
    CHECK(e.ok);
    CHECK(e.fitted_roll && e.fitted_vscale);
    CHECK(near(e.delta.pitch_rad * f, 1.6, 0.05));
    CHECK(near(e.delta.roll_rad, truth.roll_rad, 1.5e-4));
    CHECK(near(e.delta.vscale, truth.vscale, 1.5e-4));
    CHECK(e.dy_rms_after < 0.1);
    CHECK(e.dy_rms_before > 1.0);
    // The total adds the correction the frames were made with.
    rc.setCorrection(truth);
    CHECK(rc.sampleCount() == 0);
}

// A real pitch with a roll and vertical scale too small to matter (0.05 px at
// the edge): the two are dropped and pitch is fitted on its own.
void testEstimatorDropsSmallTerms() {
    const int w = 1280, h = 960;
    const double f = 800, cx = 640, cy = 480;
    StereoRectifyParams p;
    p.left.width = p.right.width = w; p.left.height = p.right.height = h;
    p.rect_width = w; p.rect_height = h;
    const double P[12] = {f, 0, cx, 0, 0, f, cy, 0, 0, 0, 1, 0};
    std::copy(P, P + 12, p.P1);
    std::copy(P, P + 12, p.P2);

    RectifyCorrection truth;
    truth.pitch_rad = 0.8 / f;          // 0.8 px
    truth.roll_rad = 0.05 / (w / 2.0);  // 0.05 px at the edges
    truth.vscale = 0.05 / (h / 2.0);    // 0.05 px at the edges
    const cv::Mat left = texture(w, h, 5);
    cv::Mat mx(h, w, CV_32F), my(h, w, CV_32F);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const double u = (x - cx) / f, v = (y - cy) / f;
            mx.at<float>(y, x) = static_cast<float>(x + 30.0 + 40.0 * x / w);
            my.at<float>(y, x) = static_cast<float>(
                y + f * (truth.pitch_rad * (1 + v * v) + truth.roll_rad * u + truth.vscale * v));
        }
    cv::Mat right;
    cv::remap(left, right, mx, my, cv::INTER_CUBIC, cv::BORDER_REFLECT);

    Recalibrator rc(p);
    CHECK(rc.addRectifiedPair(gray(left), gray(right)));
    const RecalibrationEstimate e = rc.estimate();
    std::printf("  small terms: ok %d, pitch %.4f px, roll %.6f (small %d), vscale %.6f (small %d)\n", e.ok,
                e.delta.pitch_rad * f, e.delta.roll_rad, e.small_roll, e.delta.vscale, e.small_vscale);
    CHECK(e.ok);
    CHECK(e.small_roll && e.small_vscale);
    CHECK(!e.fitted_roll && !e.fitted_vscale);
    CHECK(e.delta.roll_rad == 0.0 && e.delta.vscale == 0.0);
    CHECK(near(e.delta.pitch_rad * f, 0.8, 0.05));

    // With the threshold off, the same pair keeps both.
    RecalibrationOptions all;
    all.min_term_px = 0.0;
    Recalibrator rc_all(p, all);
    CHECK(rc_all.addRectifiedPair(gray(left), gray(right)));
    const RecalibrationEstimate e_all = rc_all.estimate();
    CHECK(e_all.ok && e_all.fitted_roll && e_all.fitted_vscale && !e_all.small_roll);
}

// The same raw image through the base params and through corrected ones: the
// second must be the first moved by the correction, as the estimator reads it.
// This pins applyRectifyCorrection()'s direction to the estimator's.
void testApplyMovesTheImageAsMeasured() {
    StereoRectifyParams base;
    CHECK(expandCalibrationMode(makeCalibration(), 0, base));
    RectifyCorrection c;
    c.pitch_rad = 1.2 / base.P1[0];
    c.roll_rad = 0.0008;   // small: it also moves points along the rows
    c.vscale = 0.002;
    const StereoRectifyParams moved = applyRectifyCorrection(base, c);
    CHECK(near(moved.correction.pitch_rad, c.pitch_rad, 1e-15));
    CHECK(near(moved.P2[3], base.P2[3], 1e-12));   // the baseline is not touched

    const cv::Mat raw = texture(2000, 1500, 11);
    Rectifier a(base, RectifyDevice::Cpu), b(moved, RectifyDevice::Cpu);
    CHECK(a.rectify(gray(raw), gray(raw)));
    CHECK(b.rectify(gray(raw), gray(raw)));
    RecalibrationOptions o;
    o.max_disparity = 8;
    Recalibrator rc(base, o);
    CHECK(rc.addRectifiedPair(b.rightRect(), a.rightRect()));
    const RecalibrationEstimate e = rc.estimate();
    std::printf("  direction: ok %d, %d matches, pitch %.4f px (want 1.2) roll %.5f (0.0008) vscale %.5f (0.002)\n",
                e.ok, e.inliers, e.delta.pitch_rad * base.P1[0], e.delta.roll_rad, e.delta.vscale);
    CHECK(e.ok);
    CHECK(near(e.delta.pitch_rad * base.P1[0], 1.2, 0.06));
    CHECK(near(e.delta.roll_rad, c.roll_rad, 1.5e-4));
    CHECK(near(e.delta.vscale, c.vscale, 1.5e-4));
}

void testStorage() {
    const StereoCalibration orig = makeCalibration();
    RectifyCorrection c;
    c.pitch_rad = 0.0015; c.roll_rad = -0.0007; c.vscale = 0.0012;

    // Block: format 2, the solve untouched, the correction applied on expand.
    StereoCalibration blk = orig;
    CalibrationCorrection meta;
    meta.measured_at = "2026-11-04T12:00:00Z";
    meta.method = "test";
    meta.samples = 321;
    meta.dy_rms_before = 1.5;
    meta.dy_rms_after = 0.2;
    meta.dy_median_before = 1.2;
    meta.dy_p95_after = 0.31;
    CHECK(storeRectifyCorrection(blk, c, CorrectionStorage::Block, meta));
    CHECK(blk.correction.present);
    CHECK(std::equal(orig.R2, orig.R2 + 9, blk.R2));
    std::string why;
    const std::string text = emitStereoCalibrationYaml(blk, &why);
    CHECK(text.find("format_version: 2") != std::string::npos);
    CHECK(text.find("correction:") != std::string::npos);
    StereoCalibration back;
    CHECK(parseStereoCalibrationYaml(text, back, &why));
    CHECK(back.identity.format_version == 2);
    CHECK(back.correction.present);
    CHECK(near(back.correction.value.pitch_rad, c.pitch_rad, 1e-12));
    CHECK(near(back.correction.value.roll_rad, c.roll_rad, 1e-12));
    CHECK(near(back.correction.value.vscale, c.vscale, 1e-12));
    CHECK(back.correction.samples == 321);
    CHECK(back.correction.method == "test");
    CHECK(near(back.correction.dy_median_before, 1.2, 1e-12));
    CHECK(near(back.correction.dy_p95_after, 0.31, 1e-12));
    CHECK(!isQualityMeasured(back.correction.dy_median_after));   // not given, not written

    StereoRectifyParams pb, po;
    CHECK(expandCalibrationMode(back, 0, pb));
    CHECK(expandCalibrationMode(orig, 0, po));
    const StereoRectifyParams want = applyRectifyCorrection(po, c);
    for (int i = 0; i < 9; ++i) CHECK(near(pb.R2[i], want.R2[i], 1e-12));
    CHECK(near(pb.correction.pitch_rad, c.pitch_rad, 1e-12));
    CHECK(near(pb.P2[3], po.P2[3], 1e-12));

    // Removing the block restores the solve exactly, and writes format 1.
    clearRectifyCorrection(back);
    const std::string plain = emitStereoCalibrationYaml(back, &why);
    CHECK(plain.find("format_version: 1") != std::string::npos);
    CHECK(plain.find("correction:") == std::string::npos);
    StereoRectifyParams pr;
    CHECK(expandCalibrationMode(back, 0, pr));
    for (int i = 0; i < 9; ++i) CHECK(pr.R2[i] == po.R2[i]);

    // Fold: format 1, no block, and the same rectification as the block gave.
    StereoCalibration fold = orig;
    CHECK(storeRectifyCorrection(fold, c, CorrectionStorage::FoldIntoSolve));
    CHECK(!fold.correction.present);
    const std::string folded = emitStereoCalibrationYaml(fold, &why);
    CHECK(folded.find("format_version: 1") != std::string::npos);
    StereoCalibration fb;
    CHECK(parseStereoCalibrationYaml(folded, fb, &why));
    StereoRectifyParams pf;
    CHECK(expandCalibrationMode(fb, 0, pf));
    for (int i = 0; i < 9; ++i) CHECK(near(pf.R2[i], want.R2[i], 1e-9));

    // Folding a calibration that carries a block folds the block's correction
    // as well: `absolute` is relative to the solve as measured.
    StereoCalibration both = blk;
    CHECK(storeRectifyCorrection(both, c, CorrectionStorage::FoldIntoSolve));
    StereoRectifyParams pboth;
    CHECK(expandCalibrationMode(both, 0, pboth));
    for (int i = 0; i < 9; ++i) CHECK(near(pboth.R2[i], want.R2[i], 1e-12));

    // An identity correction stored as a block is no block at all.
    StereoCalibration none = orig;
    CHECK(storeRectifyCorrection(none, RectifyCorrection{}, CorrectionStorage::Block));
    CHECK(!none.correction.present);
}

void testRefusesTooLarge() {
    StereoCalibration cal = makeCalibration();
    RectifyCorrection big;
    big.roll_rad = 0.1;   // 5.7 degrees: not drift
    std::string why;
    CHECK(!storeRectifyCorrection(cal, big, CorrectionStorage::Block, {}, &why));
    CHECK(!why.empty());
    CHECK(!cal.correction.present);   // left untouched
    // A fold leaves no block to validate, and is refused just the same.
    const StereoCalibration before = makeCalibration();
    StereoCalibration fold = before;
    CHECK(!storeRectifyCorrection(fold, big, CorrectionStorage::FoldIntoSolve, {}, &why));
    for (int i = 0; i < 9; ++i) CHECK(fold.R2[i] == before.R2[i]);
    // The limit is on the change from what the calibration applies now: a fold
    // overwrites, so the next one is measured against its result.
    RectifyCorrection two_deg;
    two_deg.roll_rad = 0.035;
    CHECK(storeRectifyCorrection(fold, two_deg, CorrectionStorage::FoldIntoSolve));
    CHECK(storeRectifyCorrection(fold, two_deg, CorrectionStorage::FoldIntoSolve));
    // A version-2 document without its block is refused.
    StereoCalibration blk = makeCalibration();
    RectifyCorrection c;
    c.pitch_rad = 0.001;
    CHECK(storeRectifyCorrection(blk, c, CorrectionStorage::Block));
    std::string text = emitStereoCalibrationYaml(blk);
    const std::size_t at = text.find("correction:");
    CHECK(at != std::string::npos);
    text.erase(at);
    StereoCalibration back;
    CHECK(!parseStereoCalibrationYaml(text, back, &why));
}

// The session around the estimator: measure, apply, check, keep -- against a
// scene whose right eye is off by `truth` minus whatever is applied, which is
// what a pipeline applying the session's corrections would show.
void testSession() {
    const int w = 960, h = 720;
    const double f = 700, cx = 480, cy = 360;
    StereoRectifyParams p;
    p.left.width = p.right.width = w; p.left.height = p.right.height = h;
    p.rect_width = w; p.rect_height = h;
    const double P[12] = {f, 0, cx, 0, 0, f, cy, 0, 0, 0, 1, 0};
    std::copy(P, P + 12, p.P1);
    std::copy(P, P + 12, p.P2);
    p.correction.pitch_rad = 0.5 / f;   // a block the base params already carry

    RectifyCorrection truth;
    truth.pitch_rad = 1.5 / f;
    truth.roll_rad = 0.002;
    truth.vscale = 0.0025;
    const cv::Mat left = texture(w, h, 11);
    const auto rightFor = [&](const RectifyCorrection& live) {
        cv::Mat mx(h, w, CV_32F), my(h, w, CV_32F);
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                const double u = (x - cx) / f, v = (y - cy) / f;
                mx.at<float>(y, x) = static_cast<float>(x + 25.0 + 30.0 * x / w);
                my.at<float>(y, x) = static_cast<float>(
                    y + f * ((truth.pitch_rad - live.pitch_rad) * (1 + v * v) +
                             (truth.roll_rad - live.roll_rad) * u + (truth.vscale - live.vscale) * v));
            }
        cv::Mat right;
        cv::remap(left, right, mx, my, cv::INTER_CUBIC, cv::BORDER_REFLECT);
        return right;
    };

    RectifyCorrection applied;   // what the "pipeline" rectifies with
    int applies = 0;
    RecalibrationSessionOptions opt;
    opt.frames = 2;
    opt.interval = 1;
    RecalibrationSession session(p, [&](const RectifyCorrection& c) { applied = c; ++applies; return true; },
                                 RectifyCorrection{}, opt);
    CHECK(session.status().state == RecalibrationState::Idle);
    CHECK(session.start());
    CHECK(!session.start());   // one at a time

    const auto run = [&](RecalibrationState until) {
        for (int i = 0; i < 400 && session.status().state != until &&
                        session.status().state != RecalibrationState::Idle; ++i) {
            const cv::Mat right = rightFor(applied);
            // A pair made with something else is not used.
            RectifyCorrection other = applied;
            other.vscale += 0.01;
            session.addRectifiedPair(gray(left), gray(right), other);
            session.addRectifiedPair(gray(left), gray(right), applied);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            session.step();
        }
    };
    run(RecalibrationState::Checking);
    CHECK(session.status().state == RecalibrationState::Checking);
    CHECK(applies == 1);
    CHECK(near(applied.pitch_rad * f, 1.5, 0.08));
    run(RecalibrationState::Found);
    const RecalibrationStatus st = session.status();
    std::printf("  session: %s\n", st.text.c_str());
    CHECK(st.state == RecalibrationState::Found);
    CHECK(st.kind == 1 && st.applied);
    CHECK(st.check.dy_abs_median_before < st.first.dy_abs_median_before);
    CHECK(st.first.dy_abs_p95_before >= st.first.dy_abs_median_before);
    CHECK(st.check.dy_abs_p95_before < st.first.dy_abs_p95_before);
    // The gate: the drift fails it, the corrected rows pass it.
    CHECK(st.first.edge_inliers > 0 && st.first.dy_abs_edge_p95_before >= 0);
    const RowErrorVerdict drifted = judgeRowError(st.first, opt.gate);
    CHECK(drifted.measured && !drifted.pass);
    CHECK(std::find(drifted.failed.begin(), drifted.failed.end(), "epipolar_dy_p95") != drifted.failed.end());
    CHECK(st.gate.measured && st.gate.pass);
    CHECK(st.text.find("row error gate: PASS") == 0);
    RowErrorGate off;
    off.median_max = off.p95_max = off.edge_p95_max = 0;
    CHECK(judgeRowError(st.first, off).pass);   // nothing judged
    CHECK(near(st.found.roll_rad, truth.roll_rad, 2e-4));
    CHECK(near(st.absolute.pitch_rad, st.found.pitch_rad + p.correction.pitch_rad, 1e-12));

    // Off and on again, through the callback.
    CHECK(session.setApplied(false));
    CHECK(applied.isIdentity() && !session.status().applied);
    CHECK(session.setApplied(true));
    CHECK(session.status().applied && applied.pitch_rad == st.found.pitch_rad);
    const CalibrationCorrection meta = session.provenance("test");
    CHECK(meta.method == "test, 2+2 frames");
    CHECK(meta.dy_rms_after < meta.dy_rms_before);
    CHECK(meta.dy_median_after == st.check.dy_abs_median_before);
    CHECK(meta.dy_p95_before == st.first.dy_abs_p95_before);

    // A session that cannot rebuild gives up and puts back what it had.
    RecalibrationSession refusing(p, [](const RectifyCorrection&) { return false; }, RectifyCorrection{}, opt);
    CHECK(refusing.start());
    for (int i = 0; i < 400 && refusing.status().state == RecalibrationState::Measuring; ++i) {
        const cv::Mat right = rightFor(RectifyCorrection{});
        refusing.addRectifiedPair(gray(left), gray(right), RectifyCorrection{});
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        refusing.step();
    }
    CHECK(refusing.status().state == RecalibrationState::Idle);
    CHECK(refusing.status().kind == -1);
    CHECK(refusing.live().isIdentity());
}

}  // namespace

NXTEST_CASE(rectify_correction) {
    testMatrixAndCompose();
    testEstimatorFindsMisalignment();
    testEstimatorDropsSmallTerms();
    testApplyMovesTheImageAsMeasured();
    testStorage();
    testRefusesTooLarge();
    testSession();
    return nxtest::report("rectify_correction");
}
