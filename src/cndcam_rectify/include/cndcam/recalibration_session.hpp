// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// One recalibration, start to finish, for a tool that shows a live stream.
//
// Recalibrator (rectify_correction.hpp) measures; this runs the session around
// it that both the calibration tool and the viewer offer:
//
//   measure    a few rectified pairs of a textured scene, and fit a correction
//   check      apply it, measure as many again
//   keep       when the row error (|dy| median) went down; otherwise go back to
//              what was applied before the session
//
// and then lets the result be switched off and on to compare, until it is
// stored or dropped. How a correction is applied is the caller's: a callback
// gets the correction to rectify with from then on, relative to the base
// params, and rebuilds whatever it rectifies with.
//
// Measuring takes tens to hundreds of ms a pair, so it runs on a thread of its
// own; addRectifiedPair() only hands a pair over and drops it while the thread
// is still busy. step() advances the session and is cheap: call it from the
// thread that draws, once per frame. Everything here is called from that one
// thread.
#include "cndcam/export.hpp"
#include "cndcam/image_buffer.hpp"
#include "cndcam/rectify_correction.hpp"
#include "cndcam/stereo_calibration.hpp"

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace cndcam {

// The rectification items of calib_studio's QC gate (QcThresholds there),
// applied to a scene's row error. The defaults are that tool's; it passes its
// own so the two cannot drift. 0 or less: that item is reported, not judged.
//
// Scene matches are not board corners -- they cluster where the scene has
// texture, and the fit has already dropped the ones that disagree -- so a pass
// here is indicative. The gate itself is judged on a ChArUco board
// (calib_studio rectify, board QC), which also measures the depth error a
// correction cannot: yaw shows in the depth, not in the rows.
struct RowErrorGate {
    double median_max = 0.27;    // epi_dy_median_max, px
    double p95_max = 0.75;       // epi_dy_p95_max, px
    double edge_p95_max = 0.9;   // epi_edge_p95_max, px
};

struct RowErrorVerdict {
    bool measured = false;
    bool pass = false;
    // Items over their limit, by the QC's names: epipolar_dy_median,
    // epipolar_dy_p95, epipolar_edge_p95.
    std::vector<std::string> failed;
};

// The row error of `e` as the frames were (its *_before figures). An edge with
// no match in it is not judged.
CNDCAM_API RowErrorVerdict judgeRowError(const RecalibrationEstimate& e, const RowErrorGate& gate);
// "PASS (scene, indicative)" or "FAIL: p95 0.62 > 0.50 px ..." for a panel.
CNDCAM_API std::string describeRowErrorVerdict(const RowErrorVerdict& v, const RecalibrationEstimate& e,
                                               const RowErrorGate& gate);

struct RecalibrationSessionOptions {
    int frames = 10;           // pairs each of the two measurements takes
    int interval = 3;          // take every this-many-th pair offered
    double timeout_s = 40.0;   // a measurement that has not got its pairs by then answers with what it has
    RecalibrationOptions estimator;
    RowErrorGate gate;         // what status().gate is judged by
};

enum class RecalibrationState {
    Idle,       // nothing found, or the last session failed with nothing kept
    Measuring,
    Checking,   // the candidate is applied and being measured
    Found,      // a correction was kept; see status().applied
};

struct RecalibrationStatus {
    RecalibrationState state = RecalibrationState::Idle;
    float progress = 0.0f;     // of the measurement under way, 0..1
    // Found, and the correction found is what is applied now (not switched off).
    bool applied = false;
    // The last message and how it went: 0 under way, 1 kept, -1 failed.
    std::string text;
    int kind = 0;
    RectifyCorrection found;      // the session's, relative to the base params
    RectifyCorrection absolute;   // with what the base params carry: what to store
    RecalibrationEstimate first;  // the measurement
    RecalibrationEstimate check;  // and the one with the correction applied
    // Found: `check` against the options' gate. It does not decide what is
    // kept -- that is whether the row error went down -- it says how far that
    // got.
    RowErrorVerdict gate;
};

// "pitch +0.512 px (+0.0234 deg)  roll ...": a correction as the tools print it,
// pitch in pixels at focal length `f`.
CNDCAM_API std::string describeRectifyCorrection(const RectifyCorrection& correction, double f);

class RecalibrationSession {
public:
    // Rebuild rectification with `live` on top of the base params. False when
    // it could not; the session then gives up and puts back what it had.
    using Apply = std::function<bool(const RectifyCorrection& live)>;

    // `base` is what frames are rectified with before any live correction,
    // with its `correction` the part of that already stored (a correction
    // block), so that status().absolute comes out right. `live` is the live
    // correction applied when the session is made.
    CNDCAM_API RecalibrationSession(const StereoRectifyParams& base, Apply apply,
                         const RectifyCorrection& live = RectifyCorrection{},
                         const RecalibrationSessionOptions& options = RecalibrationSessionOptions{});
    CNDCAM_API ~RecalibrationSession();
    RecalibrationSession(const RecalibrationSession&) = delete;
    RecalibrationSession& operator=(const RecalibrationSession&) = delete;

    // Begin measuring. False, with the reason in status().text, while one is
    // already under way.
    CNDCAM_API bool start();
    // Abandon a measurement under way and go back to what was applied before
    // it. A correction kept earlier stays.
    CNDCAM_API void cancel();

    // A rectified pair, rectified with `made_with` on top of the base params.
    // Pairs made with anything but what the session is measuring are not
    // used: a stream that swaps its maps a frame late cannot spoil a
    // measurement. Copied when taken; the caller may reuse the buffers.
    CNDCAM_API void addRectifiedPair(const ImageBuffer& left, const ImageBuffer& right,
                          const RectifyCorrection& made_with);

    // Advance: finish a measurement that has its pairs or ran out of time.
    CNDCAM_API void step();

    // Found: switch the correction found off (the base params alone) or on.
    CNDCAM_API bool setApplied(bool on);

    // What should be applied now, relative to the base params.
    CNDCAM_API RectifyCorrection live() const;
    CNDCAM_API RecalibrationStatus status() const;

    // The provenance fields of a correction block for what was found:
    // when, how (`method` and the pair counts), and the row error before and
    // after (median, p95, rms).
    CNDCAM_API CalibrationCorrection provenance(const std::string& method) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace cndcam
