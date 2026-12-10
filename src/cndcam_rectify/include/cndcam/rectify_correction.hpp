// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Recalibration: measuring how far a calibrated rig's right eye has moved, and
// re-aligning its rectification to match.
//
// A stereo module's mechanics drift after it is calibrated -- the right camera
// tilts or turns a fraction of a degree -- and the rows of the two rectified
// images stop lining up. Depth degrades long before anything looks wrong. What
// drifted shows in the rows themselves: a matched point lands a little higher or
// lower in the right image than in the left, by an amount that is a shift
// (pitch), grows across the image (roll) or down it (vertical scale). This
// measures that from ordinary frames of a textured scene, with no target, and
// expresses it as a RectifyCorrection (cndcam/stereo_calibration.hpp).
//
// What it cannot see is a turn about the vertical axis (yaw): that moves points
// along the rows, which reads as a change of depth, not as misalignment. Keeping
// depth scale right after such a turn takes a target at a known distance.
//
// A correction is used in one of three ways, chosen by the caller:
//   - live only: StereoPipeline::setRectifyCorrection(). Gone when the stream
//     closes or the module powers off; nothing is written.
//   - stored as a correction block (format_version 2): the solve stays as it was
//     measured, and removing the block restores it.
//   - folded into the solve's R2 (format_version 1): readers that know only
//     version 1 apply it too, and the original R2 is gone.
#include "cndcam/export.hpp"
#include "cndcam/image_buffer.hpp"
#include "cndcam/stereo_calibration.hpp"

#include <memory>
#include <string>

namespace cndcam {

// The 3x3 matrix M a correction applies as R2' = M * R2, row-major.
CNDCAM_API void rectifyCorrectionMatrix(const RectifyCorrection& correction, double M[9]);

// `params` with `correction` applied on top of whatever it already carries.
CNDCAM_API StereoRectifyParams applyRectifyCorrection(const StereoRectifyParams& params,
                                                      const RectifyCorrection& correction);

// `first`, then `then`. Exact to first order, which is what a correction is
// measured to; the second-order remainder is below 1e-5 px for anything the
// format accepts.
CNDCAM_API RectifyCorrection composeRectifyCorrections(const RectifyCorrection& first,
                                                       const RectifyCorrection& then);

// True when `correction` is small enough to be mechanical drift: 3 degrees of
// pitch or roll, 5 % of vertical scale. Anything larger is a different rig, to
// be recalibrated with a target.
CNDCAM_API bool rectifyCorrectionWithinLimits(const RectifyCorrection& correction);

enum class CorrectionStorage {
    Block,         // keep the solve; add a correction block (format_version 2)
    FoldIntoSolve, // R2 := M * R2 in the solve; no block (format_version 1)
};

// Store `absolute` -- the whole correction relative to the solve as measured,
// which is RecalibrationEstimate::absolute -- in `cal`. `meta` supplies the
// provenance fields of the block (its `value` is ignored). Folding a calibration
// that already carries a block folds the block too. Folding overwrites: the
// result is the calibration from now on, and nothing records what it was.
//
// False, leaving `cal` untouched, when the change from what `cal` applies now
// (its block, if any) is not within rectifyCorrectionWithinLimits(), or when the
// result would not validate.
CNDCAM_API bool storeRectifyCorrection(StereoCalibration& cal, const RectifyCorrection& absolute,
                                       CorrectionStorage how, const CalibrationCorrection& meta = {},
                                       std::string* why = nullptr);

// Remove a correction block, restoring the solve as measured. A folded
// correction cannot be removed -- keep the file from before it.
CNDCAM_API void clearRectifyCorrection(StereoCalibration& cal);

struct RecalibrationOptions {
    int    max_points = 400;      // features taken from each left image
    int    max_disparity = 0;     // px, rectified; 0 = a quarter of the width
    int    search_rows = 12;      // px either way: the largest drift it can find
    double min_score = 0.85;      // normalized cross-correlation a match must reach
    int    min_samples = 60;      // matches needed before it will answer
    bool   fit_roll = true;
    bool   fit_vscale = true;
    // Roll and vertical scale are only fitted when the matches span at least
    // this fraction of the image across (roll) and down (vertical scale);
    // otherwise only pitch is, and the estimate says so.
    double min_spread = 0.3;
    // A fitted roll or vertical scale is kept only when it moves rows by at
    // least this much at the image's edge (|roll| * W/2, |vscale| * H/2);
    // below it, it is dropped and the rest fitted again without it. Terms
    // this small are what a natural scene's matches show with no real
    // misalignment, and applying it only spreads error elsewhere -- on a
    // CND110, whose chip couples roll into pitch, a 0.004 deg noise roll
    // undid part of the pitch correction made with it.
    double min_term_px = 0.1;
};

struct RecalibrationEstimate {
    bool ok = false;
    std::string reason;            // why not, when !ok
    RectifyCorrection delta;       // on top of the correction the frames were rectified with
    RectifyCorrection total;       // Recalibrator::correction() and delta together
    RectifyCorrection absolute;    // total and the one the base params carried: what to store
    bool fitted_roll = false;
    bool fitted_vscale = false;
    // Fitted, then dropped as under min_term_px at the edge.
    bool small_roll = false;
    bool small_vscale = false;
    int samples = 0;               // matches collected
    int inliers = 0;               // and kept by the fit
    // Row error of the matches the fit kept, px: as the frames were, and what
    // the fit leaves. The median of |dy| is the figure to compare between runs:
    // it is not moved by the few wrong matches a repetitive scene gives. The
    // 95th percentile of |dy| shows the tail: a residual roll or vscale leaves
    // the median small and this large.
    double dy_median_before = 0.0; // signed
    double dy_abs_median_before = 0.0;
    double dy_abs_p95_before = 0.0;
    double dy_rms_before = 0.0;
    double dy_abs_median_after = 0.0;
    double dy_abs_p95_after = 0.0;
    double dy_rms_after = 0.0;
    // The same p95 over the matches in the outer tenth of the width on either
    // side (x < 0.1 W or x > 0.9 W), the band calib_studio's QC calls the edge.
    // -1 when no match fell there.
    int    edge_inliers = 0;
    double dy_abs_edge_p95_before = -1.0;
    double dy_abs_edge_p95_after = -1.0;
};

// Collects row mismatches from rectified pairs and fits a correction to them.
//
// Frames are rectified with the base params plus correction(), so a session is:
// add a few pairs, estimate(), setCorrection(estimate.total), add a few more and
// estimate() again to confirm -- its delta should be near zero and its
// dy_rms_before the improved figure. CPU only; it is meant for a session of
// tens of frames, not every frame.
class Recalibrator {
public:
    CNDCAM_API explicit Recalibrator(const StereoRectifyParams& base,
                          const RecalibrationOptions& options = RecalibrationOptions{});
    CNDCAM_API ~Recalibrator();
    Recalibrator(const Recalibrator&) = delete;
    Recalibrator& operator=(const Recalibrator&) = delete;

    CNDCAM_API bool ready() const;

    // What frames are rectified with on top of the base params. Clears the
    // samples: they were measured under the old one.
    CNDCAM_API void setCorrection(const RectifyCorrection& correction);
    CNDCAM_API RectifyCorrection correction() const;

    // A raw pair, as the sensors deliver it; rectified here. False when it is
    // not the size the base params describe or yields no usable match.
    CNDCAM_API bool addRawPair(const ImageBuffer& left, const ImageBuffer& right);
    // A pair already rectified with the base params plus correction() -- what
    // StereoPipeline::rectifyStage() produces on its host path.
    CNDCAM_API bool addRectifiedPair(const ImageBuffer& left_rect, const ImageBuffer& right_rect);

    CNDCAM_API int sampleCount() const;
    CNDCAM_API void clearSamples();

    CNDCAM_API RecalibrationEstimate estimate() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cndcam
