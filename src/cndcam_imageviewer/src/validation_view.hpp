// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// The Validation view's numbers: four depth-quality figures over a centred ROI,
// recomputed from every frame against a ground-truth distance the user types.
//
//   Fill rate       valid pixels / ROI pixels
//   Z accuracy      median(z - GT) / GT, signed (positive: reads too far),
//                   and mean(|z - GT|) / GT (MAE), unsigned
//   Spatial noise   RMS(z - GT) / GT
//   Temporal noise  RMS of each pixel's deviation from its own mean over a
//                   block of frames, / GT
//
// Errors are trimmed at the 0.5th/99.5th percentile before the median and the
// RMS. Below 95% fill the two noise figures are not computed (too little data
// to characterise noise). Temporal noise is published once per block of
// kTemporalFrames frames and counts only pixels valid in every frame of it.
//
// A live monitor: per frame, not pooled over a run.
#include "cndcam/types.hpp"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <vector>

namespace cndcam {
namespace viewer {
namespace detail {

struct LiveValidationResult {
    bool valid = false;          // depth arrived and the ROI had pixels
    double fill_rate = 0.0;      // 0..1
    double z_accuracy_pct = 0.0;      // signed median
    double z_accuracy_mae_pct = 0.0;  // mean absolute error
    double spatial_pct = 0.0;
    double temporal_pct = 0.0;
    int temporal_frames = 0;     // 0 until the first block completes
    int frame_w = 0, frame_h = 0;
    int roi_x = 0, roi_y = 0, roi_w = 0, roi_h = 0;
    int roi_percent = 0;         // the ROI side this result was measured with
    bool roi_centred = true;     // at the frame's centre, not moved
};

class LiveValidation {
public:
    static constexpr int kTemporalFrames = 10;
    // ROI side as a percentage of the frame's width and of its height, centred:
    // 20 is 0.2 x width by 0.2 x height. The presets and their meaning match
    // cndcam-validation's validation_tool (computeRoiOfSize).
    static constexpr int kRoiPresets[] = {20, 40, 60, 80};
    static constexpr int kDefaultRoiPercent = 20;
    static constexpr double kNoiseMinFill = 0.95;

    // GUI thread. 0 or less: no ground truth, only the fill rate is computed.
    void setGroundTruth(double m) { gt_m_ = m; }
    double groundTruth() const { return gt_m_.load(); }

    // GUI thread. The ROI: its size, one of kRoiPresets, and its centre as a
    // fraction (0..1) of the frame's width and height, so a new resolution
    // puts it at the same relative place. The centre is held where the whole
    // box stays inside the frame. Any change drops the temporal history and
    // the next frame is measured over the new ROI.
    //
    // A new size keeps the centre (pulled in if the bigger box would cross an
    // edge), as validation_tool's presets do.
    void setRoiPercent(int pct);
    void setRoiCenter(double fx, double fy);
    void centreRoi() { setRoiCenter(0.5, 0.5); }
    int roiPercent() const;
    bool roiCentred() const;
    // The current ROI in a w x h frame's pixels; false when it has none.
    bool roiRect(int w, int h, int& x, int& y, int& rw, int& rh) const;

    // Drops the temporal history and the last result, from any thread: the
    // feeding thread does it before its next frame.
    void reset() { reset_ = true; }

    // From the thread that hands the viewer its frames.
    void feed(const Frame& frame);

    // GUI thread.
    LiveValidationResult result() const;

private:
    void feedDepth(const ImageBuffer& depth, double depth_scale);

    struct RoiSetting {
        int pct = kDefaultRoiPercent;
        double cx = 0.5, cy = 0.5;   // centre, fraction of the frame
    };
    RoiSetting roiSetting() const;
    static bool roiRectOf(const RoiSetting& s, int w, int h, int& x, int& y, int& rw, int& rh);
    // Applies s, held inside the frame; drops the history when it moved.
    void storeRoi(RoiSetting s);

    std::atomic<double> gt_m_{0.0};
    mutable std::mutex roi_mtx_;
    RoiSetting roi_;
    std::atomic<bool> reset_{false};
    mutable std::mutex mtx_;
    LiveValidationResult result_;
    // Temporal history of the ROI, frame by frame (metres, 0 = invalid).
    int t_w_ = -1, t_h_ = -1;
    std::vector<std::vector<float>> t_frames_;
    std::vector<double> t_sums_;
    std::vector<int> t_counts_;
};

}  // namespace detail
}  // namespace viewer
}  // namespace cndcam
