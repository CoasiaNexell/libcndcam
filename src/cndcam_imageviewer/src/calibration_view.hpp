// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// The Calibration view: the rectified pair a StereoPipeline in this process is
// producing, its row error, and recalibration of it -- found through
// cndcam/live_rectification.hpp, so an application gets it without passing
// anything to the viewer.
//
// What it offers is what calib_studio's rectify mode offers for a stream:
//   - the rectified pair side by side, guide rows and the row under the mouse
//     drawn across both
//   - the row error, measured live
//   - recalibration (RecalibrationSession): measure, apply, check, keep only
//     if the row error went down; switch the result off and on
//   - storing it, as a correction block or folded into R2, in the module's
//     EEPROM (GMSL modules: backed up first, read back after) or beside the
//     calibration file the stream was opened with
//
// GL thread only, like the rest of the viewer's drawing.
#include <memory>

namespace cndcam {
namespace viewer {
namespace detail {

class CalibrationView {
public:
    CalibrationView();
    ~CalibrationView();
    CalibrationView(const CalibrationView&) = delete;
    CalibrationView& operator=(const CalibrationView&) = delete;

    // Every pass, before drawing. `shown`: the view is on screen.
    void tick(bool shown);
    // A stream to calibrate: a pipeline is rectifying one in this process.
    bool available() const;
    // A recalibration is measuring or checking, on a thread of its own and,
    // for a chip that rectifies, writing its registers: the stream must stay
    // as it is until it ends or is cancelled.
    bool busy() const;
    // The view's own items in the toolbar, on the left where each view keeps
    // its own.
    void drawToolbar();
    void draw(float x, float y, float w, float h);
    // Before the GL context goes.
    void releaseGl();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace detail
}  // namespace viewer
}  // namespace cndcam
