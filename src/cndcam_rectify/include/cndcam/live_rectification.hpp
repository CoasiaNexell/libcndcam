// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// A running rectification, reachable from outside the code that runs it.
//
// A StereoPipeline publishes one of these when it opens, and withdraws it when
// it closes. A tool in the same process -- the viewer's Calibration view --
// finds it with currentLiveRectification() and can, without the application
// passing anything along:
//
//   - read the params frames are rectified with, and the live correction
//   - set a live correction (StereoPipeline::setRectifyCorrection())
//   - ask for copies of rectified pairs, at a rate it chooses
//
// That is all recalibration needs from a stream, which is why it is the whole
// of it. Copies cost a download on the device path, so none are made until
// they are asked for, and they stop when the asker stops asking.
//
// Calls from either side may come from any thread. After detach() -- the
// pipeline closed -- every call fails or returns nothing; a holder of the
// shared_ptr finds out from attached().
#include "cndcam/export.hpp"
#include "cndcam/image_buffer.hpp"
#include "cndcam/stereo_calibration.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace cndcam {

class LiveRectification {
public:
    struct Hooks {
        // Rectify with `correction` on top of the base params from now on.
        std::function<bool(const RectifyCorrection& correction)> set_correction;
        // What is set now.
        std::function<RectifyCorrection()> correction;
        // Optional, for a source whose own calibration can be rewritten with it
        // (a CND: IChipCorrectionStore::writeChipCorrectionToModule). PERSISTENT.
        // The source's current calibration is saved into `backup_dir` first;
        // `note` says where it went, or why nothing was written.
        std::function<bool(const CalibrationCorrection& absolute, const std::string& backup_dir,
                           std::string& note)>
            write_to_source;
    };

    // A rectified pair, owned. Its view methods are exported explicitly because
    // the viewer calls them from another DLL; pixel storage stays header-defined.
    struct Pair {
        std::vector<std::uint8_t> left, right;
        int width = 0, height = 0, stride = 0;
        PixelFormat format = PixelFormat::Unknown;
        RectifyCorrection made_with;   // on top of the base params
        std::uint64_t sequence = 0;    // counts up, one per pair offered
        CNDCAM_API ImageBuffer leftView() const;
        CNDCAM_API ImageBuffer rightView() const;
    };

    CNDCAM_API LiveRectification(const StereoRectifyParams& base, Hooks hooks);
    CNDCAM_API ~LiveRectification();
    LiveRectification(const LiveRectification&) = delete;
    LiveRectification& operator=(const LiveRectification&) = delete;

    // --- The pipeline's side.

    // The pipeline is closing. Waits for a set_correction() under way.
    CNDCAM_API void detach();
    // Cheap: whether a copy of the pair just rectified is wanted now.
    CNDCAM_API bool wantsFrame() const;
    // Hand a copy over. Host images, same size and format for both eyes.
    CNDCAM_API void offer(const ImageBuffer& left, const ImageBuffer& right, const RectifyCorrection& made_with);

    // --- A consumer's side.

    CNDCAM_API bool attached() const;
    // As the pipeline was opened with: fixed for its lifetime.
    CNDCAM_API const StereoRectifyParams& baseParams() const;
    CNDCAM_API RectifyCorrection correction() const;
    CNDCAM_API bool setCorrection(const RectifyCorrection& correction);
    // Whether the source's own calibration can be rewritten (Hooks::write_to_source),
    // and doing it. PERSISTENT.
    CNDCAM_API bool canWriteToSource() const;
    CNDCAM_API bool writeToSource(const CalibrationCorrection& absolute, const std::string& backup_dir,
                                  std::string& note);
    // Copies wanted, at most this many a second; 0 stops them.
    CNDCAM_API void requestFrames(double per_second);
    // The newest pair offered since the last one taken. False when there is
    // none newer. What `out` held is given back to be filled next, so pass the
    // same Pair each time and nothing is allocated per frame.
    CNDCAM_API bool takeFrame(Pair& out);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Make `link` the current one. Kept weakly: it stops being found once its
// owner lets it go or detaches it.
CNDCAM_API void publishLiveRectification(const std::shared_ptr<LiveRectification>& link);
// The one published last that is still attached; null when there is none.
CNDCAM_API std::shared_ptr<LiveRectification> currentLiveRectification();

}  // namespace cndcam
