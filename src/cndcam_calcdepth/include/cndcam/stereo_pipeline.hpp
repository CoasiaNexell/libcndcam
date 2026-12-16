// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/depth_capabilities.hpp"
#include "cndcam/export.hpp"
#include "cndcam/icalc_depth.hpp"
#include "cndcam/istereo_raw_source.hpp"
#include "cndcam/rectify_correction.hpp"
#include "cndcam/rectify_params.hpp"
#include "cndcam/status.hpp"
#include <memory>
#include <vector>
#include <opencv2/core.hpp>

namespace cndcam {

// One frame's worth of rectified stereo, and the working space that produced it.
//
// This is what rectifyStage() fills and depthStage() consumes, and holding one
// is what lets the two run on separate threads. The scratch below used to live
// in the pipeline, shared by whatever called process(); here each frame in
// flight owns its own, so there is nothing between the two stages to protect.
//
// Normally `left`/`right` point into the rectifier's output slots. With
// rectification bypassed, the images below own a copy instead.
struct RectifiedFrame {
    // Which path rectifyStage() took. depthStage() must follow the same one:
    // on the device path the host buffers below are empty.
    bool cuda = false;
    ImageBuffer left, right;
    CudaImageBuffer cuda_left, cuda_right;
    std::shared_ptr<void> cuda_lease; // Prevent recycling while inference/display use the pair.
    // Own the pixels when input bypasses the rectifier.
    cv::Mat input_left, input_right;
    // Set when the reference view is the right eye. That path flips the pair
    // between rectification and depth, so it keeps its own buffers and the
    // depth result has to be flipped back -- depthStage() does both.
    bool flipped = false;

    uint64_t started_ns = 0;      // rectifyStage() entered
    uint64_t rectified_ns = 0;    // and finished

    // Working space, owned per frame rather than shared. Empty whenever the
    // step that fills it was not needed.
    cv::Mat flip_left, flip_right;

    bool empty() const { return !cuda && left.empty(); }
};

// Composes stereo capture, rectification, and software depth computation into
// one boundary that outputs the same Frame type used by hardware depth cameras.
class StereoPipeline {
public:
    enum class ReferenceView {
        Left,
        Right
    };

    CNDCAM_API StereoPipeline();
    CNDCAM_API ~StereoPipeline();

    StereoPipeline(const StereoPipeline&) = delete;
    StereoPipeline& operator=(const StereoPipeline&) = delete;

    CNDCAM_API bool open(const StereoRectifyParams& rectify_params,
              const StereoParams& depth_params,
              std::unique_ptr<ICalcDepth> depth_engine = {});
    CNDCAM_API void close();
    CNDCAM_API bool isOpen() const;
    // Why the last open()/grab() returned false (Ok after a success).
    CNDCAM_API Status lastStatus() const;
    // open()/grab() with the reason as the result; never Ok on failure.
    CNDCAM_API Status openWithStatus(const StereoRectifyParams& rectify_params,
                                     const StereoParams& depth_params,
                                     std::unique_ptr<ICalcDepth> depth_engine = {});
    CNDCAM_API Status grabWithStatus(Frame& out);

    CNDCAM_API void setSource(std::shared_ptr<IStereoRawSource> source);
    CNDCAM_API std::shared_ptr<IStereoRawSource> source() const;
    CNDCAM_API void setReferenceView(ReferenceView view);
    CNDCAM_API ReferenceView referenceView() const;
    // Feed source pixels directly to the depth engine (for reference PNG replay).
    CNDCAM_API void setSkipRectification(bool enabled);

    // Re-align the right eye's rectification while streaming -- recalibration's
    // result (cndcam/rectify_correction.hpp), relative to the params open() was
    // given. Live only: nothing is written, and close() or the next open()
    // drops it. The maps are rebuilt here, on the caller's thread; the rectify
    // stage takes them up at its next frame. A frame already handed out keeps
    // the maps it was made with. Identity restores the params as opened.
    CNDCAM_API bool setRectifyCorrection(const RectifyCorrection& correction);
    CNDCAM_API RectifyCorrection rectifyCorrection() const;
    // The params as open() was given them, before any runtime correction --
    // what a Recalibrator for this pipeline is built from.
    CNDCAM_API const StereoRectifyParams& rectifyParams() const;

    CNDCAM_API bool grab(Frame& out);
    CNDCAM_API bool process(const StereoFrame& stereo, Frame& out);

    // process() in two halves, for a caller that wants them on separate
    // threads. process() is these two in a row and is unchanged for everyone
    // else.
    //
    // The handle carries which path was taken as well as the pixels, because
    // the choice between the device and host paths is made inside
    // rectifyStage() and depthStage() has to follow it. Give depthStage() the
    // handle from the rectifyStage() call before it, not an older one: the
    // rectifier keeps two output slots, so a handle is good for exactly one
    // more frame.
    CNDCAM_API bool rectifyStage(const StereoFrame& stereo, RectifiedFrame& out);
    CNDCAM_API bool rectifyStage(const ImageBuffer& left, const ImageBuffer& right,
                      RectifiedFrame& out);
    CNDCAM_API bool depthStage(const RectifiedFrame& in, Frame& out);
    // Whether a pair captured at this size would be consumed on the device,
    // i.e. whether process() will take the CUDA path and never look at the
    // host images. A source that can skip its download asks this first.
    CNDCAM_API bool prefersCudaInput(int width, int height) const;
    CNDCAM_API bool process(const ImageBuffer& left, const ImageBuffer& right, Frame& out);

    // Input format the configured depth engine wants; see
    // ICalcDepth::preferredInputFormat(). BGR8 before open().
    CNDCAM_API PixelFormat preferredInputFormat() const;

    CNDCAM_API Intrinsics intrinsics() const;
    CNDCAM_API double baseline() const;
    CNDCAM_API void setFilterParams(const StereoParams& params);
    CNDCAM_API void setThermalCompensationConfig(const ThermalDepthConfig& cfg);
    CNDCAM_API ThermalDepthConfig thermalCompensationConfig() const;
    CNDCAM_API ThermalDepthStatus thermalCompensationStatus() const;
    // The rectifier's buffers, then the depth engine's. Allocation finishes on
    // the first frame, so ask after one has gone through.
    CNDCAM_API std::vector<MemoryItem> memoryUsage() const;

    // A host copy of `frame.depth` -- Z16, before any filter -- from whichever
    // side the frame carries it on. On the device path that is a view into the
    // depth engine's own buffer, which its next calc() overwrites, so call this
    // on the thread that ran depthStage() and before it runs again. For a
    // one-off save, not per frame: the device copy waits for the GPU to finish.
    // False when the frame has no depth, or has it only on the device in a
    // build without CUDA.
    CNDCAM_API static bool copyDepthToHost(const Frame& frame, cv::Mat& out);
    // The same for `frame.color`, the rectified reference eye, as BGR8 --
    // converted when the frame carries RGB8. Same rules as above.
    CNDCAM_API static bool copyColorToHost(const Frame& frame, cv::Mat& out);

private:
    bool openImpl(const StereoRectifyParams& rectify_params, const StereoParams& depth_params,
                  std::unique_ptr<ICalcDepth> depth_engine);
    bool grabImpl(Frame& out);
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cndcam
