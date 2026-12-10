// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Disparity-domain depth post-processing.
//
// Every filter here works on a disparity map in pixels: cv::Mat CV_32FC1,
// where 0 marks an invalid pixel. Stereo matching error is roughly constant in
// disparity, so one threshold in pixels means the same thing at every
// distance; the same threshold in millimetres does not, because depth noise
// grows with Z squared.
//
// The library publishes raw data only (Frame::depth and, for host stereo,
// Frame::disparity). Applications, the viewer and the ROS 2 node call these
// functions themselves, in the order and with the parameters they choose.
//
// Depth input goes through toDisparity() first and comes back with toDepth().
// Stateless filters are free functions; filters that keep history across
// frames are objects the caller owns, one per stream.
#include "cndcam/status.hpp"

#include <opencv2/core.hpp>

#include <memory>

namespace cndcam::depthfilter {

// f * B: the rectified focal length in pixels times the stereo baseline in
// millimetres. Z[mm] = fb_px_mm / d[px] and d[px] = fb_px_mm / Z[mm].
struct DispScale {
    double fb_px_mm = 0.0;

    bool valid() const { return fb_px_mm > 0.0; }

    // fx_px: rectified focal length of the image the disparity is measured in.
    // baseline_m: stereo baseline in metres.
    static DispScale fromCalibration(double fx_px, double baseline_m) {
        return DispScale{fx_px * baseline_m * 1000.0};
    }
};

// Z16 depth (CV_16UC1, raw units of depth_scale metres) to disparity in
// pixels (CV_32FC1). A zero depth stays a zero disparity. `disparity` is
// (re)allocated to the input size.
// InvalidParam: empty input, a type other than CV_16UC1, depth_scale <= 0 or
// an invalid scale.
Status toDisparity(const cv::Mat& depth, double depth_scale, const DispScale& scale,
                   cv::Mat& disparity);

// Disparity in pixels (CV_32FC1) back to Z16 depth (CV_16UC1) in units of
// depth_scale metres, rounded to the nearest unit. A disparity <= 0, NaN or
// one whose depth does not fit in 16 bits becomes 0 (invalid).
// InvalidParam: empty input, a type other than CV_32FC1, depth_scale <= 0 or
// an invalid scale.
Status toDepth(const cv::Mat& disparity, const DispScale& scale, double depth_scale,
               cv::Mat& depth);

// ---------------------------------------------------------------------------
// Stateless filters. Each one takes a CV_32FC1 disparity map in pixels and
// returns InvalidParam for an empty map, another type, or a parameter out of
// its documented range. A pixel that is <= 0 or not finite counts as invalid
// and comes out as 0.
// ---------------------------------------------------------------------------

struct HoleFillParams {
    // When the valid pixels on the two sides of a hole differ by at most this
    // much, the hole is filled with a ramp between them; otherwise with the
    // farther side. Must be >= 0.
    float max_diff_px = 1.0f;
    // Longest hole, in pixels, that is filled. 0 fills holes of any length.
    int max_width = 16;
};

// Hole filling along rows, then along columns over what the rows left. A run
// of invalid pixels with a valid pixel at both ends of its line, at most
// max_width long, is filled: linearly between the two ends when they differ
// by at most max_diff_px (a sloped surface stays sloped), otherwise with the
// smaller of the two disparities -- the farther surface, so a hole next to a
// foreground edge does not grow the foreground. A run that touches the image
// border along its line is left alone.
Status holeFill(cv::Mat& disparity, const HoleFillParams& params = {});

// Downsampling by picking one pixel per factor x factor block: output pixel
// (x, y) is input pixel (x * factor + factor / 2, y * factor + factor / 2).
// The output size is (width / factor, height / factor), each rounded down to a
// multiple of 4. Picking rather than averaging keeps invalid pixels invalid
// and depth edges sharp; it does not reduce noise. factor 1..8; 1 copies.
Status decimate(const cv::Mat& disparity, int factor, cv::Mat& out);

// Invalidate pixels whose depth lies outside [min_m, max_m]. min_m = 0 keeps
// everything near; max_m = 0 keeps everything far. InvalidParam for a negative
// limit, max_m < min_m (when both are set), or an invalid scale.
Status threshold(cv::Mat& disparity, const DispScale& scale, double min_m, double max_m);

struct EdgePreservingParams {
    // Number of diffusion steps, 1..10.
    int iterations = 1;
    // Edge scale in pixels of disparity: a neighbour that differs by sigma_px
    // pulls with weight exp(-1). Must be > 0.
    float sigma_px = 3.84f;
    // Step size, 0 < lambda <= 0.25 (larger than 0.25 can overshoot).
    float lambda = 0.1f;
};

// Edge-preserving smoothing by anisotropic diffusion over the 4-neighbourhood:
// each step moves a pixel towards each valid neighbour n by
// lambda * exp(-(n - d)^2 / sigma_px^2) * (n - d). Small differences are
// averaged away, large ones (depth edges) barely move. All pixels of a step
// read the previous step's values. Invalid pixels and pixels outside the
// image take no part; holes are not filled.
Status edgePreserving(cv::Mat& disparity, const EdgePreservingParams& params = {});

// ---------------------------------------------------------------------------
// Reduced-resolution processing: filter a small copy, then merge it back.
//
//   cv::Mat small;
//   subsample(d, 3, small);              // block median
//   edgePreserving(small); holeFill(small); ...
//   applySubsampled(d, small, 3);        // back into the full map
//
// The filters then cost about 1 / factor^2 of the full-size run, and the
// full map keeps its own detail wherever it disagrees with the small one.
// ---------------------------------------------------------------------------

// One output pixel per factor x factor block: the median of the block's valid
// pixels, 0 when it has none. The output is ceil(width / factor) x
// ceil(height / factor); the last blocks may be partial. factor 2..8.
Status subsample(const cv::Mat& disparity, int factor, cv::Mat& small);

struct ApplySubsampledParams {
    // A full-size pixel takes the merged value only when it is within this
    // many pixels of it; farther pixels keep their own value. Must be > 0.
    float threshold_px = 8.0f;
    // Also fill full-size holes where the small map has a value.
    bool fill_holes = false;
};

// Merges a (filtered) small map produced from `disparity` by subsample(...,
// factor, ...) back into `disparity`. The small map is upsampled bilinearly
// over its valid pixels (block centres at (i + 0.5) * factor - 0.5). A small
// map invalid around a pixel leaves that pixel as it is. InvalidParam when
// `small` does not have the size subsample() gives for `disparity` and
// `factor`.
Status applySubsampled(cv::Mat& disparity, const cv::Mat& small, int factor,
                       const ApplySubsampledParams& params = {});

// ---------------------------------------------------------------------------
// Temporal filter. Keeps one frame of history per pixel, so one object serves
// one stream; give each stream (and each resolution) its own.
// ---------------------------------------------------------------------------

struct TemporalParams {
    // Weight of the new frame, 0 < alpha <= 1. 1 disables smoothing.
    float alpha = 0.4f;
    // A change of at least this many pixels is a real change (motion, an
    // edge moving past), not noise: the pixel restarts from the new value
    // instead of blending. Must be > 0.
    float reset_threshold_px = 2.0f;
    // How many consecutive frames a pixel that drops out keeps its last
    // value. 0 keeps holes as holes. 0..8.
    int hole_persist_frames = 1;
};

class TemporalFilter {
public:
    explicit TemporalFilter(const TemporalParams& params = {});
    ~TemporalFilter();
    TemporalFilter(TemporalFilter&&) noexcept;
    TemporalFilter& operator=(TemporalFilter&&) noexcept;
    TemporalFilter(const TemporalFilter&) = delete;
    TemporalFilter& operator=(const TemporalFilter&) = delete;

    // Filters one frame in place against the history, then makes it the
    // history. Per pixel: valid and within reset_threshold_px of the previous
    // output -> alpha * new + (1 - alpha) * previous; valid otherwise -> the
    // new value; invalid -> the previous output for up to
    // hole_persist_frames frames, then 0. A frame of another size starts the
    // history over. InvalidParam for a map that is empty or not CV_32FC1, or
    // when the parameters given at construction were out of range.
    Status process(cv::Mat& disparity);

    // Forget the history; the next frame passes through unchanged.
    void reset();

    // Takes effect from the next frame; the history is kept.
    Status setParams(const TemporalParams& params);
    TemporalParams params() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cndcam::depthfilter
