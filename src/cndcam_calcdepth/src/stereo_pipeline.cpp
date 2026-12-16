// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "cndcam/stereo_pipeline.hpp"
#include "cndcam/calc_depth_factory.hpp"
#include "cndcam/live_rectification.hpp"
#include "cndcam/rectify.hpp"
#include "cndcam/stereo_capabilities.hpp"
#include "cndcam/thermal_model.hpp"
#include "frame_internal.hpp"

#include <iostream>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>

#include <chrono>

#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
#include <cuda_runtime_api.h>
#endif

namespace cndcam {

namespace {

uint64_t steadyNowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count());
}

// After the depth engine has filled `out`: engines build the Frame afresh, so
// anything stamped on it before calc() would be lost.
void markStages(Frame& out, uint64_t started_ns, uint64_t rectified_ns) {
    out.pipeline_started_ns = started_ns;
    out.pipeline_rectified_ns = rectified_ns;
    out.pipeline_depth_ns = steadyNowNs();
}

} // namespace

namespace {

cv::Mat wrapMat(const ImageBuffer& buffer) {
    switch (buffer.format) {
        case PixelFormat::BGR8:
        case PixelFormat::RGB8:
            return cv::Mat(buffer.height, buffer.width, CV_8UC3,
                           const_cast<std::uint8_t*>(buffer.data), buffer.stride);
        case PixelFormat::GRAY8:
            return cv::Mat(buffer.height, buffer.width, CV_8UC1,
                           const_cast<std::uint8_t*>(buffer.data), buffer.stride);
        case PixelFormat::Z16:
            return cv::Mat(buffer.height, buffer.width, CV_16UC1,
                           const_cast<std::uint8_t*>(buffer.data), buffer.stride);
        case PixelFormat::DEPTH_F32:
        case PixelFormat::DISPARITY_F32:
            return cv::Mat(buffer.height, buffer.width, CV_32FC1,
                           const_cast<std::uint8_t*>(buffer.data), buffer.stride);
        default:
            return {};
    }
}

ImageBuffer asBuffer(cv::Mat& image, PixelFormat format) {
    if (image.empty()) return {};
    return {image.data, image.cols, image.rows, static_cast<int>(image.step), format};
}

Intrinsics toDepthIntrinsics(const CameraIntrinsics& camera) {
    Intrinsics result;
    result.width = camera.width;
    result.height = camera.height;
    result.fx = camera.fx;
    result.fy = camera.fy;
    result.cx = camera.cx;
    result.cy = camera.cy;
    result.depth_scale = 0.001;
    result.distortion_model = DistortionModel::None;
    return result;
}

cv::Mat cloneMat(const ImageBuffer& buffer) {
    cv::Mat src = wrapMat(buffer);
    return src.empty() ? cv::Mat() : src.clone();
}

void flipFrameHorizontal(const Frame& input, Frame& output) {
    cv::Mat color = cloneMat(input.color);
    cv::Mat depth = cloneMat(input.depth);
    cv::Mat confidence = cloneMat(input.confidence);
    cv::Mat disparity = cloneMat(input.disparity);

    if (!color.empty()) cv::flip(color, color, 1);
    if (!depth.empty()) cv::flip(depth, depth, 1);
    if (!confidence.empty()) cv::flip(confidence, confidence, 1);
    if (!disparity.empty()) cv::flip(disparity, disparity, 1);

    detail::wrapFrame(output, std::move(color), input.color.format,
                      std::move(depth), input.depth.format,
                      std::move(confidence), input.confidence.format,
                      std::move(disparity));
    // Mirroring changes the principal point but preserves the stereo baseline.
    output.disparity_baseline_m = input.disparity_baseline_m;
    output.intrinsics = input.intrinsics;
    const int width = output.depth.width > 0 ? output.depth.width : output.intrinsics.width;
    if (width > 0) {
        output.intrinsics.cx = static_cast<double>(width - 1) - output.intrinsics.cx;
        output.intrinsics.width = width;
    }
    output.copyCaptureMetaFrom(input);
    output.stereo_capture = input.stereo_capture;
}

} // namespace

struct StereoPipeline::Impl {
    Status last_status = Status::Ok();
    std::shared_ptr<IStereoRawSource> source;
    std::unique_ptr<ICalcDepth> depth_engine;
    std::unique_ptr<Rectifier> rectifier;
    // Runtime correction (setRectifyCorrection). The params open() was given,
    // the correction live on top of them, and a rectifier built for a new one
    // that the rectify stage has not taken up yet. The previous rectifier is
    // kept one swap longer: a RectifiedFrame handed out before the swap still
    // points into its output slots.
    StereoRectifyParams base_params;
    RectifyCorrection correction;
    std::mutex pending_mutex;
    std::unique_ptr<Rectifier> pending;
    std::unique_ptr<Rectifier> retired;
    RectifyCorrection pending_correction;   // what `pending` was built with
    RectifyCorrection active_correction;    // and `rectifier`; rectify stage only
    // Rectifiers two swaps old, no longer reachable from any handle, waiting to
    // be freed on the thread that sets corrections. Freeing one frees device
    // memory, which synchronizes the whole device -- on the rectify thread that
    // would hold the frame up behind the depth engine's work.
    std::vector<std::unique_ptr<Rectifier>> graveyard;   // under pending_mutex
    void adoptPending() {
        std::lock_guard<std::mutex> lock(pending_mutex);
        if (!pending) return;
        if (retired) graveyard.push_back(std::move(retired));
        retired = std::move(rectifier);
        rectifier = std::move(pending);
        active_correction = pending_correction;
    }
    // This pipeline as the viewer and other tools find it (live_rectification.hpp),
    // from open() to close().
    std::shared_ptr<LiveRectification> link;
    // A copy of the pair just rectified, when the link asks for one. Rectify
    // stage only. On the device path that is a download, which is why nothing
    // is copied unless asked.
    void tap(bool cuda) {
        if (!link || !link->wantsFrame() || !rectifier) return;
        if (!cuda) {
            link->offer(rectifier->leftRect(), rectifier->rightRect(), active_correction);
            return;
        }
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
        const CudaImageBuffer l = rectifier->leftRectCuda(), r = rectifier->rightRectCuda();
        int bpp = l.format == PixelFormat::GRAY8 ? 1 : (l.format == PixelFormat::BGR8 || l.format == PixelFormat::RGB8) ? 3 : 0;
        if (bpp == 0 || l.empty() || r.empty()) return;
        // A stream of its own that does not wait on the legacy default stream:
        // a plain cudaMemcpy2D would, and so wait for whatever the depth engine
        // has in flight. The rectifier has already finished its own work.
        if (!tap_stream && cudaStreamCreateWithFlags(&tap_stream, cudaStreamNonBlocking) != cudaSuccess) {
            tap_stream = nullptr;
            return;
        }
        const size_t row = static_cast<size_t>(l.width) * bpp;
        tap_left.resize(row * l.height);
        tap_right.resize(row * r.height);
        if (cudaMemcpy2DAsync(tap_left.data(), row, l.data, l.stride, row, l.height, cudaMemcpyDeviceToHost,
                              tap_stream) != cudaSuccess ||
            cudaMemcpy2DAsync(tap_right.data(), row, r.data, r.stride, row, r.height, cudaMemcpyDeviceToHost,
                              tap_stream) != cudaSuccess ||
            cudaStreamSynchronize(tap_stream) != cudaSuccess)
            return;
        ImageBuffer hl{tap_left.data(), l.width, l.height, static_cast<int>(row), l.format};
        ImageBuffer hr{tap_right.data(), r.width, r.height, static_cast<int>(row), r.format};
        link->offer(hl, hr, active_correction);
#endif
    }
    std::vector<uint8_t> tap_left, tap_right;
    mutable std::mutex thermal_mutex;
    std::condition_variable thermal_cv;
    std::thread thermal_thread;
    bool thermal_stop = false;
    std::shared_ptr<IStereoRawSource> thermal_source;
    ThermalDepthConfig thermal_cfg{};
    thermal::ThermalRuntimeState thermal_rt{};
    std::string thermal_source_str = "none";
    bool thermal_temp_valid = false;
    double thermal_temp_c = 0.0;
    bool thermal_applied = false;
    double thermal_applied_temp_c = 0.0;
    double thermal_focal_scale = 1.0;
    double thermal_dd_px = 0.0;
    double thermal_base_fx0 = 0.0;
    double thermal_baseline_m = 0.0;
    std::size_t thermal_rebuilds = 0;
    std::uint32_t thermal_poll_failures = 0;
    bool thermal_has_last_valid = false;
    std::chrono::steady_clock::time_point thermal_last_valid{};

    void applyThermalLocked() {
        const bool can_apply = thermal_cfg.enabled &&
                               std::isfinite(thermal_cfg.t_knee_c) &&
                               std::isfinite(thermal_cfg.t_upper_c) &&
                               thermal_cfg.t_upper_c > thermal_cfg.t_knee_c &&
                               thermal_temp_valid &&
                               thermal_base_fx0 > 0.0 && thermal_baseline_m > 0.0;
        double push_fs = 1.0;
        double push_dd = 0.0;
        bool should_push = false;
        if (!can_apply) {
            if (thermal_applied || thermal_focal_scale != 1.0 || thermal_dd_px != 0.0) {
                thermal_applied = false;
                thermal_focal_scale = 1.0;
                thermal_dd_px = 0.0;
                should_push = true;
            }
        } else {
            const double fs = thermal::thermalFocalScale(thermal_temp_c, thermal_cfg);
            const double dd = thermal::thermalDisparityShiftPx(thermal_base_fx0, thermal_temp_c, thermal_cfg);
            const double step_c = std::max(0.05, thermal_cfg.lut_hysteresis_c * 0.25);
            if (!thermal_applied || std::fabs(thermal_temp_c - thermal_applied_temp_c) >= step_c ||
                std::fabs(fs - thermal_focal_scale) > 1e-9 || std::fabs(dd - thermal_dd_px) > 1e-6) {
                thermal_applied = true;
                thermal_applied_temp_c = thermal_temp_c;
                thermal_focal_scale = fs;
                thermal_dd_px = dd;
                ++thermal_rebuilds;
                push_fs = fs;
                push_dd = dd;
                should_push = true;
            }
        }
        if (should_push && depth_engine) {
            depth_engine->setThermalCompensation(push_fs, push_dd);
        }
    }

    void pollThermalOnce() {
        std::shared_ptr<IStereoRawSource> src;
        ThermalDepthConfig cfg_copy;
        {
            std::lock_guard<std::mutex> lk(thermal_mutex);
            src = thermal_source;
            cfg_copy = thermal_cfg;
        }
        if (!src || !cfg_copy.enabled) return;
        auto* bt = src->as<IStereoBoardTemperature>();
        if (!bt) return;
        const Result<double> res = bt->boardTemperature();
        std::lock_guard<std::mutex> lk(thermal_mutex);
        if (res.ok() && std::isfinite(res.value())) {
            thermal_poll_failures = 0;
            thermal_last_valid = std::chrono::steady_clock::now();
            thermal_has_last_valid = true;
            thermal_temp_c = thermal::updateEmaTemperature(thermal_rt, res.value(), thermal_cfg);
            thermal_temp_valid = true;
            applyThermalLocked();
        } else {
            ++thermal_poll_failures;
        }
    }

    void startThermalThread() {
        stopThermalThread();
        std::lock_guard<std::mutex> lk(thermal_mutex);
        thermal_stop = false;
        thermal_thread = std::thread([this] {
            for (;;) {
                int interval_ms = 1000;
                bool should_poll = false;
                {
                    std::unique_lock<std::mutex> lk(thermal_mutex);
                    if (thermal_stop) return;
                    interval_ms = std::clamp(thermal_cfg.poll_interval_ms, 50, 5000);
                    should_poll = thermal_cfg.enabled && (thermal_source != nullptr);
                }
                if (should_poll) pollThermalOnce();
                std::unique_lock<std::mutex> lk(thermal_mutex);
                thermal_cv.wait_for(lk, std::chrono::milliseconds(interval_ms),
                                    [this] { return thermal_stop; });
                if (thermal_stop) return;
            }
        });
    }

    void stopThermalThread() {
        {
            std::lock_guard<std::mutex> lk(thermal_mutex);
            thermal_stop = true;
        }
        thermal_cv.notify_all();
        if (thermal_thread.joinable()) thermal_thread.join();
    }
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
    cudaStream_t tap_stream = nullptr;
    ~Impl() {
        stopThermalThread();
        if (tap_stream) cudaStreamDestroy(tap_stream);
    }
#else
    ~Impl() {
        stopThermalThread();
    }
#endif
    // What the rectifier takes in (the sensor's window) and what it puts out.
    // Equal except for a wide read, which reads more than it puts out.
    int input_width = 0;
    int input_height = 0;
    int rectify_width = 0;
    int rectify_height = 0;
    bool warned_no_host = false;   // process(): said once, see below.
    // A refused size, said once per size: every frame of it is refused, and a
    // line per frame would bury the one that says why.
    int warned_w = 0, warned_h = 0;
    void warnSizeMismatch(int w, int h) {
        if (w == warned_w && h == warned_h) return;
        warned_w = w;
        warned_h = h;
        CNDCAM_LOG_WARN("StereoPipeline", w << "x" << h << " frames do not match the "
                  << input_width << "x" << input_height
                  << " window the calibration mode describes; not rectifying them (open the"
                     " mode the calibration was made for, or pick its calibration mode)");
    }
    // The flip buffers used to live here, shared by whatever
    // called process(). They belong to RectifiedFrame now: one per frame in
    // flight, so rectify and depth can run on separate threads with nothing
    // between them to lock.
    ReferenceView reference = ReferenceView::Left;
    bool skip_rectification = false;
    // process() reuses one handle rather than allocating per frame; a caller
    // driving the two stages itself brings its own.
    RectifiedFrame scratch;
};

StereoPipeline::StereoPipeline() : impl_(std::make_unique<Impl>()) {}
StereoPipeline::~StereoPipeline() {
    // A tool may still hold the link; it must not reach this pipeline after it.
    if (impl_->link) impl_->link->detach();
}

bool StereoPipeline::open(const StereoRectifyParams& rectify_params,
                          const StereoParams& depth_params,
                          std::unique_ptr<ICalcDepth> depth_engine) {
    beginOperation();
    const bool ok = openImpl(rectify_params, depth_params, std::move(depth_engine));
    impl_->last_status = ok ? Status::Ok() : takeFailure(StatusCode::BackendError, "open failed");
    return ok;
}

Status StereoPipeline::lastStatus() const { return impl_->last_status; }

Status StereoPipeline::openWithStatus(const StereoRectifyParams& rectify_params,
                                      const StereoParams& depth_params,
                                      std::unique_ptr<ICalcDepth> depth_engine) {
    return open(rectify_params, depth_params, std::move(depth_engine)) ? Status::Ok() : lastStatus();
}

Status StereoPipeline::grabWithStatus(Frame& out) {
    return grab(out) ? Status::Ok() : lastStatus();
}

bool StereoPipeline::openImpl(const StereoRectifyParams& rectify_params,
                              const StereoParams& depth_params,
                              std::unique_ptr<ICalcDepth> depth_engine) {
    close();

    impl_->rectifier = std::make_unique<Rectifier>(rectify_params);
    if (!impl_->rectifier || !impl_->rectifier->ready()) {
        impl_->rectifier.reset();
        return false;
    }
    impl_->base_params = rectify_params;
    impl_->correction = RectifyCorrection{};
    impl_->active_correction = RectifyCorrection{};
    impl_->input_width = rectify_params.left.width;
    impl_->input_height = rectify_params.left.height;
    impl_->rectify_width = rectify_params.outputWidth();
    impl_->rectify_height = rectify_params.outputHeight();

    StereoParams effective_depth_params = depth_params;
    if (impl_->reference == ReferenceView::Right) {
        effective_depth_params.left_intrinsics =
            toDepthIntrinsics(impl_->rectifier->rightRectifiedIntrinsics());
        effective_depth_params.left_intrinsics.cx =
            static_cast<double>(impl_->rectify_width - 1) -
            effective_depth_params.left_intrinsics.cx;
    }

    if (!depth_engine) depth_engine = createCalcDepth("sgbm");
    const Status engine_status = depth_engine
        ? depth_engine->openEngine(effective_depth_params)
        : Status::Error(StatusCode::NotSupported, "no depth engine available");
    if (!engine_status.ok()) {
        recordStatus(engine_status, "StereoPipeline");   // Keep the engine's own reason.
        impl_->rectifier.reset();
        return false;
    }

    impl_->depth_engine = std::move(depth_engine);
    {
        std::lock_guard<std::mutex> lk(impl_->thermal_mutex);
        impl_->thermal_base_fx0 = (rectify_params.P1[0] > 0.0)
                                      ? rectify_params.P1[0]
                                      : rectify_params.left.fx;
        impl_->thermal_baseline_m = rectify_params.baseline_m;
        impl_->thermal_cfg =
            thermal::thermalConfigFromCalibration(rectify_params, &impl_->thermal_source_str);
        const thermal::ThermalEnvOverrideResult env_res =
            thermal::applyThermalEnvOverrides(impl_->thermal_cfg);
        if (env_res.invalid_bounds) {
            impl_->thermal_source_str = "none";
        } else if (env_res.any_applied) {
            impl_->thermal_source_str = impl_->thermal_cfg.enabled ? "env" : "none";
        }
        impl_->thermal_rt = thermal::ThermalRuntimeState{};
        impl_->thermal_temp_valid = false;
        impl_->thermal_temp_c = 0.0;
        impl_->thermal_applied = false;
        impl_->thermal_applied_temp_c = 0.0;
        impl_->thermal_focal_scale = 1.0;
        impl_->thermal_dd_px = 0.0;
        impl_->thermal_rebuilds = 0;
        impl_->thermal_poll_failures = 0;
        impl_->thermal_has_last_valid = false;
        impl_->thermal_source = impl_->source;
        impl_->applyThermalLocked();
    }
    impl_->pollThermalOnce();
    impl_->startThermalThread();

    LiveRectification::Hooks hooks;
    hooks.set_correction = [this](const RectifyCorrection& c) { return setRectifyCorrection(c); };
    hooks.correction = [this] { return rectifyCorrection(); };
    impl_->link = std::make_shared<LiveRectification>(rectify_params, std::move(hooks));
    publishLiveRectification(impl_->link);
    return true;
}

void StereoPipeline::close() {
    impl_->stopThermalThread();
    {
        std::lock_guard<std::mutex> lk(impl_->thermal_mutex);
        impl_->thermal_applied = false;
        impl_->thermal_focal_scale = 1.0;
        impl_->thermal_dd_px = 0.0;
        impl_->thermal_temp_valid = false;
        impl_->thermal_has_last_valid = false;
    }
    if (impl_->link) impl_->link->detach();
    impl_->link.reset();
    if (impl_->depth_engine) impl_->depth_engine->close();
    impl_->depth_engine.reset();
    impl_->rectifier.reset();
    {
        std::lock_guard<std::mutex> lock(impl_->pending_mutex);
        impl_->pending.reset();
        impl_->graveyard.clear();
    }
    impl_->retired.reset();
    impl_->correction = RectifyCorrection{};
    // The scratch buffers went with the rectifier: the handle's `left`/`right`
    // point into its output slots, so keeping them would name freed pixels.
    impl_->scratch = RectifiedFrame{};
}

std::vector<MemoryItem> StereoPipeline::memoryUsage() const {
    std::vector<MemoryItem> out;
    if (impl_->rectifier) out = impl_->rectifier->memoryUsage();
    if (impl_->depth_engine)
        for (MemoryItem& item : impl_->depth_engine->memoryUsage()) out.push_back(std::move(item));
    return out;
}

bool StereoPipeline::isOpen() const {
    return impl_->rectifier && impl_->rectifier->ready() &&
           impl_->depth_engine && impl_->depth_engine->isOpen();
}

void StereoPipeline::setSource(std::shared_ptr<IStereoRawSource> source) {
    impl_->source = std::move(source);
    {
        std::lock_guard<std::mutex> lk(impl_->thermal_mutex);
        impl_->thermal_source = impl_->source;
        impl_->thermal_rt = thermal::ThermalRuntimeState{};
        impl_->thermal_temp_valid = false;
        impl_->thermal_has_last_valid = false;
        impl_->thermal_poll_failures = 0;
    }
    impl_->pollThermalOnce();
}

std::shared_ptr<IStereoRawSource> StereoPipeline::source() const {
    return impl_->source;
}

void StereoPipeline::setReferenceView(ReferenceView view) {
    impl_->reference = view;
}

StereoPipeline::ReferenceView StereoPipeline::referenceView() const {
    return impl_->reference;
}

void StereoPipeline::setSkipRectification(bool enabled) {
    impl_->skip_rectification = enabled;
}

bool StereoPipeline::grab(Frame& out) {
    beginOperation();
    const bool ok = grabImpl(out);
    impl_->last_status = ok ? Status::Ok() : takeFailure(StatusCode::InternalError, "frame processing failed");
    return ok;
}

bool StereoPipeline::grabImpl(Frame& out) {
    if (!impl_->source) {
        CNDCAM_MAKE_ERROR(StatusCode::InvalidParam, "StereoPipeline", "no stereo source set");
        return false;
    }
    StereoFrame stereo;
    const Status st = impl_->source->grabFrame(stereo);
    if (!st.ok()) {
        recordStatus(st);   // Keep the source's own reason (Timeout, Disconnected, ...).
        return false;
    }
    return process(stereo, out);
}

bool StereoPipeline::prefersCudaInput(int width, int height) const {
    return !impl_->skip_rectification && impl_->depth_engine &&
           impl_->depth_engine->supportsCudaInput() &&
           width == impl_->input_width && height == impl_->input_height;
}

bool StereoPipeline::process(const StereoFrame& stereo, Frame& out) {
    if (!rectifyStage(stereo, impl_->scratch)) return false;
    if (!depthStage(impl_->scratch, out)) return false;
    out.copyCaptureMetaFrom(stereo);
    out.stereo_capture = stereo.capture;
    return true;
}

bool StereoPipeline::setRectifyCorrection(const RectifyCorrection& correction) {
    // Not isOpen(): that reads the rectifier, which the rectify stage swaps on
    // its own thread. The engine is set only by open() and close().
    if (!impl_->depth_engine) return false;
    // Built here, on the caller's thread: it takes the time of a map rebuild,
    // and the rectify stage only swaps a pointer.
    auto next = std::make_unique<Rectifier>(applyRectifyCorrection(impl_->base_params, correction));
    if (!next->ready()) return false;
    std::vector<std::unique_ptr<Rectifier>> old;   // freed here, after the lock, on this thread
    std::lock_guard<std::mutex> lock(impl_->pending_mutex);
    impl_->pending.swap(next);                     // one never taken up goes too
    if (next) old.push_back(std::move(next));
    old.swap(impl_->graveyard);
    impl_->pending_correction = correction;
    impl_->correction = correction;
    return true;
}

RectifyCorrection StereoPipeline::rectifyCorrection() const {
    std::lock_guard<std::mutex> lock(impl_->pending_mutex);
    return impl_->correction;
}

const StereoRectifyParams& StereoPipeline::rectifyParams() const { return impl_->base_params; }

bool StereoPipeline::rectifyStage(const ImageBuffer& left, const ImageBuffer& right,
                                  RectifiedFrame& out) {
    out = RectifiedFrame{};
    if (!isOpen() || left.empty() || right.empty()) return false;
    impl_->adoptPending();
    out.started_ns = steadyNowNs();

    // A pair of another size than the calibration's window is refused, not
    // resized or cut down. Either would apply a camera model to pixels it does
    // not describe -- another sensor mode, or a window cut from one -- and the
    // result rectifies, looks plausible and is wrong. The calibration tool
    // refuses the same frame.
    if (left.width != impl_->input_width || left.height != impl_->input_height ||
        right.width != impl_->input_width || right.height != impl_->input_height) {
        impl_->warnSizeMismatch(left.width, left.height);
        return false;
    }

    if (impl_->skip_rectification) {
        if (impl_->input_width != impl_->rectify_width ||
            impl_->input_height != impl_->rectify_height) {
            CNDCAM_LOG_WARN("StereoPipeline", "direct model input must match the calibration output size");
            return false;
        }
        out.input_left = cloneMat(left);
        out.input_right = cloneMat(right);
        if (out.input_left.empty() || out.input_right.empty()) return false;
        if (impl_->reference == ReferenceView::Right) {
            cv::flip(out.input_right, out.flip_left, 1);
            cv::flip(out.input_left, out.flip_right, 1);
            out.flipped = true;
            out.left = asBuffer(out.flip_left, right.format);
            out.right = asBuffer(out.flip_right, left.format);
        } else {
            out.left = asBuffer(out.input_left, left.format);
            out.right = asBuffer(out.input_right, right.format);
        }
        out.rectified_ns = steadyNowNs();
        return true;
    }

    // The right-eye reference keeps its own buffers: the pair is flipped
    // between rectification and depth, and the result has to be flipped back.
    // It is a host path either way -- the flip has nowhere to happen on the
    // device side -- so it is settled here rather than in depthStage().
    if (impl_->reference == ReferenceView::Right) {
        if (!impl_->rectifier->rectify(left, right)) return false;
        impl_->tap(false);
        const cv::Mat left_rect = cloneMat(impl_->rectifier->leftRect());
        const cv::Mat right_rect = cloneMat(impl_->rectifier->rightRect());
        if (left_rect.empty() || right_rect.empty()) return false;
        cv::flip(right_rect, out.flip_left, 1);
        cv::flip(left_rect, out.flip_right, 1);
        out.flipped = true;
        out.left = asBuffer(out.flip_left, impl_->rectifier->rightRect().format);
        out.right = asBuffer(out.flip_right, impl_->rectifier->leftRect().format);
        out.rectified_ns = steadyNowNs();
        return true;
    }

    if (impl_->depth_engine->supportsCudaInput() &&
        impl_->depth_engine->deviceOutputForHostInput() &&
        impl_->rectifier->rectifyCuda(left, right)) {
        out.cuda = true;
        out.cuda_left = impl_->rectifier->leftRectCuda();
        out.cuda_right = impl_->rectifier->rightRectCuda();
        out.cuda_lease = impl_->rectifier->cudaOutputLease();
        out.rectified_ns = steadyNowNs();
        impl_->tap(true);
        return true;
    }
    if (!impl_->rectifier->rectify(left, right)) return false;
    impl_->tap(false);
    out.left = impl_->rectifier->leftRect();
    out.right = impl_->rectifier->rightRect();
    out.rectified_ns = steadyNowNs();
    return true;
}

bool StereoPipeline::rectifyStage(const StereoFrame& stereo, RectifiedFrame& out) {
    out = RectifiedFrame{};
    if (!isOpen()) return false;
    impl_->adoptPending();

    // A source that captured straight onto the device offers the pair there as
    // well as in host memory. Taking that view saves an upload the host path
    // would do inside rectifyCuda(), so it is tried first -- but only when the
    // engine can consume a device input at all, and it falls through to the
    // host pair on any mismatch rather than failing the frame.
    const uint64_t started_ns = steadyNowNs();
    if (!stereo.cuda_left.empty() && !stereo.cuda_right.empty() &&
        impl_->depth_engine && impl_->depth_engine->supportsCudaInput() &&
        impl_->reference != ReferenceView::Right &&
        !impl_->skip_rectification &&
        stereo.cuda_left.width == impl_->input_width &&
        stereo.cuda_left.height == impl_->input_height &&
        impl_->rectifier->rectifyCuda(stereo.cuda_left, stereo.cuda_right)) {
        out.cuda = true;
        out.cuda_left = impl_->rectifier->leftRectCuda();
        out.cuda_right = impl_->rectifier->rightRectCuda();
        out.cuda_lease = impl_->rectifier->cudaOutputLease();
        out.started_ns = started_ns;
        out.rectified_ns = steadyNowNs();
        impl_->tap(true);
        return true;
    }
    if (stereo.left.empty() || stereo.right.empty()) {
        if (!stereo.cuda_left.empty() &&
            (stereo.cuda_left.width != impl_->input_width ||
             stereo.cuda_left.height != impl_->input_height)) {
            impl_->warnSizeMismatch(stereo.cuda_left.width, stereo.cuda_left.height);
            return false;
        }
        // The device path was the only one this frame had -- the source was
        // told nobody reads the host pair -- and it did not run. Said once,
        // because a bare false here looks like a camera that stopped.
        if (!impl_->warned_no_host) {
            impl_->warned_no_host = true;
            CNDCAM_LOG_WARN("StereoPipeline", "no host frames and the device path did not run;"
                         " the source was asked to skip the download");
        }
        return false;
    }
    if (!rectifyStage(stereo.left, stereo.right, out)) return false;
    out.started_ns = started_ns;
    return true;
}

bool StereoPipeline::depthStage(const RectifiedFrame& in, Frame& out) {
    if (!isOpen() || !impl_->depth_engine) return false;

    if (in.cuda) {
        if (in.cuda_left.empty() || in.cuda_right.empty()) return false;
        auto* leased = dynamic_cast<ICudaInputLease*>(impl_->depth_engine.get());
        Status st;
        if (leased && in.cuda_lease) {
            if (!leased->calcCudaWithLease(in.cuda_left, in.cuda_right, in.cuda_lease, out)) {
                st = impl_->depth_engine->lastStatus();
                if (st.ok())
                    st = Status::Error(StatusCode::BackendError,
                                       "CUDA depth computation failed (engine gave no reason)");
            }
        } else {
            st = impl_->depth_engine->calcCudaFrame(in.cuda_left, in.cuda_right, out);
        }
        if (!st.ok()) {
            recordStatus(st);
            return false;
        }
        markStages(out, in.started_ns, in.rectified_ns);
        return true;
    }
    if (in.left.empty() || in.right.empty()) return false;

    if (in.flipped) {
        // Metered on the flipped pair, so the result comes back flipped too.
        Frame flipped_output;
        if (const Status st = impl_->depth_engine->calcFrame(in.left, in.right, flipped_output); !st.ok()) {
            recordStatus(st);
            return false;
        }
        flipFrameHorizontal(flipped_output, out);
        markStages(out, in.started_ns, in.rectified_ns);
        return true;
    }
    if (const Status st = impl_->depth_engine->calcFrame(in.left, in.right, out); !st.ok()) {
        recordStatus(st);
        return false;
    }
    markStages(out, in.started_ns, in.rectified_ns);
    return true;
}

bool StereoPipeline::process(const ImageBuffer& left, const ImageBuffer& right, Frame& out) {
    return rectifyStage(left, right, impl_->scratch) &&
           depthStage(impl_->scratch, out);
}

PixelFormat StereoPipeline::preferredInputFormat() const {
    return impl_->depth_engine ? impl_->depth_engine->preferredInputFormat()
                               : PixelFormat::BGR8;
}

Intrinsics StereoPipeline::intrinsics() const {
    return impl_->depth_engine ? impl_->depth_engine->intrinsics() : Intrinsics{};
}

double StereoPipeline::baseline() const {
    return impl_->rectifier ? impl_->rectifier->baseline() : 0.0;
}

void StereoPipeline::setFilterParams(const StereoParams& params) {
    if (impl_->depth_engine) impl_->depth_engine->setFilterParams(params);
}

void StereoPipeline::setThermalCompensationConfig(const ThermalDepthConfig& cfg) {
    {
        std::lock_guard<std::mutex> lk(impl_->thermal_mutex);
        impl_->thermal_cfg = cfg;
        if (impl_->thermal_cfg.enabled &&
            (!std::isfinite(impl_->thermal_cfg.t_knee_c) ||
             !std::isfinite(impl_->thermal_cfg.t_upper_c) ||
             impl_->thermal_cfg.t_upper_c <= impl_->thermal_cfg.t_knee_c)) {
            impl_->thermal_cfg.enabled = false;
            impl_->thermal_source_str = "none";
        } else {
            impl_->thermal_source_str = impl_->thermal_cfg.enabled ? "api" : "none";
        }
        impl_->applyThermalLocked();
    }
    impl_->pollThermalOnce();
}

ThermalDepthConfig StereoPipeline::thermalCompensationConfig() const {
    std::lock_guard<std::mutex> lk(impl_->thermal_mutex);
    return impl_->thermal_cfg;
}

ThermalDepthStatus StereoPipeline::thermalCompensationStatus() const {
    std::lock_guard<std::mutex> lk(impl_->thermal_mutex);
    ThermalDepthStatus st;
    st.hardware_profile = impl_->thermal_cfg.profile;
    const ThermalHardwareProfileSpec spec = getThermalHardwareProfileSpec(st.hardware_profile);
    st.profile_calibrated = spec.calibrated;
    st.flash_calibrated = (impl_->thermal_source_str == "eeprom");
    st.supported = (impl_->thermal_base_fx0 > 0.0 && impl_->thermal_baseline_m > 0.0);
    st.active = impl_->thermal_applied;
    st.temperature_valid = impl_->thermal_temp_valid;
    st.temperature_c = impl_->thermal_temp_c;
    st.lut_temperature_c = impl_->thermal_applied_temp_c;
    st.focal_scale = impl_->thermal_focal_scale;
    st.disparity_shift_px = impl_->thermal_dd_px;
    st.base_fx_px = impl_->thermal_base_fx0;
    st.effective_fx_px = impl_->thermal_base_fx0 * impl_->thermal_focal_scale;
    st.baseline_m = impl_->thermal_baseline_m;
    st.lut_rebuilds = impl_->thermal_rebuilds;
    st.temp_poll_failures = impl_->thermal_poll_failures;
    if (impl_->thermal_has_last_valid) {
        st.last_temp_age_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - impl_->thermal_last_valid).count();
    }
    st.source = impl_->thermal_source_str;
    return st;
}

bool StereoPipeline::copyColorToHost(const Frame& frame, cv::Mat& out) {
    const ImageBuffer& host = frame.color;
    if (!host.empty() &&
        (host.format == PixelFormat::BGR8 || host.format == PixelFormat::RGB8)) {
        const cv::Mat view(host.height, host.width, CV_8UC3, const_cast<uint8_t*>(host.data),
                           static_cast<size_t>(host.stride));
        if (host.format == PixelFormat::RGB8) cv::cvtColor(view, out, cv::COLOR_RGB2BGR);
        else view.copyTo(out);
        return true;
    }
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
    // The device path's colour is always BGR8: the engines convert before
    // they hand it over, for the viewer's sake.
    const CudaImageBuffer& device = frame.cuda_color;
    if (device.empty() || device.format != PixelFormat::BGR8) return false;
    if (cudaDeviceSynchronize() != cudaSuccess) return false;
    out.create(device.height, device.width, CV_8UC3);
    return cudaMemcpy2D(out.data, out.step, device.data, static_cast<size_t>(device.stride),
                        static_cast<size_t>(device.width) * 3,
                        static_cast<size_t>(device.height),
                        cudaMemcpyDeviceToHost) == cudaSuccess;
#else
    return false;
#endif
}

bool StereoPipeline::copyDepthToHost(const Frame& frame, cv::Mat& out) {
    const ImageBuffer& host = frame.depth;
    if (!host.empty() && host.format == PixelFormat::Z16) {
        cv::Mat(host.height, host.width, CV_16UC1, const_cast<uint8_t*>(host.data),
                static_cast<size_t>(host.stride)).copyTo(out);
        return true;
    }
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
    const CudaImageBuffer& device = frame.cuda_depth;
    if (device.empty() || device.format != PixelFormat::Z16) return false;
    // Every stream, not just the default one: an engine may write its depth on
    // a non-blocking stream, which a plain copy would not wait for.
    if (cudaDeviceSynchronize() != cudaSuccess) return false;
    out.create(device.height, device.width, CV_16UC1);
    return cudaMemcpy2D(out.data, out.step, device.data, static_cast<size_t>(device.stride),
                        static_cast<size_t>(device.width) * sizeof(uint16_t),
                        static_cast<size_t>(device.height),
                        cudaMemcpyDeviceToHost) == cudaSuccess;
#else
    return false;
#endif
}

} // namespace cndcam
