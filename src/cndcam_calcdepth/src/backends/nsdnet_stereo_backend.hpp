// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/icalc_depth.hpp"
#include "nsdnet_input_pack.hpp"
#include <opencv2/core.hpp>
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
#include <opencv2/core/cuda.hpp>
#endif
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

class TensorRTInference;  // vendored TensorRT engine runner (reused as-is)

namespace cndcam {

// AI stereo depth backend backed by the NSDNet TensorRT engine.
//
// Rectified left/right images -> NCHW float tensor -> TensorRT disparity ->
// metric depth (Z = fx*baseline / disparity). It implements the same ICalcDepth
// contract as SgbmStereoBackend, so the pipeline and viewer need no changes.
//
// The input layout is auto-detected from the engine's I/O tensors:
//   one input,  [1,6,H,W]   -> channel-concat: channels 0-2 = left, 3-5 = right
//   one input,  [1,3,H,2*W] -> side-by-side:  left in the left half, right in the right
//   two inputs, [1,3,H,W]   -> split: left and right are separate engine inputs
// The split layout is what the nsdnetv1 sceneflow engines use (the engine
// exporter's `model_input_combined = 0`); the first two are the combined variants. Engine
// input order decides which tensor is left and which is right.
// The output is treated as a disparity map (pixels, at the model input scale);
// its (H,W) is taken from the last two dimensions of the engine output shape.
//
// Input assumption: left/right frames are already rectified. For metric depth,
// open() must receive a calibrated left_intrinsics.fx and baseline_m.
class NsdnetStereoBackend final : public ICalcDepth, public ICudaInputLease {
public:
    NsdnetStereoBackend();
    // Defined out-of-line in the .cpp where TensorRTInference is a complete type;
    // required because the std::unique_ptr<TensorRTInference> member is held with
    // only a forward declaration in this header.
    ~NsdnetStereoBackend() override;

    bool open(const StereoParams& params = {}) override;
    Status lastStatus() const override { return last_status_; }
    void close() override;
    bool isOpen() const override;
    bool calc(const ImageBuffer& left, const ImageBuffer& right, Frame& out) override;
    // Zero-copy path: the rectified pair is already on the GPU, so pack straight
    // into TensorRT's input buffers, run, and turn the output into Z16 depth
    // without it ever reaching the host. StereoPipeline::process() takes this
    // whenever supportsCudaInput() agrees and the rectifier has a CUDA backend.
    bool supportsCudaInput() const override;
    bool calcCuda(const CudaImageBuffer& left, const CudaImageBuffer& right,
                  Frame& out) override;
    bool calcCudaWithLease(const CudaImageBuffer& left, const CudaImageBuffer& right,
                           const std::shared_ptr<void>& lease, Frame& out) override;
    Intrinsics intrinsics() const override;
    void setThermalCompensation(double focal_scale, double disparity_shift_px) override;
    // Its own buffers only. The engine's activations and weights are
    // TensorRT's and are not in it.
    std::vector<MemoryItem> memoryUsage() const override;

    // Toggle per-stage timing after open(), so a benchmark can exclude warm-up
    // frames -- the first inference carries TensorRT's lazy setup and would
    // otherwise dominate the average. Resets the accumulator.
    void setStageTiming(bool enable) { stage_timing_ = enable; timing_ = StageTiming{}; }
    // Print whatever has accumulated, for a run that ends before the 60-frame
    // report fires. No-op when nothing has been measured.
    void flushStageTiming();

    // Keep a copy of each frame's network disparity for lastDisparity().
    // Off by default: the copy is pure overhead for a live pipeline (a 960x540
    // float map is 2 MB per frame, 62 MB/s at 30 fps) and only offline
    // comparison against a golden disparity map needs it.
    void setCaptureDisparity(bool enable) { capture_disparity_ = enable; }
    bool captureDisparity() const { return capture_disparity_; }

    // Raw network disparity from the most recent calc(), in per-image model
    // input pixels, already cropped to the letterbox content region so it lines
    // up with the rectified input. Empty unless setCaptureDisparity(true) was
    // called before calc().
    //
    // Frame carries only metric Z16 depth, and Z = fx*b/d both quantizes to
    // whole millimetres and drops everything past 65535 mm, so disparity cannot
    // be recovered from it faithfully. This exists so offline tooling can
    // compare against a golden disparity map in the domain the engine actually
    // emits.
    const cv::Mat& lastDisparity() const { return last_disparity_; }

private:
    bool openImpl(const StereoParams& params);
    bool calcImpl(const ImageBuffer& left, const ImageBuffer& right, Frame& out);
    bool calcCudaImpl(const CudaImageBuffer& left, const CudaImageBuffer& right,
                      const std::shared_ptr<void>& lease, Frame& out);
    Status last_status_ = Status::Ok();
    // Build the NCHW float input tensor(s) from a rectified left/right pair.
    bool fillInputTensors(const cv::Mat& left_bgr, const cv::Mat& right_bgr);
    // Accumulate one frame's stage times and print a summary every
    // kTimingReportFrames frames.
    void reportStageTiming(double convert_ms, double pack_ms, double infer_ms,
                           double depth_ms, double total_ms);
    void printStageTiming();
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
    // Shared tail of calcCuda(): disparity already in TensorRT's output buffer ->
    // Z16 depth + confidence -> Frame, all on the device.
    bool finishCuda(const cv::cuda::GpuMat& left_rect, PixelFormat color_format,
                    const nsdnet::ContentRect& content, Frame& out,
                    const std::shared_ptr<void>& lease);
#endif

    float       confidence_threshold_ = 0.5f;
    bool        is_open_    = false;
    int         width_      = 1280;   // Rectified input width used for fx scaling
    int         height_     = 720;
    int         output_width_ = 0;   // Zero pair preserves rectified input size.
    int         output_height_ = 0;
    double      baseline_m_ = 0.06;
    Intrinsics  intr_;

    std::string engine_path_;
    std::string input_bin_path_;
    bool        emit_disparity_ = false;
    bool        emit_cuda_disparity_ = false;
    bool        input_rgb_   = true;   // RGB: see StereoParams::model_input_rgb
    bool        letterbox_   = true;
    bool        mean_std_en_ = false;
    float       mean_[3]     = {0.f, 0.f, 0.f};
    float       std_[3]      = {1.f, 1.f, 1.f};

    std::unique_ptr<TensorRTInference> trt_;

    // Engine tensor geometry, parsed in open().
    nsdnet::PackParams pack_{};
    int  in_c_      = 0;   // Channels of one input tensor (3, or 6 for concat)
    int  in_h_      = 0;   // Input tensor height
    int  in_w_      = 0;   // Input tensor width (2*per-image width for side-by-side)
    int  per_in_w_  = 0;   // Per-image input width fed to the network
    int  out_h_     = 0;   // Disparity map height
    int  out_w_     = 0;   // Disparity map width

    // One entry per engine input tensor: 1 for the combined layouts, 2 for split.
    std::vector<std::vector<float>> input_hosts_;
    std::vector<float> disp_out_;     // Reusable inference output buffer
    // Per-stage timing, reported every kTimingReportFrames frames when enabled.
    // Accumulated in calc() only, which is single-threaded per backend.
    struct StageTiming {
        double convert = 0.0, pack = 0.0, infer = 0.0, depth = 0.0, total = 0.0;
        double convert_max = 0.0, pack_max = 0.0, infer_max = 0.0,
               depth_max = 0.0, total_max = 0.0;
        int frames = 0;
    };
    static constexpr int kTimingReportFrames = 60;
    bool               stage_timing_ = false;
    StageTiming        timing_{};

#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
    // A frame owns its output slot until all display/save consumers release it.
    // Reuse unreferenced slots; never overwrite a frame still being rendered.
    struct CudaOutputSlot {
        cv::cuda::GpuMat color, depth, confidence, disparity;
        bool borrowed_color = false;
    };
    mutable std::mutex cuda_output_mutex_;
    std::vector<std::shared_ptr<CudaOutputSlot>> cuda_output_slots_;
    // Reused across frames so the GPU path allocates nothing steady-state.
    cv::cuda::GpuMat cuda_fit_[2];    // Letterbox-scaled input, only when a resize is needed
    cv::cuda::GpuMat cuda_depth_;     // Z16 at engine output size
    cv::cuda::GpuMat cuda_conf_;
    cv::cuda::GpuMat cuda_color_resized_; // Aligned output color when output size differs.
#endif

    bool               capture_disparity_ = false;  // Gates the lastDisparity() copy
    cv::Mat            last_disparity_;  // Content-cropped copy for lastDisparity()
    std::atomic<double> thermal_focal_scale_{1.0};
    std::atomic<double> thermal_dd_px_{0.0};
    uint64_t           seq_ = 0;
};

} // namespace cndcam
