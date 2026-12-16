// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "nsdnet_stereo_backend.hpp"
#include "nsdnet_input_bin.hpp"
#include "nsdnet_output_geometry.hpp"
#include "../frame_internal.hpp"

#include "trt/TensorRTInference.h"   // vendored (self-contained)
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
#include "nsdnet_cuda.hpp"
#include <cuda_runtime_api.h>
#include <opencv2/core/cuda.hpp>
#include <opencv2/core/cuda_stream_accessor.hpp>
#include <opencv2/cudawarping.hpp>
#include <opencv2/cudaimgproc.hpp>   // cv::cuda::cvtColor
#endif

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <vector>
#include <utility>

namespace cndcam {

namespace {

// Convert an ImageBuffer to a 3-channel BGR8 cv::Mat, matching SGBM's toBgr().
cv::Mat toBgr(const ImageBuffer& b) {
    if (b.empty()) return {};
    switch (b.format) {
        case PixelFormat::BGR8: {
            cv::Mat s(b.height, b.width, CV_8UC3, (void*)b.data, (size_t)b.stride);
            return s.clone();
        }
        case PixelFormat::RGB8: {
            cv::Mat s(b.height, b.width, CV_8UC3, (void*)b.data, (size_t)b.stride);
            cv::Mat o; cv::cvtColor(s, o, cv::COLOR_RGB2BGR); return o;
        }
        case PixelFormat::GRAY8: {
            cv::Mat s(b.height, b.width, CV_8UC1, (void*)b.data, (size_t)b.stride);
            cv::Mat o; cv::cvtColor(s, o, cv::COLOR_GRAY2BGR); return o;
        }
        default: return {};
    }
}

// Match the Python confidence box in the unpadded disparity coordinates.
int confidenceBoxRight(const cv::Mat& confidence, float threshold) {
    constexpr float bbox_threshold = 0.1f;
    const int limit = confidence.cols / 6;
    int right = 0;
    for (int y = 0; y < confidence.rows && right < limit; ++y) {
        const auto* row = confidence.ptr<float>(y);
        int x = 0;
        while (x < limit && !(std::isfinite(row[x]) && row[x] >= bbox_threshold))
            ++x;
        right = std::max(right, x);
    }
    if (threshold > 0) {
        const int initial = right;
        const int min_pixels = (confidence.rows * 15 + 99) / 100;
        while (right < limit) {
            int count = 0;
            for (int y = 0; y < confidence.rows; ++y) {
                const float value = confidence.ptr<float>(y)[right + 1];
                count += std::isfinite(value) && value < threshold;
            }
            if (count < min_pixels) break;
            ++right;
        }
        if (right > initial) right = std::min(right + 2, limit);
    }
    if (right == limit) return right;

    cv::Mat black;
    cv::compare(confidence.colRange(0, limit + 1), 0.5f / 255.0f, black, cv::CMP_GT);
    cv::bitwise_not(black, black);
    const cv::Rect roi = cv::boundingRect(black);
    if (roi.br().x - 1 <= right || (roi.x != 0 && roi.height != confidence.rows))
        return right;

    // Transpose so the horizontal gap is closed by OpenCV's vertical pass.
    const int bridge_width = (confidence.cols / 45) | 1;
    const cv::Mat bridge = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(1, bridge_width));
    cv::Mat transposed;
    cv::transpose(black(roi), transposed);
    cv::morphologyEx(transposed, transposed, cv::MORPH_CLOSE, bridge);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(transposed, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto& contour : contours) {
        const cv::Rect bounds = cv::boundingRect(contour);
        const int left = roi.x + bounds.y;
        if (left == 0 || bounds.width == confidence.rows)
            right = std::max(right, left + bounds.height - 1);
    }
    return right;
}

cv::Mat confidencePlane(const TensorRTInference& trt, int stride, int width, int height) {
    const float* data = trt.confidenceHostPtr();
    if (!data) return {};
    return cv::Mat(height, width, CV_32FC1, const_cast<float*>(data),
                   static_cast<std::size_t>(stride) * sizeof(float));
}

using Clock = std::chrono::steady_clock;

inline double msSince(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

inline void accumulate(double sample, double& sum, double& peak) {
    sum += sample;
    if (sample > peak) peak = sample;
}

} // namespace

// Defined here (not defaulted in the header) so the unique_ptr<TensorRTInference>
// destructor is instantiated in this TU, where TensorRTInference is complete.
NsdnetStereoBackend::NsdnetStereoBackend() = default;
NsdnetStereoBackend::~NsdnetStereoBackend() = default;

bool NsdnetStereoBackend::open(const StereoParams& p) {
    beginOperation();
    const bool ok = openImpl(p);
    last_status_ = ok ? Status::Ok() : takeFailure(StatusCode::BackendError, "open failed");
    return ok;
}

bool NsdnetStereoBackend::openImpl(const StereoParams& p) {
    if (!nsdnet::validOutputSize(p.output_width, p.output_height)) {
        CNDCAM_LOG_WARN("NsdnetStereoBackend", "output_width/output_height must both be zero or positive");
        return false;
    }
    output_width_ = p.output_width;
    output_height_ = p.output_height;
    if (p.width  > 0) width_  = p.width;
    if (p.height > 0) height_ = p.height;
    baseline_m_ = p.baseline_m > 0.0 ? p.baseline_m : 0.06;

    intr_ = p.left_intrinsics;
    if (intr_.fx == 0.0) {
        intr_.width  = width_;
        intr_.height = height_;
        intr_.fx = static_cast<double>(width_) * 0.8;
        intr_.fy = intr_.fx;
        intr_.cx = width_  / 2.0 - 0.5;
        intr_.cy = height_ / 2.0 - 0.5;
        CNDCAM_LOG_WARN("NsdnetStereoBackend", "Warning: fx is not set, so an estimated value will be used "
                     "(metric depth will be inaccurate). Provide calibrated fx/baseline values for accuracy.");
    } else {
        if (intr_.fy == 0.0) intr_.fy = intr_.fx;
        if (intr_.cx == 0.0) intr_.cx = width_  / 2.0 - 0.5;
        if (intr_.cy == 0.0) intr_.cy = height_ / 2.0 - 0.5;
    }
    intr_.depth_scale      = 0.001;                 // Z16, 1 unit = 1mm
    intr_.distortion_model = DistortionModel::None;  // Rectified input is assumed

    engine_path_ = p.model_path;
    input_bin_path_ = p.model_input_bin;
    emit_disparity_ = p.model_disparity_output;
    emit_cuda_disparity_ = p.model_cuda_disparity_output;
    confidence_threshold_ = p.model_confidence_threshold;
    if (!std::isfinite(confidence_threshold_) || confidence_threshold_ < 0 || confidence_threshold_ > 1) {
        CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Model confidence threshold must be in [0, 1]");
        return false;
    }
    if (engine_path_.empty()) {
        CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Error: model_path (TensorRT .engine) is empty.");
        return false;
    }
    stage_timing_ = p.stage_timing;
    timing_ = StageTiming{};
    input_rgb_   = p.model_input_rgb;
    letterbox_   = p.model_letterbox;
    mean_std_en_ = p.model_mean_std_en;

    // WLS exists to regularize a block matcher's noisy, holey disparity.
    // The network already outputs a dense smooth field, so it would only blur
    // it further. Say so instead of accepting the flag and ignoring it.
    if (p.disp_filter == "wls") {
        CNDCAM_LOG_WARN("NsdnetStereoBackend", "Warning: disp_filter " << p.disp_filter
                  << " is not applied to the AI backend; the network output is already"
                     " regularized. Filter Frame::disparity with cndcam_depthfilter instead.");
    }
    for (int i = 0; i < 3; ++i) {
        mean_[i] = static_cast<float>(p.model_mean[i]);
        std_[i]  = static_cast<float>(p.model_std[i]);
        if (std_[i] == 0.f) std_[i] = 1.f;
    }

    trt_ = std::make_unique<TensorRTInference>();
    if (trt_->init(engine_path_) != 0) {
        CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Error: failed to load TensorRT engine: " << engine_path_);
        trt_.reset();
        return false;
    }

    // Dump every IO tensor once. Whether an engine can accept a larger frame and
    // downscale internally is a property of its bindings, so make the engine say
    // so rather than relying on a description: a static shape here means the
    // engine takes exactly this size and nothing else. (A dynamic engine would
    // not even reach this point -- TensorRTInference::init() rejects shapes with
    // a non-positive dim.)
    for (const auto& tensor : trt_->tensorInfo()) {
        std::cout << "[NsdnetStereoBackend]   tensor " << tensor.mode << " '" << tensor.name
                  << "' dtype=" << tensor.data_type << " shape=[";
        for (std::size_t i = 0; i < tensor.shape.size(); ++i)
            std::cout << (i ? "," : "") << tensor.shape[i];
        std::cout << "] " << (tensor.shape.empty() ? "unknown" : "static")
                  << " format=" << tensor.format << std::endl;
    }

    // Collect the engine input tensors. One input is a combined layout
    // (side-by-side or channel-concat); two inputs is the split left/right layout
    // the nsdnetv1 sceneflow engines use.
    std::vector<const TensorRTInference::TensorInfo*> inputs;
    for (const auto& tensor : trt_->tensorInfo()) {
        if (tensor.mode == "input") inputs.push_back(&tensor);
    }
    if (inputs.empty() || inputs.size() > 2) {
        CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Error: engine must have 1 (combined) or 2 (split L/R) "
                     "input tensors, found " << inputs.size());
        trt_.reset();
        return false;
    }
    for (const auto* tensor : inputs) {
        if (tensor->shape.size() != 4 || tensor->shape[0] != 1 || tensor->shape[1] <= 0 ||
            tensor->shape[2] <= 0 || tensor->shape[3] <= 0) {
            CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Error: input '" << tensor->name
                      << "' is not a static NCHW tensor (dims=" << tensor->shape.size() << ")");
            trt_.reset();
            return false;
        }
    }

    in_c_ = static_cast<int>(inputs[0]->shape[1]);
    in_h_ = static_cast<int>(inputs[0]->shape[2]);
    in_w_ = static_cast<int>(inputs[0]->shape[3]);

    if (inputs.size() == 2) {
        // Split: both tensors must be identical [1,3,H,W]; engine input order
        // decides left vs right.
        if (inputs[0]->shape != inputs[1]->shape) {
            CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Error: split-input engine tensors must have the same "
                         "shape ('" << inputs[0]->name << "' vs '" << inputs[1]->name << "')");
            trt_.reset();
            return false;
        }
        if (in_c_ != 3) {
            CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Error: split-input tensors must be 3-channel. C="
                      << in_c_);
            trt_.reset();
            return false;
        }
        pack_.layout = nsdnet::InputLayout::Split3;
        per_in_w_ = in_w_;
    } else if (in_c_ == 6) {
        pack_.layout = nsdnet::InputLayout::ChannelConcat6;
        per_in_w_ = in_w_;                 // channel-concat: each image is full width
    } else if (in_c_ == 3) {
        pack_.layout = nsdnet::InputLayout::SideBySide3;
        per_in_w_ = in_w_ / 2;             // side-by-side: two images share the width
        if (per_in_w_ <= 0 || (per_in_w_ * 2) != in_w_) {
            CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Error: single 3-channel input width must be even "
                         "(side-by-side). w=" << in_w_);
            trt_.reset();
            return false;
        }
    } else {
        CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Error: single-input channels must be 3 (side-by-side) "
                     "or 6 (concat). C=" << in_c_);
        trt_.reset();
        return false;
    }

    pack_.tensor_h    = in_h_;
    pack_.tensor_w    = in_w_;
    pack_.per_image_w = per_in_w_;
    pack_.input_rgb   = input_rgb_;
    pack_.resize_mode = letterbox_ ? nsdnet::ResizeMode::Letterbox
                                   : nsdnet::ResizeMode::Stretch;
    pack_.mean_std_en = mean_std_en_;
    for (int i = 0; i < 3; ++i) {
        pack_.mean[i] = mean_[i];
        pack_.std[i]  = std_[i];
    }

    // Output disparity map size = last two dims of the output shape.
    const auto& os = trt_->outputShape();
    if (os.size() < 2 || os[os.size() - 1] <= 0 || os[os.size() - 2] <= 0) {
        CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Error: unexpected output shape. dims=" << os.size());
        trt_.reset();
        return false;
    }
    out_w_ = static_cast<int>(os[os.size() - 1]);
    out_h_ = static_cast<int>(os[os.size() - 2]);

    input_hosts_.assign(static_cast<std::size_t>(nsdnet::inputTensorCount(pack_.layout)),
                        std::vector<float>(nsdnet::tensorElementCount(pack_), 0.f));

    if (!input_bin_path_.empty()) {
        std::size_t expected_bytes = 0;
        for (const auto& input : input_hosts_)
            expected_bytes += input.size() * sizeof(float);
        std::string error;
        if (!nsdnet::loadInputBin(input_bin_path_, input_hosts_, error)) {
            CNDCAM_LOG_ERROR("NsdnetStereoBackend", "Error: input bin '" << input_bin_path_
                      << "': " << error);
            close();
            return false;
        }
        std::cout << "[NsdnetStereoBackend] forced model input: " << input_bin_path_
                  << " (" << expected_bytes << " FP32 bytes, engine input order)\n";
    }

    is_open_ = true;
    seq_     = 0;
    std::cout << "[NsdnetStereoBackend] opened " << width_ << "x" << height_
              << " fx=" << intr_.fx << " baseline=" << baseline_m_ << "m"
              << " engine=" << engine_path_
              << " inputs=" << input_hosts_.size()
              << " input=" << in_c_ << "x" << in_h_ << "x" << in_w_
              << " (" << nsdnet::toString(pack_.layout) << ')'
              << " perImageW=" << per_in_w_
              << " output=" << out_h_ << "x" << out_w_
              << " fit=" << nsdnet::toString(pack_.resize_mode)
              << " norm=" << (mean_std_en_ ? "mean/std" : "minmax")
              << " order=" << (input_rgb_ ? "rgb" : "bgr")
              << std::endl;
    return true;
}

void NsdnetStereoBackend::close() {
    is_open_ = false;
    trt_.reset();
    input_hosts_.clear();
    input_bin_path_.clear();
    disp_out_.clear();
    last_disparity_.release();
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
    {
        std::lock_guard<std::mutex> lock(cuda_output_mutex_);
        cuda_output_slots_.clear();
    }
#endif
}
bool NsdnetStereoBackend::isOpen() const   { return is_open_; }
Intrinsics NsdnetStereoBackend::intrinsics() const {
    const cv::Size input(width_, height_);
    Intrinsics base = nsdnet::outputIntrinsics(intr_, input,
        nsdnet::outputSize(input, output_width_, output_height_));
    const double fs = thermal_focal_scale_.load(std::memory_order_relaxed);
    base.fx *= fs;
    base.fy *= fs;
    return base;
}

void NsdnetStereoBackend::setThermalCompensation(double focal_scale, double disparity_shift_px) {
    const double fs = (std::isfinite(focal_scale) && focal_scale > 0.0)
                          ? std::clamp(focal_scale, 0.5, 2.0)
                          : 1.0;
    const double dd = std::isfinite(disparity_shift_px) ? disparity_shift_px : 0.0;
    thermal_focal_scale_.store(fs, std::memory_order_relaxed);
    thermal_dd_px_.store(dd, std::memory_order_relaxed);
}

bool NsdnetStereoBackend::fillInputTensors(const cv::Mat& left_bgr, const cv::Mat& right_bgr) {
    return nsdnet::packStereoInput(left_bgr, right_bgr, pack_, input_hosts_);
}

std::vector<MemoryItem> NsdnetStereoBackend::memoryUsage() const {
    std::vector<MemoryItem> out;
    size_t host = 0;
    int host_count = 0;
    for (const auto& v : input_hosts_) {
        if (v.empty()) continue;
        host += v.capacity() * sizeof(float);
        ++host_count;
    }
    if (host_count > 0) out.push_back({"nsdnet host input tensor", host, host_count, true});
    if (!disp_out_.empty())
        out.push_back({"nsdnet host disparity", disp_out_.capacity() * sizeof(float), 1, true});
    if (trt_ && trt_->confidenceHostPtr())
        out.push_back({"nsdnet mapped confidence", static_cast<size_t>(out_w_) * out_h_ * sizeof(float),
                       1, true});
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
    // Owned allocations only, each once, including leased output slots.
    std::vector<const void*> seen;
    const auto add = [&](const char* name,
                         std::initializer_list<const cv::cuda::GpuMat*> mats) {
        size_t total = 0;
        int count = 0;
        for (const cv::cuda::GpuMat* m : mats) {
            if (m->empty() || m->refcount == nullptr) continue;
            if (std::find(seen.begin(), seen.end(), m->datastart) != seen.end()) continue;
            seen.push_back(m->datastart);
            total += m->step * static_cast<size_t>(m->rows);
            ++count;
        }
        if (count > 0) out.push_back({name, total, count, false});
    };
    add("nsdnet input resize", {&cuda_fit_[0], &cuda_fit_[1]});
    add("nsdnet depth + confidence", {&cuda_depth_, &cuda_conf_});
    {
        std::lock_guard<std::mutex> lock(cuda_output_mutex_);
        for (const auto& slot : cuda_output_slots_)
            add("nsdnet output slot", {&slot->color, &slot->depth,
                                       &slot->confidence, &slot->disparity});
    }
    add("nsdnet colour resize", {&cuda_color_resized_});
#endif
    return out;
}

bool NsdnetStereoBackend::supportsCudaInput() const {
#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
    return is_open_ && trt_ != nullptr;
#else
    return false;
#endif
}

#if defined(CNDCAM_CALCDEPTH_USE_CUDA)
namespace {

// Wrap a CudaImageBuffer as a GpuMat without owning or copying it.
cv::cuda::GpuMat wrapGpu(const CudaImageBuffer& b, int type) {
    return cv::cuda::GpuMat(b.height, b.width, type,
                            const_cast<void*>(b.data),
                            static_cast<std::size_t>(b.stride));
}

// Does this pixel format put red in channel 0?
bool formatIsRgb(PixelFormat f) { return f == PixelFormat::RGB8; }

} // namespace

bool NsdnetStereoBackend::calcCuda(const CudaImageBuffer& left,
                                   const CudaImageBuffer& right, Frame& out) {
    return calcCudaWithLease(left, right, {}, out);
}

bool NsdnetStereoBackend::calcCudaWithLease(const CudaImageBuffer& left,
                                   const CudaImageBuffer& right,
                                   const std::shared_ptr<void>& lease, Frame& out) {
    beginOperation();
    const bool ok = calcCudaImpl(left, right, lease, out);
    last_status_ = ok ? Status::Ok()
                      : takeFailure(StatusCode::InternalError, "CUDA depth computation failed");
    return ok;
}

bool NsdnetStereoBackend::calcCudaImpl(const CudaImageBuffer& left,
                                   const CudaImageBuffer& right,
                                   const std::shared_ptr<void>& lease, Frame& out) {
    if (!is_open_ || !trt_) {
        CNDCAM_MAKE_ERROR(StatusCode::InvalidParam, "NsdnetStereoBackend", "backend is not open");
        return false;
    }
    if (left.empty() || right.empty()) {
        CNDCAM_MAKE_ERROR(StatusCode::InvalidParam, "NsdnetStereoBackend", "empty CUDA input image");
        return false;
    }
    if (left.width != right.width || left.height != right.height) {
        CNDCAM_MAKE_ERROR(StatusCode::InvalidParam, "NsdnetStereoBackend",
                          "left/right CUDA images differ in size: " << left.width << "x" << left.height
                              << " vs " << right.width << "x" << right.height);
        return false;
    }
    if ((left.format != PixelFormat::BGR8 && left.format != PixelFormat::RGB8) ||
        left.format != right.format) {
        CNDCAM_MAKE_ERROR(StatusCode::InvalidParam, "NsdnetStereoBackend",
                          "calcCuda needs a BGR8/RGB8 pair of one format");
        return false;
    }
    if (static_cast<int>(input_hosts_.size()) != nsdnet::inputTensorCount(pack_.layout)) {
        CNDCAM_MAKE_ERROR(StatusCode::InternalError, "NsdnetStereoBackend",
                          "engine input tensor count does not match its layout");
        return false;
    }

    const auto t_begin = Clock::now();
    const nsdnet::ContentRect content = nsdnet::contentRect(pack_, left.width, left.height);
    if (content.width <= 0 || content.height <= 0) {
        CNDCAM_MAKE_ERROR(StatusCode::InternalError, "NsdnetStereoBackend",
                          "no content area for a " << left.width << "x" << left.height << " input");
        return false;
    }

    cv::cuda::GpuMat src[2] = {wrapGpu(left, CV_8UC3), wrapGpu(right, CV_8UC3)};
    // The rectified left eye at ITS OWN size, kept because src[0] is about to be
    // replaced by the letterbox-fitted copy. Everything finishCuda() does is
    // relative to the rectified image and not to what the engine was fed: the fx
    // scale, the resolution depth is restored to, the colour that goes out, and
    // the intrinsics that describe it. calc() uses `cl` for all four.
    const cv::cuda::GpuMat rect_left = src[0];
    const double convert_ms = msSince(t_begin);

    // Letterbox and pack the pair, unless a saved engine tensor was supplied.
    // The saved tensor is copied verbatim into TensorRT's FP32 input buffers.
    const auto t_pack = Clock::now();
    if (!input_bin_path_.empty()) {
        for (std::size_t i = 0; i < input_hosts_.size(); ++i) {
            void* dst = trt_->inputDevicePtr(i);
            const std::size_t bytes = input_hosts_[i].size() * sizeof(float);
            if (!dst || cudaMemcpyAsync(dst, input_hosts_[i].data(), bytes,
                                        cudaMemcpyHostToDevice,
                                        static_cast<cudaStream_t>(trt_->cudaStream())) != cudaSuccess) {
                CNDCAM_LOG_WARN("NsdnetStereoBackend", "forced input upload failed");
                return false;
            }
        }
    } else {
        // Order resize and packing on the inference stream. The legacy default
        // stream can otherwise serialize unrelated capture/render work.
        auto input_stream = cv::cuda::StreamAccessor::wrapStream(
            static_cast<cudaStream_t>(trt_->cudaStream()));
        for (int i = 0; i < 2; ++i) {
            if (src[i].cols != content.width || src[i].rows != content.height) {
                cv::cuda::resize(src[i], cuda_fit_[i],
                                 cv::Size(content.width, content.height), 0, 0,
                                 cv::INTER_LINEAR, input_stream);
                src[i] = cuda_fit_[i];
            }
        }

        const bool swap_rb = (input_rgb_ != formatIsRgb(left.format));
        for (int img = 0; img < 2; ++img) {
            int buffer_index = 0, channel_base = 0, x_offset = 0;
            switch (pack_.layout) {
            case nsdnet::InputLayout::ChannelConcat6: channel_base = img * 3; break;
            case nsdnet::InputLayout::SideBySide3:    x_offset = img * per_in_w_; break;
            case nsdnet::InputLayout::Split3:         buffer_index = img; break;
            }
            auto* dst = static_cast<float*>(
                trt_->inputDevicePtr(static_cast<std::size_t>(buffer_index)));
            if (!dst) {
                CNDCAM_LOG_WARN("NsdnetStereoBackend", "engine input device buffer is unavailable");
                return false;
            }
            if (!detail::launchNsdnetPackKernel(
                    src[img].data, src[img].step, content.width, content.height,
                    dst, in_h_, in_w_, channel_base, x_offset, per_in_w_,
                    swap_rb, mean_std_en_, mean_, std_, trt_->cudaStream())) {
                CNDCAM_LOG_WARN("NsdnetStereoBackend", "input pack kernel failed");
                return false;
            }
        }
    }
    const double pack_ms = msSince(t_pack);

    const auto t_infer = Clock::now();
    if (const int infer_ret = trt_->inferDeviceResident(); infer_ret != 0) {
        CNDCAM_MAKE_ERROR(StatusCode::BackendError, "NsdnetStereoBackend",
                          "TensorRT inference failed (" << infer_ret << ")");
        return false;
    }
    const double infer_ms = msSince(t_infer);

    const auto t_depth = Clock::now();
    if (!finishCuda(rect_left, left.format, content, out, lease)) return false;
    out.setCaptureMeta(
        static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()),
        seq_++);

    if (stage_timing_) reportStageTiming(convert_ms, pack_ms, infer_ms,
                                         msSince(t_depth), msSince(t_begin));
    return true;
}

bool NsdnetStereoBackend::finishCuda(const cv::cuda::GpuMat& left_rect,
                                     PixelFormat color_format,
                                     const nsdnet::ContentRect& content,
                                     Frame& out, const std::shared_ptr<void>& lease) {
    auto* disparity = static_cast<float*>(trt_->outputDevicePtr());
    if (!disparity) return false;

    // Same fx scaling as the CPU path: disparity is in per-image model input
    // pixels, so fx follows the ratio of content width to rectified width.
    //
    // left_rect has to be the pair as rectified, not as fed to the engine. It
    // was the latter, so when the two differed this ratio collapsed to 1 and
    // every Z came out scaled by rectified/content -- exactly 2x at 1920x1080
    // into a 960x540 engine. It hid because the two are equal whenever the
    // letterbox resize does not run, which is the case the CPU/CUDA parity
    // check was written against.
    const double fscale = thermal_focal_scale_.load(std::memory_order_relaxed);
    const double dd_full = thermal_dd_px_.load(std::memory_order_relaxed);
    const double fx_scale = static_cast<double>(content.width) /
                            static_cast<double>(left_rect.cols);
    // Kept as double: narrowing it flips the truncation on every pixel whose Z
    // lands near an integer, because fx*baseline*1000 is not exactly
    // representable. See nsdnet_cuda.hpp.
    const double fxb_mm = (intr_.fx * fscale * fx_scale) * baseline_m_ * 1000.0;
    const double dd_model_px = dd_full * fx_scale;

    const int valid_w = std::max(1, std::min(out_w_, static_cast<int>(std::lround(
        static_cast<double>(content.width) * out_w_ / static_cast<double>(pack_.per_image_w)))));
    const int valid_h = std::max(1, std::min(out_h_, static_cast<int>(std::lround(
        static_cast<double>(content.height) * out_h_ / static_cast<double>(pack_.tensor_h)))));

    const cv::Mat mask = confidencePlane(*trt_, out_w_, valid_w, valid_h);
    if (!mask.empty() && !detail::launchNsdnetConfidenceMask(
            disparity, trt_->confidenceDevicePtr(), out_w_, valid_w, valid_h,
            confidenceBoxRight(mask, confidence_threshold_), confidence_threshold_, trt_->cudaStream())) {
        CNDCAM_LOG_WARN("NsdnetStereoBackend", "confidence mask kernel failed");
        return false;
    }

    const cv::Size full = nsdnet::outputSize(left_rect.size(), output_width_, output_height_);
    const bool native_output = full == cv::Size(valid_w, valid_h);
    auto stream = cv::cuda::StreamAccessor::wrapStream(
        static_cast<cudaStream_t>(trt_->cudaStream()));
    std::lock_guard<std::mutex> output_lock(cuda_output_mutex_);
    std::shared_ptr<CudaOutputSlot> output;
    for (const auto& slot : cuda_output_slots_) {
        if (slot.use_count() == 1) { output = slot; break; }
    }
    if (!output) {
        output = std::make_shared<CudaOutputSlot>();
        cuda_output_slots_.push_back(output);
    }
    cv::cuda::GpuMat& raw_depth = native_output ? output->depth : cuda_depth_;
    cv::cuda::GpuMat& raw_conf = native_output ? output->confidence : cuda_conf_;
    raw_depth.create(valid_h, valid_w, CV_16UC1);
    raw_conf.create(valid_h, valid_w, CV_8UC1);
    if (!detail::launchNsdnetDepthKernel(disparity, out_w_, out_h_,
                                         raw_depth.ptr<uint16_t>(), raw_depth.step,
                                         raw_conf.ptr<uint8_t>(), raw_conf.step,
                                         valid_w, valid_h, fxb_mm,
                                         trt_->cudaStream(), dd_model_px)) {
        CNDCAM_LOG_WARN("NsdnetStereoBackend", "depth kernel failed");
        return false;
    }

    // A native-size result is written directly by the depth kernels. Resized
    // results need the sampling pass but no subsequent snapshot copy.
    if (!native_output) {
        cv::cuda::resize(cuda_depth_, output->depth, full, 0, 0, cv::INTER_NEAREST, stream);
        cv::cuda::resize(cuda_conf_, output->confidence, full, 0, 0, cv::INTER_NEAREST, stream);
    }

    // Only a producer lease permits borrowing input storage. Generic callers
    // retain the safe snapshot fallback. Release old non-owning views before
    // an allocation/copy so OpenCV cannot reuse borrowed memory as a target.
    const bool borrow_color = lease && color_format == PixelFormat::BGR8 &&
                              left_rect.size() == full;
    if (output->borrowed_color) output->color.release();
    output->borrowed_color = borrow_color;
    if (borrow_color) {
        output->color = left_rect;
    } else if (left_rect.size() != full) {
        if (color_format == PixelFormat::BGR8) {
            cv::cuda::resize(left_rect, output->color, full, 0, 0, cv::INTER_LINEAR, stream);
        } else {
            cv::cuda::resize(left_rect, cuda_color_resized_, full, 0, 0, cv::INTER_LINEAR, stream);
            cv::cuda::cvtColor(cuda_color_resized_, output->color, cv::COLOR_RGB2BGR, 0, stream);
        }
    } else if (color_format == PixelFormat::RGB8) {
        cv::cuda::cvtColor(left_rect, output->color, cv::COLOR_RGB2BGR, 0, stream);
    } else {
        left_rect.copyTo(output->color, stream);
    }

    Intrinsics output_intr = nsdnet::outputIntrinsics(intr_, left_rect.size(), full);
    output_intr.fx *= fscale;
    output_intr.fy *= fscale;

    // Snapshot the valid region into the frame's output slot so the next
    // inference can reuse the TensorRT buffer while the frame is still held.
    if (emit_cuda_disparity_) {
        cv::cuda::GpuMat native(out_h_, out_w_, CV_32FC1, disparity);
        native(cv::Rect(0, 0, valid_w, valid_h)).copyTo(output->disparity, stream);
    }
    cv::Mat raw_disparity;
    if (emit_disparity_ && !emit_cuda_disparity_) {
        raw_disparity.create(valid_h, valid_w, CV_32FC1);
        if (cudaMemcpy2DAsync(raw_disparity.data, raw_disparity.step,
                              disparity, static_cast<std::size_t>(out_w_) * sizeof(float),
                              static_cast<std::size_t>(valid_w) * sizeof(float), valid_h,
                              cudaMemcpyDeviceToHost,
                              static_cast<cudaStream_t>(trt_->cudaStream())) != cudaSuccess ||
            cudaStreamSynchronize(static_cast<cudaStream_t>(trt_->cudaStream())) != cudaSuccess) {
            CNDCAM_LOG_WARN("NsdnetStereoBackend", "raw disparity readback failed");
            return false;
        }
    }
    // The non-blocking inference stream does not implicitly order default-
    // stream consumers. Publish only after depth, resizes and snapshots finish.
    if (cudaStreamSynchronize(static_cast<cudaStream_t>(trt_->cudaStream())) != cudaSuccess) {
        CNDCAM_LOG_WARN("NsdnetStereoBackend", "output completion failed");
        return false;
    }
    detail::wrapCudaFrame(out, output->color, output->depth, output->confidence,
                          std::move(raw_disparity), output, borrow_color ? lease : std::shared_ptr<void>{});
    out.intrinsics = output_intr;
    out.disparity_baseline_m = baseline_m_;
    if (emit_cuda_disparity_)
        out.cuda_disparity = {output->disparity.data, valid_w, valid_h,
                              static_cast<int>(output->disparity.step), PixelFormat::DISPARITY_F32};
    return true;
}
#else
bool NsdnetStereoBackend::calcCuda(const CudaImageBuffer& left,
                                   const CudaImageBuffer& right, Frame& out) {
    (void)left; (void)right; (void)out;
    last_status_ = Status::Error(StatusCode::NotSupported, "this build has no CUDA input path");
    return false;
}
bool NsdnetStereoBackend::calcCudaWithLease(const CudaImageBuffer& left,
                                   const CudaImageBuffer& right,
                                   const std::shared_ptr<void>& lease, Frame& out) {
    (void)lease;
    return calcCuda(left, right, out);
}

#endif

bool NsdnetStereoBackend::calc(const ImageBuffer& left, const ImageBuffer& right, Frame& out) {
    beginOperation();
    const bool ok = calcImpl(left, right, out);
    last_status_ = ok ? Status::Ok()
        : takeFailure(is_open_ ? StatusCode::InternalError : StatusCode::InvalidParam,
                      is_open_ ? "depth computation failed" : "backend is not open");
    return ok;
}

bool NsdnetStereoBackend::calcImpl(const ImageBuffer& left, const ImageBuffer& right, Frame& out) {
    if (!is_open_ || !trt_) return false;
    const auto t_begin = Clock::now();
    cv::Mat cl = toBgr(left), cr = toBgr(right);
    if (cl.empty() || cr.empty() || cl.size() != cr.size()) return false;
    const double convert_ms = msSince(t_begin);

    const auto t_pack = Clock::now();
    if (input_bin_path_.empty() && !fillInputTensors(cl, cr)) {
        CNDCAM_LOG_WARN("NsdnetStereoBackend", "failed to pack the input tensor");
        return false;
    }
    const double pack_ms = msSince(t_pack);

    const auto t_infer = Clock::now();
    int infer_ret = 0;
    if (input_hosts_.size() == 1) {
        infer_ret = trt_->infer(input_hosts_[0].data(),
                                input_hosts_[0].size() * sizeof(float), disp_out_);
    } else {
        // Split layout: bind left and right in engine input order.
        std::vector<std::pair<const void*, std::size_t>> inputs;
        inputs.reserve(input_hosts_.size());
        for (const auto& buffer : input_hosts_)
            inputs.emplace_back(buffer.data(), buffer.size() * sizeof(float));
        infer_ret = trt_->inferHostBuffers(inputs, disp_out_);
    }
    if (infer_ret != 0) {
        CNDCAM_LOG_WARN("NsdnetStereoBackend", "inference failed");
        return false;
    }
    if (static_cast<int>(disp_out_.size()) < out_h_ * out_w_) {
        CNDCAM_LOG_WARN("NsdnetStereoBackend", "output smaller than expected disparity map");
        return false;
    }
    // The TensorRT wrapper synchronizes on its stream before returning, so this
    // covers the upload, the engine and the readback rather than just the launch.
    const double infer_ms = msSince(t_infer);
    const auto t_depth = Clock::now();

    // Interpret the output as a disparity map (pixels at the model input scale).
    cv::Mat disp(out_h_, out_w_, CV_32F, disp_out_.data());

    // Under letterboxing only part of the input slot carries pixels, so the
    // rectified width maps onto content.width -- not the full slot width.
    const nsdnet::ContentRect content = nsdnet::contentRect(pack_, cl.cols, cl.rows);

    // Disparity is measured in per-image model input pixels, so fx must be scaled
    // by the ratio of the content width to the full rectified width, matching SGBM.
    const double fscale = thermal_focal_scale_.load(std::memory_order_relaxed);
    const double dd_full = thermal_dd_px_.load(std::memory_order_relaxed);
    const double fx_scale = static_cast<double>(content.width) / static_cast<double>(cl.cols);
    const double fxb_mm   = (intr_.fx * fscale * fx_scale) * baseline_m_ * 1000.0;  // (fx·s)·baseline [mm]
    const double dd_model_px = dd_full * fx_scale;

    // The padded rows/columns carry no image, so drop them from the disparity map
    // before it is scaled back up. Output and input tensor sizes usually match;
    // scale the rect when they do not.
    const int valid_w = std::max(1, std::min(out_w_, static_cast<int>(std::lround(
        static_cast<double>(content.width) * out_w_ / static_cast<double>(pack_.per_image_w)))));
    const int valid_h = std::max(1, std::min(out_h_, static_cast<int>(std::lround(
        static_cast<double>(content.height) * out_h_ / static_cast<double>(pack_.tensor_h)))));

    const cv::Mat mask = confidencePlane(*trt_, out_w_, valid_w, valid_h);
    if (!mask.empty()) {
        const int right = confidenceBoxRight(mask, confidence_threshold_);
        for (int y = 0; y < valid_h; ++y) {
            auto* disparity = disp.ptr<float>(y);
            const auto* conf = mask.ptr<float>(y);
            std::fill_n(disparity, right + 1, 0.0f);
            if (confidence_threshold_ > 0) {
                for (int x = right + 1; x < valid_w; ++x)
                    if (std::isfinite(conf[x]) && conf[x] < confidence_threshold_)
                        disparity[x] = 0.0f;
            }
        }
    }

    auto disparityToDepth = [&](const cv::Mat& disparity) {
        cv::Mat depth_s(disparity.rows, disparity.cols, CV_16UC1, cv::Scalar(0));
        for (int y = 0; y < disparity.rows; ++y) {
            const float* dptr = disparity.ptr<float>(y);
            uint16_t*    zptr = depth_s.ptr<uint16_t>(y);
            for (int x = 0; x < disparity.cols; ++x) {
                const double raw_d = dptr[x];
                if (raw_d > 0.0) {
                    const double d = raw_d - dd_model_px;
                    if (d > 0.0) {
                        const double z = fxb_mm / d;
                        if (z > 0.0 && z < 65535.0) zptr[x] = static_cast<uint16_t>(z);
                    }
                }
            }
        }
        return depth_s;
    };

    // Frame.depth is the network output as metric depth; the library applies
    // no post-processing filter (callers use cndcam_depthfilter).
    cv::Mat depth_s = disparityToDepth(disp);

    // Confidence: valid disparity is maximum confidence, invalid is zero.
    cv::Mat conf_s(depth_s.size(), CV_8U, cv::Scalar(0));
    conf_s.setTo(255, depth_s > 0);

    // Match the CUDA path's requested output geometry without scaling mm values.
    const cv::Size output_size = nsdnet::outputSize(cl.size(), output_width_, output_height_);
    const cv::Rect valid(0, 0, valid_w, valid_h);
    // Keep the disparity as the network emitted it, before the metric-depth
    // conversion quantizes and clamps it, for lastDisparity(). disp_out_ is
    // reused by the next inference, so this has to be a copy -- which is why it
    // is opt-in and stays off for a live pipeline.
    if (capture_disparity_) last_disparity_ = disp(valid).clone();
    cv::Mat depth = nsdnet::resizeMetricPlane(depth_s, valid, output_size);
    cv::Mat conf = nsdnet::resizeMetricPlane(conf_s, valid, output_size);

    Intrinsics output_intr = nsdnet::outputIntrinsics(intr_, cl.size(), output_size);
    output_intr.fx *= fscale;
    output_intr.fy *= fscale;
    if (cl.size() != output_size) {
        cv::Mat color;
        cv::resize(cl, color, output_size, 0, 0, cv::INTER_LINEAR);
        cl = std::move(color);
    }

    detail::wrapFrame(out, std::move(cl), PixelFormat::BGR8,
                           std::move(depth), PixelFormat::Z16,
                           std::move(conf), PixelFormat::GRAY8,
                           emit_disparity_ ? disp(valid).clone() : cv::Mat());
    out.intrinsics = output_intr;
    out.disparity_baseline_m = baseline_m_;
    out.setCaptureMeta(
        static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()),
        seq_++);

    if (stage_timing_) reportStageTiming(convert_ms, pack_ms, infer_ms,
                                         msSince(t_depth), msSince(t_begin));
    return true;
}

void NsdnetStereoBackend::reportStageTiming(double convert_ms, double pack_ms,
                                            double infer_ms, double depth_ms,
                                            double total_ms) {
    accumulate(convert_ms, timing_.convert, timing_.convert_max);
    accumulate(pack_ms,    timing_.pack,    timing_.pack_max);
    accumulate(infer_ms,   timing_.infer,   timing_.infer_max);
    accumulate(depth_ms,   timing_.depth,   timing_.depth_max);
    accumulate(total_ms,   timing_.total,   timing_.total_max);
    if (++timing_.frames < kTimingReportFrames) return;
    printStageTiming();
}

void NsdnetStereoBackend::flushStageTiming() {
    if (timing_.frames > 0) printStageTiming();
}

void NsdnetStereoBackend::printStageTiming() {
    const double n = static_cast<double>(timing_.frames);
    const double mean_total = timing_.total / n;
    std::cout << "[NsdnetStereoBackend] timing over " << timing_.frames
              << " frames, mean/max ms:"
              << "  convert " << (timing_.convert / n) << '/' << timing_.convert_max
              << "  pack "    << (timing_.pack / n)    << '/' << timing_.pack_max
              << "  infer "   << (timing_.infer / n)   << '/' << timing_.infer_max
              << "  depth "   << (timing_.depth / n)   << '/' << timing_.depth_max
              << "  total "   << mean_total            << '/' << timing_.total_max
              << "  (" << (mean_total > 0.0 ? 1000.0 / mean_total : 0.0) << " fps)"
              << std::endl;
    timing_ = StageTiming{};
}

} // namespace cndcam
