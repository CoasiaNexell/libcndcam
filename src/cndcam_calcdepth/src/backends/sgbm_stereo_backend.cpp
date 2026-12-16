// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "sgbm_stereo_backend.hpp"
#include "sgbm_cuda.hpp"
#include "sgbm_cuda_limits.hpp"
#include "../frame_internal.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>

namespace cndcam {

namespace {

// Convert ImageBuffer to a grayscale cv::Mat for SGBM input. Only supported formats are accepted.
cv::Mat toGray(const ImageBuffer& b) {
    if (b.empty()) return {};
    switch (b.format) {
        case PixelFormat::BGR8: {
            cv::Mat s(b.height, b.width, CV_8UC3, (void*)b.data, (size_t)b.stride);
            cv::Mat g; cv::cvtColor(s, g, cv::COLOR_BGR2GRAY); return g;
        }
        case PixelFormat::RGB8: {
            cv::Mat s(b.height, b.width, CV_8UC3, (void*)b.data, (size_t)b.stride);
            cv::Mat g; cv::cvtColor(s, g, cv::COLOR_RGB2GRAY); return g;
        }
        case PixelFormat::GRAY8: {
            cv::Mat s(b.height, b.width, CV_8UC1, (void*)b.data, (size_t)b.stride);
            return s.clone();
        }
        default: return {};
    }
}

// Convert ImageBuffer to a BGR8 cv::Mat for color output.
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

int sgbmModeFromName(const std::string& mode) {
    if (mode == "default" || mode == "sgbm") return cv::StereoSGBM::MODE_SGBM;
    if (mode == "hh") return cv::StereoSGBM::MODE_HH;
    if (mode == "hh4") return cv::StereoSGBM::MODE_HH4;
    return cv::StereoSGBM::MODE_SGBM_3WAY;
}

const char* sgbmModeName(int mode) {
    switch (mode) {
        case cv::StereoSGBM::MODE_SGBM: return "sgbm";
        case cv::StereoSGBM::MODE_HH: return "hh";
        case cv::StereoSGBM::MODE_SGBM_3WAY: return "3way";
        case cv::StereoSGBM::MODE_HH4: return "hh4";
        default: return "3way";
    }
}

// The CUDA matcher takes 64, 128 or 256 disparities only: the next one up.
int cudaDisparities(int nd) {
    if (nd <= 64) return 64;
    if (nd <= 128) return 128;
    return 256;
}

} // namespace

SgbmStereoBackend::SgbmStereoBackend() = default;
SgbmStereoBackend::~SgbmStereoBackend() = default;

int SgbmStereoBackend::cropColumns(double sx, int full_width) const {
    if (!crop_) return 0;
    int cropx = static_cast<int>(std::ceil((min_disp_ + nd_) / std::max(sx, 1e-6)));
    return std::min(std::max(cropx, 0), full_width - 1);
}

bool SgbmStereoBackend::open(const StereoParams& p) {
    beginOperation();
    const bool ok = openImpl(p);
    last_status_ = ok ? Status::Ok() : takeFailure(StatusCode::BackendError, "open failed");
    return ok;
}

bool SgbmStereoBackend::openImpl(const StereoParams& p) {
    if (p.width  > 0) width_  = p.width;
    if (p.height > 0) height_ = p.height;
    baseline_m_ = p.baseline_m > 0.0 ? p.baseline_m : 0.06;
    downscale_  = (p.downscale > 0.0 && p.downscale <= 1.0) ? p.downscale : 1.0;

    intr_ = p.left_intrinsics;
    if (intr_.fx == 0.0) {
        // Missing fx: fall back to an estimate, which makes metric depth inaccurate. Pass calibrated fx for accuracy.
        intr_.width  = width_;
        intr_.height = height_;
        intr_.fx = static_cast<double>(width_) * 0.8;
        intr_.fy = intr_.fx;
        intr_.cx = width_  / 2.0 - 0.5;
        intr_.cy = height_ / 2.0 - 0.5;
        CNDCAM_LOG_WARN("SgbmStereoBackend", "Warning: fx is not set, so an estimated value will be used "
                     "(metric depth will be inaccurate). Provide calibrated fx/baseline values for accuracy.");
    } else if (intr_.fy == 0.0 || intr_.cx == 0.0 || intr_.cy == 0.0) {
        // With fx only, depth (Z=fx*B/d) works, but point-cloud back-projection needs fx, fy, cx, and cy.
        // Fill missing values heuristically (fy≈fx, cx/cy≈center; calc() rescales to the actual resolution)
        // so the cloud remains usable. For accurate clouds, provide fy/cx/cy from the rectified P1 matrix.
        if (intr_.fy == 0.0) intr_.fy = intr_.fx;
        if (intr_.cx == 0.0) intr_.cx = width_  / 2.0 - 0.5;
        if (intr_.cy == 0.0) intr_.cy = height_ / 2.0 - 0.5;
        CNDCAM_LOG_WARN("SgbmStereoBackend", "Warning: some of fy/cx/cy are not set, so estimated values will be used "
                     "(point clouds may be inaccurate). Provide fy/cx/cy from the rectified P1 matrix.");
    }
    intr_.depth_scale      = 0.001;                     // Z16, 1 unit = 1mm
    intr_.distortion_model = DistortionModel::None;      // Rectified input is assumed, so distortion is removed

    // SGBM parameters with the standard P1/P2 settings for a single grayscale channel.
    int nd = p.num_disparities > 0 ? (p.num_disparities / 16) * 16 : 128;
    if (nd <= 0) nd = 128;
    nd_ = nd; min_disp_ = p.min_disparity; crop_ = p.crop;   // Used to crop the left invalid disparity band
    int bs = p.block_size >= 3 ? (p.block_size | 1) : 5;  // Force an odd block size
    const int sgbm_mode = sgbmModeFromName(p.sgbm_mode);
    const int ch = 1;
    sgbm_ = cv::StereoSGBM::create(
        p.min_disparity, nd, bs,
        8  * ch * bs * bs,          // P1 (weak smoothness)
        32 * ch * bs * bs,          // P2 (strong smoothness)
        p.disp12_max_diff,          // disp12MaxDiff (left-right consistency check)
        p.pre_filter_cap,           // preFilterCap
        p.uniqueness_ratio,         // uniquenessRatio
        p.speckle_window_size,      // speckleWindowSize
        p.speckle_range,            // speckleRange
        sgbm_mode);

    // Select post-processing at the disparity stage.
    std::string df = p.disp_filter;
    conf_threshold_ = (p.conf_threshold > 0.0 && p.conf_threshold <= 1.0) ? p.conf_threshold : 0.0;
    // Always pre-create the WLS helpers so runtime switching to disp_filter:=wls is possible.
    // Actual use is gated by disp_filter_, so there is no compute/filter cost when disabled.
    wls_           = cv::ximgproc::createDisparityWLSFilter(sgbm_);
    right_matcher_ = cv::ximgproc::createRightMatcher(sgbm_);
    wls_->setLambda(p.wls_lambda);
    wls_->setSigmaColor(p.wls_sigma);
    disp_filter_ = (df == "wls") ? DispFilter::WLS : DispFilter::None;

    // Where to compute is the build's choice: a build with the CUDA path
    // (CNDCAM_SGBM_CUDA) always matches on the GPU; the CPU is the fallback
    // only when no CUDA device answers at run time.
    use_cuda_ = false;
    cuda_.reset();
#if defined(CNDCAM_SGBM_CUDA)
    {
        detail::SgbmCudaConfig c;
        c.min_disparity = p.min_disparity;
        c.num_disparities = cudaDisparities(nd);
        c.p1 = p.sgbm_cuda_p1;
        c.p2 = p.sgbm_cuda_p2;
        c.uniqueness_ratio = p.uniqueness_ratio;
        c.disp12_max_diff = p.disp12_max_diff;
        c.eight_paths = sgbm_mode == cv::StereoSGBM::MODE_HH || sgbm_mode == cv::StereoSGBM::MODE_SGBM;
        c.downscale = downscale_;
        auto cuda = std::make_unique<detail::SgbmCuda>();
        std::string why;
        if (cuda->open(c, why)) {
            cuda_ = std::move(cuda);
            use_cuda_ = true;
            nd_ = c.num_disparities;   // the crop follows what the matcher searches
            // 8 paths fall back to 4 on a match size too large for them;
            // SgbmCuda judges each frame's size and warns.
            int mw = 0, mh = 0;
            detail::sgbmCudaMatchSize(width_, height_, downscale_, mw, mh);
            const bool eight_fit = width_ <= 0 || height_ <= 0 ||
                                   detail::sgbmCudaEightPathsFit(mw, mh, c.num_disparities);
            std::cout << "[SgbmStereoBackend] device=cuda (cv::cuda::StereoSGM "
                      << (!c.eight_paths ? "4 paths"
                          : eight_fit    ? "8 paths"
                                         : "8 paths, 4 at this size")
                      << ", numDisp=" << c.num_disparities
                      << ", P1=" << c.p1 << ", P2=" << c.p2 << ", downscale=" << downscale_
                      << (disp_filter_ == DispFilter::WLS ? "; WLS is CPU-only and is skipped" : "")
                      << ")" << std::endl;
        } else {
            CNDCAM_LOG_WARN("SgbmStereoBackend", "CUDA SGBM unavailable (" << why << "); using the CPU");
        }
    }
#endif
    if (!use_cuda_) std::cout << "[SgbmStereoBackend] device=cpu" << std::endl;

    is_open_ = true;
    seq_     = 0;
    std::cout << "[SgbmStereoBackend] opened " << width_ << "x" << height_
              << " fx=" << intr_.fx << " baseline=" << baseline_m_ << "m"
              << " numDisp=" << nd << " block=" << bs
              << " mode=" << sgbmModeName(sgbm_mode)
              << " downscale=" << downscale_
              << " dispFilter=" << (disp_filter_ == DispFilter::WLS ? "wls" : "none")
              << (conf_threshold_ > 0.0 ? " conf_mask" : "")
              << (crop_ ? " crop" : "") << std::endl;
    return true;
}

void SgbmStereoBackend::close() {
    is_open_ = false;
    use_cuda_ = false;
    cuda_.reset();
}
bool SgbmStereoBackend::isOpen() const   { return is_open_; }
Intrinsics SgbmStereoBackend::intrinsics() const {
    Intrinsics out = intr_;
    const double fs = thermal_focal_scale_.load(std::memory_order_relaxed);
    out.fx *= fs;
    out.fy *= fs;
    return out;
}

void SgbmStereoBackend::setThermalCompensation(double focal_scale, double disparity_shift_px) {
    const double fs = (std::isfinite(focal_scale) && focal_scale > 0.0)
                          ? std::clamp(focal_scale, 0.5, 2.0)
                          : 1.0;
    const double dd = std::isfinite(disparity_shift_px) ? disparity_shift_px : 0.0;
    thermal_focal_scale_.store(fs, std::memory_order_relaxed);
    thermal_dd_px_.store(dd, std::memory_order_relaxed);
}

// Reconfigure disparity-stage filters at runtime without reopening. The matcher objects themselves are created in open().
void SgbmStereoBackend::setFilterParams(const StereoParams& p) {
    std::lock_guard<std::mutex> lk(filter_mtx_);

    std::string df = p.disp_filter;
    const DispFilter nf = (df == "wls") ? DispFilter::WLS : DispFilter::None;
    if (nf == DispFilter::WLS && wls_) {   // WLS strength can also be adjusted at runtime
        wls_->setLambda(p.wls_lambda);
        wls_->setSigmaColor(p.wls_sigma);
    }
    disp_filter_    = nf;
    conf_threshold_ = (p.conf_threshold > 0.0 && p.conf_threshold <= 1.0) ? p.conf_threshold : 0.0;

    std::cout << "[SgbmStereoBackend] setFilterParams dispFilter="
              << (disp_filter_ == DispFilter::WLS ? "wls" : "none")
              << (conf_threshold_ > 0.0 ? " conf_mask" : "") << std::endl;
}

bool SgbmStereoBackend::calc(const ImageBuffer& left, const ImageBuffer& right, Frame& out) {
    beginOperation();
    const bool ok = calcImpl(left, right, out);
    last_status_ = ok ? Status::Ok()
        : takeFailure(is_open_ ? StatusCode::InternalError : StatusCode::InvalidParam,
                      is_open_ ? "depth computation failed" : "backend is not open");
    return ok;
}

bool SgbmStereoBackend::calcCuda(const CudaImageBuffer& left, const CudaImageBuffer& right,
                                 Frame& out) {
    return calcCudaWithLease(left, right, {}, out);
}

bool SgbmStereoBackend::calcCudaWithLease(const CudaImageBuffer& left, const CudaImageBuffer& right,
                                          const std::shared_ptr<void>& lease, Frame& out) {
    beginOperation();
    if (!is_open_ || !use_cuda_ || !cuda_) {
        // Only an open backend on the CUDA path takes device images.
        last_status_ = Status::Error(StatusCode::NotSupported,
                                     is_open_ ? "the SGBM backend runs on the CPU in this build or machine"
                                              : "this backend takes CUDA input only when open on the CUDA path");
        return false;
    }
    if (left.empty() || right.empty()) {
        last_status_ = Status::Error(StatusCode::InvalidParam, "empty CUDA input image");
        return false;
    }
    const double fscale = thermal_focal_scale_.load(std::memory_order_relaxed);
    const double dd_full = thermal_dd_px_.load(std::memory_order_relaxed);
    detail::SgbmCudaFrameParams fp;
    fp.sx = cuda_->computeScale(left.width, left.height);
    fp.fxb_mm = (intr_.fx * fscale * fp.sx) * baseline_m_ * 1000.0;
    fp.dd_compute_px = dd_full * fp.sx;
    fp.crop_x = cropColumns(fp.sx, left.width);
    std::string why;
    if (!cuda_->compute(left, right, lease, fp, out, why)) {
        last_status_ = Status::Error(StatusCode::InternalError, "CUDA SGBM failed: " + why);
        return false;
    }
    Intrinsics output_intr = intr_;
    output_intr.fx *= fscale;
    output_intr.fy *= fscale;
    output_intr.width = left.width - fp.crop_x;
    output_intr.height = left.height;
    output_intr.cx -= fp.crop_x;
    out.intrinsics = output_intr;
    out.disparity_baseline_m = baseline_m_;
    out.depth_compute = DepthComputeDevice::Cuda;
    out.setCaptureMeta(
        static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()),
        seq_++);
    last_status_ = Status::Ok();
    return true;
}

bool SgbmStereoBackend::calcImpl(const ImageBuffer& left, const ImageBuffer& right, Frame& out) {
    if (!is_open_) return false;
    const double fscale = thermal_focal_scale_.load(std::memory_order_relaxed);
    const double dd_full = thermal_dd_px_.load(std::memory_order_relaxed);
    if (use_cuda_) {
        // A host pair on the CUDA path: matched on the GPU, returned on the
        // host (depth, color, confidence, disparity) as the CPU path does.
        detail::SgbmCudaFrameParams fp;
        fp.sx = cuda_->computeScale(left.width, left.height);
        fp.fxb_mm = (intr_.fx * fscale * fp.sx) * baseline_m_ * 1000.0;
        fp.dd_compute_px = dd_full * fp.sx;
        fp.crop_x = cropColumns(fp.sx, left.width);
        std::string why;
        if (!cuda_->computeHost(left, right, fp, out, why)) {
            CNDCAM_MAKE_ERROR(StatusCode::InternalError, "SgbmStereoBackend", "CUDA SGBM failed: " << why);
            return false;
        }
        Intrinsics output_intr = intr_;
        output_intr.fx *= fscale;
        output_intr.fy *= fscale;
        output_intr.width = left.width - fp.crop_x;
        output_intr.height = left.height;
        output_intr.cx -= fp.crop_x;
        out.intrinsics = output_intr;
        out.disparity_baseline_m = baseline_m_;
        out.depth_compute = DepthComputeDevice::Cuda;
        out.setCaptureMeta(
            static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()),
            seq_++);
        return true;
    }
    cv::Mat gl = toGray(left), gr = toGray(right);
    if (gl.empty() || gr.empty() || gl.size() != gr.size()) return false;

    // Downscaling helps a lot because compute cost is roughly proportional to pixel count.
    // Disparity and fx shrink by the same factor, so metric depth stays invariant:
    // Z = (fx*s)*baseline / (d*s) = fx*baseline / d.
    cv::Mat cl = gl, cr = gr;
    if (downscale_ < 0.999) {
        cv::resize(gl, cl, cv::Size(), downscale_, downscale_, cv::INTER_AREA);
        cv::resize(gr, cr, cv::Size(), downscale_, downscale_, cv::INTER_AREA);
    }
    // Actual applied scale after rounding, used to scale fx.
    const double sx = static_cast<double>(cl.cols) / gl.cols;

    // Disparity is computed as CV_16S with 1/16 fixed-point precision.
    cv::Mat disp16;
    sgbm_->compute(cl, cr, disp16);

    // Snapshot filter controls for this frame to avoid racing with runtime reconfiguration in setFilterParams().
    DispFilter disp_filter; double conf_threshold;
    {
        std::lock_guard<std::mutex> lk(filter_mtx_);
        disp_filter = disp_filter_;  conf_threshold = conf_threshold_;
    }

    // Optional disparity-stage post-processing. Output stays in CV_16S (1/16 fixed-point),
    // so the downstream depth conversion path is unchanged.
    cv::Mat disp_use = disp16;
    cv::Mat filtered;
    if (disp_filter == DispFilter::WLS && right_matcher_ && wls_) {
        // WLS uses the right-matcher disparity and the left image as guidance for edge preservation and hole filling.
        cv::Mat dispR;
        right_matcher_->compute(cr, cl, dispR);
        wls_->filter(disp16, cl, filtered, dispR);
        if (conf_threshold > 0.0) {
            // Invalidate low-confidence pixels as zero. This trades completeness for accuracy, which is useful in evaluation.
            cv::Mat conf = wls_->getConfidenceMap();  // CV_8U, 0~255
            if (!conf.empty() && conf.size() == filtered.size())
                filtered.setTo(0, conf < (conf_threshold * 255.0));
        }
        disp_use = filtered;
    }

    // Convert the engine's disparity (after WLS when enabled) to depth in
    // millimetres (Z16). Post-processing filters are not applied here: callers
    // run cndcam_depthfilter on Frame::depth or Frame::disparity themselves.
    const double fxb_mm = (intr_.fx * fscale * sx) * baseline_m_ * 1000.0;  // (fx·s)·baseline [mm]
    const double dd_compute_px = dd_full * sx;
    cv::Mat depth_s(disp_use.rows, disp_use.cols, CV_16UC1, cv::Scalar(0));
    // Disparity in output (full-resolution) pixels: d_full = d_compute / s, so
    // it matches Frame::depth's grid and intrinsics.fx.
    cv::Mat disp_s(disp_use.rows, disp_use.cols, CV_32FC1, cv::Scalar(0));
    for (int y = 0; y < disp_use.rows; ++y) {
        const short* dptr = disp_use.ptr<short>(y);
        uint16_t*    zptr = depth_s.ptr<uint16_t>(y);
        float*       fptr = disp_s.ptr<float>(y);
        for (int x = 0; x < disp_use.cols; ++x) {
            const double raw_d = dptr[x] / 16.0;   // Disparity in pixels at the compute resolution
            if (raw_d > 0.0) {
                const double d = raw_d - dd_compute_px;
                if (d > 0.0) {
                    const double z = fxb_mm / d;
                    if (z > 0.0 && z < 65535.0) {
                        zptr[x] = static_cast<uint16_t>(z);
                        fptr[x] = static_cast<float>(d / sx);
                    }
                }
            }
        }
    }

    // Per-pixel confidence: 0 means invalid and 255 is maximum confidence.
    // Use the WLS confidence map when available, otherwise derive it from the valid-disparity mask.
    // It follows the same geometry path as depth (compute resolution -> upscale -> crop) to keep pixel alignment.
    cv::Mat conf_s;
    if (disp_filter == DispFilter::WLS && wls_) {
        cv::Mat wc = wls_->getConfidenceMap();   // CV_8U in the range 0..255
        if (!wc.empty() && wc.size() == disp_use.size()) wc.convertTo(conf_s, CV_8U);
    }
    if (conf_s.empty()) {
        conf_s = cv::Mat(disp_use.size(), CV_8U, cv::Scalar(0));
        conf_s.setTo(255, disp_use > 0);         // Valid disparity means maximum confidence
    }

    // Restore depth to the original full resolution so it aligns with the color image in viewers and overlays.
    // Metric Z values are resolution-invariant, so nearest-neighbor upscaling simply replicates them.
    cv::Mat depth, disparity, conf;
    if (depth_s.size() == gl.size()) {
        depth = depth_s;
        disparity = disp_s;
        conf = conf_s;
    }
    else {
        cv::resize(depth_s, depth, gl.size(), 0, 0, cv::INTER_NEAREST);
        cv::resize(disp_s, disparity, gl.size(), 0, 0, cv::INTER_NEAREST);
        cv::resize(conf_s,  conf,  gl.size(), 0, 0, cv::INTER_NEAREST);
    }

    cv::Mat color = toBgr(left);
    if (color.empty())
        color = cv::Mat(gl.rows, gl.cols, CV_8UC3, cv::Scalar(0, 0, 0));

    Intrinsics output_intr = intr_;
    output_intr.fx *= fscale;
    output_intr.fy *= fscale;
    output_intr.width = gl.cols;
    output_intr.height = gl.rows;

    // Crop the invalid disparity band on the left edge by converting its width (min_disp + nd at compute scale)
    // to full-resolution pixels, then adjust cx so color, depth, and intrinsics stay consistent.
    {
        const int cropx = cropColumns(sx, depth.cols);
        if (cropx > 0) {
            depth = depth.colRange(cropx, depth.cols).clone();
            disparity = disparity.colRange(cropx, disparity.cols).clone();
            color = color.colRange(cropx, color.cols).clone();
            conf  = conf.colRange(cropx, conf.cols).clone();
            output_intr.cx -= cropx;
            output_intr.width = depth.cols;
        }
    }

    detail::wrapFrame(out, std::move(color), PixelFormat::BGR8,
                           std::move(depth), PixelFormat::Z16,
                           std::move(conf),  PixelFormat::GRAY8,
                           std::move(disparity));
    out.intrinsics = output_intr;
    out.disparity_baseline_m = baseline_m_;
    out.depth_compute = DepthComputeDevice::Cpu;
    out.setCaptureMeta(
        static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()),
        seq_++);
    return true;
}

} // namespace cndcam
