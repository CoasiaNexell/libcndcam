// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "sgbm_cuda.hpp"

#if defined(CNDCAM_SGBM_CUDA)
#include "../frame_internal.hpp"
#include "cndcam/logging.hpp"
#include "sgbm_cuda_limits.hpp"

#include <opencv2/core/cuda.hpp>
#include <opencv2/core/cuda_stream_accessor.hpp>
#include <opencv2/cudaimgproc.hpp>
#include <opencv2/cudastereo.hpp>
#include <opencv2/cudawarping.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>
#endif

namespace cndcam {
namespace detail {

#if defined(CNDCAM_SGBM_CUDA)

namespace {

// Output storage one frame owns until its holder goes. Reused once nothing
// but the pool refers to it, so a steady stream allocates nothing.
struct SgbmCudaOutput {
    cv::cuda::GpuMat depth, confidence, disparity, color;
    bool borrowed_color = false;   // color views the caller's left image
};

int matType(PixelFormat f) {
    switch (f) {
        case PixelFormat::BGR8:
        case PixelFormat::RGB8: return CV_8UC3;
        case PixelFormat::GRAY8: return CV_8UC1;
        default: return -1;
    }
}

cv::cuda::GpuMat wrap(const CudaImageBuffer& b) {
    const int type = matType(b.format);
    if (type < 0 || b.empty()) return cv::cuda::GpuMat();
    return cv::cuda::GpuMat(b.height, b.width, type, const_cast<void*>(b.data),
                            static_cast<size_t>(b.stride));
}

} // namespace

struct SgbmCuda::Impl {
    SgbmCudaConfig config;
    cv::Ptr<cv::cuda::StereoSGM> sgm;
    cv::cuda::Stream stream;
    cv::cuda::GpuMat gray_l, gray_r, small_l, small_r, disp16;
    cv::cuda::GpuMat up_l, up_r;   // host pairs, uploaded
    std::vector<std::shared_ptr<SgbmCudaOutput>> pool;
    // The mode sgm runs: config.eight_paths, unless the match size is too
    // large for it (sgbmCudaEightPathsFit()). The size last warned about, so
    // one size warns once.
    bool eight_paths = false;
    int warned_w = -1, warned_h = -1;

    void createMatcher(bool eight) {
        sgm = cv::cuda::createStereoSGM(config.min_disparity, config.num_disparities, config.p1,
                                        config.p2, config.uniqueness_ratio,
                                        eight ? cv::cuda::StereoSGM::MODE_HH
                                              : cv::cuda::StereoSGM::MODE_HH4);
        sgm->setDisp12MaxDiff(config.disp12_max_diff);
        eight_paths = eight;
    }
    // Judged on every frame from the size actually matched: the input size
    // and the downscale decide it, and a new size is judged again.
    void selectPaths(int w, int h) {
        if (!config.eight_paths) return;
        const bool fit = sgbmCudaEightPathsFit(w, h, config.num_disparities);
        if (fit == eight_paths) return;
        createMatcher(fit);
        if (!fit && (w != warned_w || h != warned_h)) {
            warned_w = w;
            warned_h = h;
            CNDCAM_LOG_WARN("SgbmCuda", "8-path SGBM cannot match " << w << "x" << h << " at "
                      << config.num_disparities << " disparities (the CUDA matcher's buffer "
                         "overflows); using 4 paths at this size");
        } else if (fit) {
            std::cout << "[SgbmCuda] " << w << "x" << h << ": back to 8-path SGBM" << std::endl;
        }
    }

    std::shared_ptr<SgbmCudaOutput> takeOutput() {
        for (auto& o : pool)
            if (o.use_count() == 1) return o;
        auto o = std::make_shared<SgbmCudaOutput>();
        if (pool.size() < 6) pool.push_back(o);
        return o;
    }
    void toGray(const cv::cuda::GpuMat& in, PixelFormat f, cv::cuda::GpuMat& out) {
        if (f == PixelFormat::GRAY8) out = in;
        else cv::cuda::cvtColor(in, out, f == PixelFormat::RGB8 ? cv::COLOR_RGB2GRAY
                                                                : cv::COLOR_BGR2GRAY, 0, stream);
    }
};

SgbmCuda::SgbmCuda() : impl_(std::make_unique<Impl>()) {}
SgbmCuda::~SgbmCuda() = default;

bool SgbmCuda::available() {
    try {
        return cv::cuda::getCudaEnabledDeviceCount() > 0;
    } catch (...) {
        return false;
    }
}

bool SgbmCuda::open(const SgbmCudaConfig& c, std::string& why) {
    if (!available()) { why = "no CUDA device"; return false; }
    try {
        impl_->config = c;
        impl_->warned_w = impl_->warned_h = -1;
        impl_->createMatcher(c.eight_paths);
        impl_->pool.clear();
    } catch (const cv::Exception& e) {
        why = e.what();
        return false;
    }
    return true;
}

double SgbmCuda::computeScale(int width, int height) const {
    const double s = impl_->config.downscale;
    if (s >= 0.999 || width <= 0) return 1.0;
    // cv::cuda::resize with fx/fy rounds the size as cv::resize does.
    const int cw = static_cast<int>(std::lround(width * s));
    (void)height;
    return static_cast<double>(cw) / width;
}

bool SgbmCuda::compute(const CudaImageBuffer& left, const CudaImageBuffer& right,
                       const std::shared_ptr<void>& lease, const SgbmCudaFrameParams& fp,
                       Frame& out, std::string& why) {
    Impl& m = *impl_;
    if (!m.sgm) { why = "CUDA matcher is not open"; return false; }
    if (left.format != right.format || left.width != right.width || left.height != right.height) {
        why = "left/right device images differ in size or format";
        return false;
    }
    const cv::cuda::GpuMat l = wrap(left), r = wrap(right);
    if (l.empty() || r.empty()) { why = "device input must be BGR8, RGB8 or GRAY8"; return false; }
    try {
        cv::cuda::GpuMat gl, gr;
        m.toGray(l, left.format, m.gray_l);
        m.toGray(r, right.format, m.gray_r);
        gl = m.gray_l; gr = m.gray_r;
        if (m.config.downscale < 0.999) {
            cv::cuda::resize(m.gray_l, m.small_l, cv::Size(), m.config.downscale, m.config.downscale,
                             cv::INTER_AREA, m.stream);
            cv::cuda::resize(m.gray_r, m.small_r, cv::Size(), m.config.downscale, m.config.downscale,
                             cv::INTER_AREA, m.stream);
            gl = m.small_l; gr = m.small_r;
        }
        m.selectPaths(gl.cols, gl.rows);
        m.sgm->compute(gl, gr, m.disp16, m.stream);

        const int full_w = l.cols, full_h = l.rows;
        const int crop = std::min(std::max(fp.crop_x, 0), full_w - 1);
        const int ow = full_w - crop, oh = full_h;
        auto o = m.takeOutput();
        if (o->borrowed_color) { o->color.release(); o->borrowed_color = false; }
        o->depth.create(oh, ow, CV_16UC1);
        o->disparity.create(oh, ow, CV_32FC1);
        o->confidence.create(oh, ow, CV_8UC1);
        cudaStream_t cs = cv::cuda::StreamAccessor::getStream(m.stream);
        if (!launchSgbmDepthKernel(m.disp16.data, m.disp16.step, m.disp16.cols, m.disp16.rows,
                                   o->depth.data, o->depth.step,
                                   o->disparity.data, o->disparity.step,
                                   o->confidence.data, o->confidence.step,
                                   ow, oh, full_w, full_h, crop, fp.fxb_mm, fp.sx, cs,
                                   fp.dd_compute_px)) {
            why = "depth kernel launch failed";
            return false;
        }
        const cv::cuda::GpuMat roi = l.colRange(crop, full_w);
        const bool borrow = lease && left.format == PixelFormat::BGR8;
        if (borrow) {
            o->color = roi;
            o->borrowed_color = true;
        } else if (left.format == PixelFormat::BGR8) {
            roi.copyTo(o->color, m.stream);
        } else {
            cv::cuda::cvtColor(roi, o->color, left.format == PixelFormat::RGB8 ? cv::COLOR_RGB2BGR
                                                                                : cv::COLOR_GRAY2BGR,
                               0, m.stream);
        }
        // The stream is non-blocking for other streams; publish only finished work.
        m.stream.waitForCompletion();

        wrapCudaFrame(out, o->color, o->depth, o->confidence, cv::Mat(), o,
                      borrow ? lease : std::shared_ptr<void>{});
        out.cuda_disparity = {o->disparity.data, o->disparity.cols, o->disparity.rows,
                              static_cast<int>(o->disparity.step), PixelFormat::DISPARITY_F32, 0};
    } catch (const cv::Exception& e) {
        why = e.what();
        return false;
    }
    return true;
}

bool SgbmCuda::computeHost(const ImageBuffer& left, const ImageBuffer& right,
                           const SgbmCudaFrameParams& fp, Frame& out, std::string& why) {
    Impl& m = *impl_;
    const int type = matType(left.format);
    if (type < 0 || left.format != right.format || left.empty() || right.empty() ||
        left.width != right.width || left.height != right.height) {
        why = "host pair must be one size and BGR8, RGB8 or GRAY8";
        return false;
    }
    try {
        const cv::Mat hl(left.height, left.width, type, const_cast<uint8_t*>(left.data),
                         static_cast<size_t>(left.stride));
        const cv::Mat hr(right.height, right.width, type, const_cast<uint8_t*>(right.data),
                         static_cast<size_t>(right.stride));
        m.up_l.upload(hl, m.stream);
        m.up_r.upload(hr, m.stream);
        const CudaImageBuffer dl{m.up_l.data, m.up_l.cols, m.up_l.rows,
                                 static_cast<int>(m.up_l.step), left.format, 0};
        const CudaImageBuffer dr{m.up_r.data, m.up_r.cols, m.up_r.rows,
                                 static_cast<int>(m.up_r.step), right.format, 0};
        Frame device;
        if (!compute(dl, dr, {}, fp, device, why)) return false;
        const auto pair = std::static_pointer_cast<CudaFramePair>(device.holder);
        const cv::cuda::GpuMat ddisp(device.cuda_disparity.height, device.cuda_disparity.width, CV_32FC1,
                                     const_cast<void*>(device.cuda_disparity.data),
                                     static_cast<size_t>(device.cuda_disparity.stride));
        cv::Mat color, depth, conf, disparity;
        pair->color.download(color, m.stream);
        pair->depth.download(depth, m.stream);
        pair->confidence.download(conf, m.stream);
        ddisp.download(disparity, m.stream);
        m.stream.waitForCompletion();
        wrapFrame(out, std::move(color), PixelFormat::BGR8, std::move(depth), PixelFormat::Z16,
                  std::move(conf), PixelFormat::GRAY8, std::move(disparity));
    } catch (const cv::Exception& e) {
        why = e.what();
        return false;
    }
    return true;
}

#else  // !CNDCAM_SGBM_CUDA

struct SgbmCuda::Impl {};
SgbmCuda::SgbmCuda() = default;
SgbmCuda::~SgbmCuda() = default;
bool SgbmCuda::available() { return false; }
bool SgbmCuda::open(const SgbmCudaConfig&, std::string& why) {
    why = "this build has no CUDA SGBM (needs CNDCAM_WITH_CUDA and OpenCV cudastereo)";
    return false;
}
double SgbmCuda::computeScale(int, int) const { return 1.0; }
bool SgbmCuda::compute(const CudaImageBuffer&, const CudaImageBuffer&, const std::shared_ptr<void>&,
                       const SgbmCudaFrameParams&, Frame&, std::string& why) {
    why = "this build has no CUDA SGBM";
    return false;
}
bool SgbmCuda::computeHost(const ImageBuffer&, const ImageBuffer&, const SgbmCudaFrameParams&,
                           Frame&, std::string& why) {
    why = "this build has no CUDA SGBM";
    return false;
}

#endif

} // namespace detail
} // namespace cndcam
