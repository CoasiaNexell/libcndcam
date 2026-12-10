// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/rectify.hpp"
#if defined(CNDCAM_HAS_CUDA)
#include "rectify_cuda_backend.hpp"
#endif

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <cstring>

namespace cndcam {
namespace {

cv::Mat toMat(const double* values, int rows, int cols) {
    cv::Mat result(rows, cols, CV_64F);
    std::memcpy(result.ptr<double>(), values, sizeof(double) * rows * cols);
    return result;
}

cv::Mat cameraMatrix(const CameraIntrinsics& camera) {
    // Matx, not the Mat_ comma initializer: OpenCV 4.14 deprecates that.
    return cv::Mat(cv::Matx33d(camera.fx, 0, camera.cx,
                               0, camera.fy, camera.cy, 0, 0, 1));
}

cv::Mat distortion(const CameraIntrinsics& camera) {
    const int count = camera.num_dist > 0 ? camera.num_dist : 5;
    return cv::Mat(1, count, CV_64F,
                   const_cast<double*>(camera.dist)).clone();
}

cv::Mat wrapMat(const ImageBuffer& buffer) {
    switch (buffer.format) {
        case PixelFormat::BGR8:
        case PixelFormat::RGB8:
            return cv::Mat(buffer.height, buffer.width, CV_8UC3,
                           const_cast<std::uint8_t*>(buffer.data), buffer.stride);
        case PixelFormat::GRAY8:
            return cv::Mat(buffer.height, buffer.width, CV_8UC1,
                           const_cast<std::uint8_t*>(buffer.data), buffer.stride);
        default:
            return {};
    }
}

ImageBuffer asBuffer(cv::Mat& image, PixelFormat format) {
    if (image.empty()) return {};
    return {image.data, image.cols, image.rows,
            static_cast<int>(image.step), format};
}

CameraIntrinsics fromProjection(const cv::Mat& projection, int width, int height) {
    CameraIntrinsics result;
    result.width = width; result.height = height;
    result.fx = projection.at<double>(0, 0);
    result.fy = projection.at<double>(1, 1);
    result.cx = projection.at<double>(0, 2);
    result.cy = projection.at<double>(1, 2);
    return result;
}

} // namespace

struct Undistorter::Impl {
    bool ok = false;
    cv::Mat mapX, mapY, output;
    PixelFormat format = PixelFormat::Unknown;
    int width = 0, height = 0;
};

Undistorter::Undistorter(const CameraIntrinsics& camera)
    : impl_(std::make_unique<Impl>()) {
    if (camera.width <= 0 || camera.height <= 0 ||
        camera.fx <= 0.0 || camera.fy <= 0.0) return;
    const cv::Mat K = cameraMatrix(camera);
    cv::initUndistortRectifyMap(K, distortion(camera), cv::Mat(), K,
        cv::Size(camera.width, camera.height), CV_16SC2,
        impl_->mapX, impl_->mapY);
    impl_->width = camera.width; impl_->height = camera.height;
    impl_->ok = !impl_->mapX.empty();
}

Undistorter::~Undistorter() = default;
bool Undistorter::ready() const { return impl_->ok; }

bool Undistorter::undistort(const ImageBuffer& input) {
    if (!impl_->ok || input.empty() || input.width != impl_->width ||
        input.height != impl_->height) return false;
    const cv::Mat image = wrapMat(input);
    if (image.empty()) return false;
    cv::remap(image, impl_->output, impl_->mapX, impl_->mapY, cv::INTER_LINEAR);
    impl_->format = input.format;
    return true;
}

ImageBuffer Undistorter::output() const {
    return asBuffer(impl_->output, impl_->format);
}

struct Rectifier::Impl {
    bool ok = false;
    cv::Mat map1x, map1y, map2x, map2y;
    // Output slots, not one buffer.
    //
    // leftRect()/rightRect() hand out a view of the last slot written, and a
    // consumer on another thread reads it while this one is already remapping
    // the next frame. With a single buffer that overwrite lands in the middle
    // of whatever is reading it. Two is the minimum that lets the two run at
    // once; a third would only help if the producer could get two frames ahead
    // of the consumer, which it cannot -- it has nowhere to put the second.
    static constexpr int kSlots = 2;
    cv::Mat outL[kSlots], outR[kSlots];
    int slot = 0;
    PixelFormat leftFormat = PixelFormat::Unknown;
    PixelFormat rightFormat = PixelFormat::Unknown;
    CameraIntrinsics rectL, rectR;
    double baseline = 0.0;
    int width = 0, height = 0;
#if defined(CNDCAM_HAS_CUDA)
    std::unique_ptr<detail::CudaRectifyBackend> cuda;
#endif
};

Rectifier::Rectifier(const StereoRectifyParams& params)
    : Rectifier(params, RectifyDevice::Auto) {}

Rectifier::Rectifier(const StereoRectifyParams& params, RectifyDevice device)
    : impl_(std::make_unique<Impl>()) {
    // Input is the window the sensor delivers; output is the rectified frame.
    // They differ only for a wide read, which reads more than it puts out.
    const int width = params.left.width, height = params.left.height;
    if (width <= 0 || height <= 0 || params.right.width != width ||
        params.right.height != height) return;
    const int out_w = params.outputWidth(), out_h = params.outputHeight();
    // A rectified frame never reads more than the window delivers: a wide read
    // puts out less, never more. A mode that says otherwise would rectify into
    // black borders that look like an image, so it gets no rectifier at all --
    // the same refusal the calibration tool makes.
    if (out_w <= 0 || out_h <= 0 || out_w > width || out_h > height) return;

    const cv::Mat P1 = toMat(params.P1, 3, 4);
    const cv::Mat P2 = toMat(params.P2, 3, 4);
    // One map for every path, in OpenCV's fixed-point form: integer source
    // coordinates plus a 1/32 px fraction. The rectified frame has to be the
    // same on every platform the camera runs on, and the quantisation is what
    // makes it so -- the float noise between one CPU's math library and
    // another's is far below 1/32 px, so every platform rounds to the same
    // map. A device path gets this map converted, not one of its own: building
    // a float map for the GPU is how its output and the CPU's used to differ in
    // the coordinates as well as in the interpolation.
    const int map_type = CV_16SC2;
    // An equidistant (fisheye) calibration has its own projection and its own
    // four coefficients. The pinhole call would read those four as k1 k2 p1 p2
    // and produce an image that is wrong everywhere -- the calibration tool
    // builds its maps with cv::fisheye for this model, and so does this.
    if (params.distortion_model == DistortionModel::Equidistant) {
        const auto fisheyeD = [](const CameraIntrinsics& c) {
            return cv::Mat(1, 4, CV_64F, const_cast<double*>(c.dist)).clone();
        };
        cv::fisheye::initUndistortRectifyMap(cameraMatrix(params.left), fisheyeD(params.left),
            toMat(params.R1, 3, 3), P1, cv::Size(out_w, out_h), map_type,
            impl_->map1x, impl_->map1y);
        cv::fisheye::initUndistortRectifyMap(cameraMatrix(params.right), fisheyeD(params.right),
            toMat(params.R2, 3, 3), P2, cv::Size(out_w, out_h), map_type,
            impl_->map2x, impl_->map2y);
    } else {
        cv::initUndistortRectifyMap(cameraMatrix(params.left), distortion(params.left),
            toMat(params.R1, 3, 3), P1, cv::Size(out_w, out_h), map_type,
            impl_->map1x, impl_->map1y);
        cv::initUndistortRectifyMap(cameraMatrix(params.right), distortion(params.right),
            toMat(params.R2, 3, 3), P2, cv::Size(out_w, out_h), map_type,
            impl_->map2x, impl_->map2y);
    }

#if defined(CNDCAM_HAS_CUDA)
    // Cpu leaves the device out altogether: rectify() then takes cv::remap and
    // the rectifyCuda() calls report that there is no device.
    //
    // cv::cuda::remap takes float maps only. The conversion is exact -- each
    // coordinate is an integer plus k/32 -- so the device samples the very
    // points the CPU does; what is left between them is the arithmetic of the
    // bilinear weights (float there, 15-bit fixed point here).
    if (device == RectifyDevice::Auto) {
        cv::Mat f1x, f1y, f2x, f2y;
        cv::convertMaps(impl_->map1x, impl_->map1y, f1x, f1y, CV_32FC1);
        cv::convertMaps(impl_->map2x, impl_->map2y, f2x, f2y, CV_32FC1);
        impl_->cuda = detail::createCudaRectifyBackend(f1x, f1y, f2x, f2y);
    }
#else
    (void)device;   // no device to choose
#endif

    impl_->rectL = fromProjection(P1, out_w, out_h);
    impl_->rectR = fromProjection(P2, out_w, out_h);
    const double fx = P2.at<double>(0, 0);
    impl_->baseline = fx != 0.0
        ? std::abs(P2.at<double>(0, 3) / fx) : params.baseline_m;
    impl_->width = width; impl_->height = height;
    impl_->ok = !impl_->map1x.empty() && !impl_->map2x.empty();
}

Rectifier::~Rectifier() = default;
bool Rectifier::ready() const { return impl_->ok; }

bool Rectifier::rectify(const ImageBuffer& left, const ImageBuffer& right) {
    if (!impl_->ok || left.empty() || right.empty() ||
        left.width != impl_->width || left.height != impl_->height ||
        right.width != impl_->width || right.height != impl_->height)
        return false;
    const cv::Mat leftImage = wrapMat(left), rightImage = wrapMat(right);
    if (leftImage.empty() || rightImage.empty()) return false;
    // Advance before writing, so the slot a consumer was handed last time is
    // the one NOT being written now. It stays intact until the frame after
    // this one, which is a full frame of validity for whoever is reading it.
    impl_->slot = (impl_->slot + 1) % Impl::kSlots;
#if defined(CNDCAM_HAS_CUDA)
    if (impl_->cuda) {
        if (!impl_->cuda->rectify(leftImage, rightImage,
                                  &impl_->outL[impl_->slot],
                                  &impl_->outR[impl_->slot])) return false;
    } else
#endif
    {
        cv::remap(leftImage, impl_->outL[impl_->slot], impl_->map1x, impl_->map1y,
                  cv::INTER_LINEAR);
        cv::remap(rightImage, impl_->outR[impl_->slot], impl_->map2x, impl_->map2y,
                  cv::INTER_LINEAR);
    }
    impl_->leftFormat = left.format; impl_->rightFormat = right.format;
    return true;
}

bool Rectifier::rectifyCuda(const ImageBuffer& left, const ImageBuffer& right) {
#if defined(CNDCAM_HAS_CUDA)
    if (!impl_->ok || !impl_->cuda || left.empty() || right.empty() ||
        left.width != impl_->width || left.height != impl_->height ||
        right.width != impl_->width || right.height != impl_->height) return false;
    const cv::Mat left_image = wrapMat(left), right_image = wrapMat(right);
    if (left_image.empty() || right_image.empty()) return false;
    if (!impl_->cuda->rectify(left_image, right_image, nullptr, nullptr)) return false;
    impl_->leftFormat = left.format;
    impl_->rightFormat = right.format;
    return true;
#else
    (void)left; (void)right;
    return false;
#endif
}

bool Rectifier::rectifyCuda(const CudaImageBuffer& left, const CudaImageBuffer& right) {
#if defined(CNDCAM_HAS_CUDA)
    if (!impl_->ok || !impl_->cuda || left.empty() || right.empty() ||
        left.width != impl_->width || left.height != impl_->height ||
        right.width != impl_->width || right.height != impl_->height) return false;
    if (!impl_->cuda->rectifyDevice(left, right)) return false;
    impl_->leftFormat = left.format;
    impl_->rightFormat = right.format;
    return true;
#else
    (void)left; (void)right;
    return false;
#endif
}

bool Rectifier::hasCudaOutput() const {
#if defined(CNDCAM_HAS_CUDA)
    return impl_->cuda && impl_->cuda->ready();
#else
    return false;
#endif
}

std::shared_ptr<void> Rectifier::cudaOutputLease() const {
#if defined(CNDCAM_HAS_CUDA)
    return hasCudaOutput() ? impl_->cuda->outputLease() : std::shared_ptr<void>{};
#else
    return {};
#endif
}

CudaImageBuffer Rectifier::leftRectCuda() const {
#if defined(CNDCAM_HAS_CUDA)
    if (!hasCudaOutput()) return {};
    return impl_->cuda->leftOutput(impl_->leftFormat);
#else
    return {};
#endif
}

CudaImageBuffer Rectifier::rightRectCuda() const {
#if defined(CNDCAM_HAS_CUDA)
    if (!hasCudaOutput()) return {};
    return impl_->cuda->rightOutput(impl_->rightFormat);
#else
    return {};
#endif
}

ImageBuffer Rectifier::leftRect() const {
    return asBuffer(impl_->outL[impl_->slot], impl_->leftFormat);
}
ImageBuffer Rectifier::rightRect() const {
    return asBuffer(impl_->outR[impl_->slot], impl_->rightFormat);
}
CameraIntrinsics Rectifier::leftRectifiedIntrinsics() const { return impl_->rectL; }
CameraIntrinsics Rectifier::rightRectifiedIntrinsics() const { return impl_->rectR; }
double Rectifier::baseline() const { return impl_->baseline; }

std::vector<MemoryItem> Rectifier::memoryUsage() const {
    std::vector<MemoryItem> out;
    const auto add = [&](const char* name, std::initializer_list<const cv::Mat*> mats) {
        size_t total = 0;
        int count = 0;
        for (const cv::Mat* m : mats) {
            if (m->empty()) continue;
            total += m->step[0] * static_cast<size_t>(m->rows);
            ++count;
        }
        if (count > 0) out.push_back({name, total, count, true});
    };
    // Kept after the device copy is made: nothing frees them.
    add("rectify maps", {&impl_->map1x, &impl_->map1y, &impl_->map2x, &impl_->map2y});
    add("rectify output slots",
        {&impl_->outL[0], &impl_->outL[1], &impl_->outR[0], &impl_->outR[1]});
#if defined(CNDCAM_HAS_CUDA)
    if (impl_->cuda)
        for (MemoryItem& item : impl_->cuda->memoryUsage()) out.push_back(std::move(item));
#endif
    return out;
}

} // namespace cndcam
