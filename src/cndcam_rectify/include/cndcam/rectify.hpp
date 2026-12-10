// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "cndcam/export.hpp"
#include "cndcam/image_buffer.hpp"
#include "cndcam/rectify_params.hpp"
#include "cndcam/types.hpp"   // MemoryItem
#include <memory>
#include <vector>

namespace cndcam {

class Undistorter {
public:
    CNDCAM_API explicit Undistorter(const CameraIntrinsics& intrinsics);
    CNDCAM_API ~Undistorter();
    Undistorter(const Undistorter&) = delete;
    Undistorter& operator=(const Undistorter&) = delete;

    CNDCAM_API bool ready() const;
    CNDCAM_API bool undistort(const ImageBuffer& input);
    CNDCAM_API ImageBuffer output() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Where Rectifier::rectify() does its work. Auto takes the device when the
// build and the machine have one. Cpu always takes the reference path
// (cndcam_rectify/DESIGN.md 8.1), which gives the same bytes on every
// platform -- for a result that has to be reproducible anywhere, such as a
// calibration QC verdict. The device path is within one level of it.
enum class RectifyDevice {
    Auto,
    Cpu,
};

class Rectifier {
public:
    CNDCAM_API explicit Rectifier(const StereoRectifyParams& params);
    CNDCAM_API Rectifier(const StereoRectifyParams& params, RectifyDevice device);
    CNDCAM_API ~Rectifier();
    Rectifier(const Rectifier&) = delete;
    Rectifier& operator=(const Rectifier&) = delete;

    CNDCAM_API bool ready() const;
    CNDCAM_API bool rectify(const ImageBuffer& left, const ImageBuffer& right);
    CNDCAM_API bool rectifyCuda(const ImageBuffer& left, const ImageBuffer& right);
    // Same, for a pair that is already on the device. Lets a capture path that
    // produced the frame there feed the depth stage without a round trip
    // through host memory. False when this build has no CUDA, when the input
    // is empty, or when its size does not match the calibration.
    CNDCAM_API bool rectifyCuda(const CudaImageBuffer& left, const CudaImageBuffer& right);
    CNDCAM_API bool hasCudaOutput() const;
    CNDCAM_API CudaImageBuffer leftRectCuda() const;
    CNDCAM_API CudaImageBuffer rightRectCuda() const;
    // Keep the current pair immutable and alive, including after this Rectifier
    // is destroyed. Holding all available slots makes rectifyCuda return false.
    CNDCAM_API std::shared_ptr<void> cudaOutputLease() const;
    CNDCAM_API ImageBuffer leftRect() const;
    CNDCAM_API ImageBuffer rightRect() const;
    CNDCAM_API CameraIntrinsics leftRectifiedIntrinsics() const;
    CNDCAM_API CameraIntrinsics rightRectifiedIntrinsics() const;
    CNDCAM_API double baseline() const;
    // The maps and output slots this rectifier holds, host and device. The
    // output slots are allocated by the first frame, so ask after it.
    CNDCAM_API std::vector<MemoryItem> memoryUsage() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cndcam
