// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Helpers shared by the per-library binding files.
#pragma once
#include <cndcam/image_buffer.hpp>
#include <cndcam/status.hpp>
#include <cndcam/types.hpp>

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <memory>

namespace cndcam_py {

// Registers StatusCode and cndcam.Error.
void bindCommon(pybind11::module_& m);

// Raise cndcam.Error (a RuntimeError with .status and .message) for a failed SDK call.
[[noreturn]] void raiseStatus(const cndcam::Status& status);

// Copy a non-owning image (pointer + stride) into a tightly packed numpy array.
// None for an empty image.
pybind11::object copyImage(const cndcam::ImageBuffer& image);

// A numpy array lent to the SDK as an ImageBuffer. `keep` holds the (contiguous) data, so the
// HostImage must outlive the SDK call that reads it.
//   (h, w, 3) uint8 -> BGR8     (h, w) uint8 -> GRAY8
struct HostImage {
    pybind11::array keep;
    cndcam::ImageBuffer buffer;
};
HostImage hostImage(const pybind11::array& array);

// A view of device (CUDA) memory. Python cannot read it directly: it only passes it from one SDK
// call to the next, or downloads it with StereoPipeline.copy_*_to_host. `holder` keeps the owner
// alive when the memory belongs to a captured frame; memory borrowed from a Rectifier or a depth
// engine is valid until that object's next call, as in C++.
struct PyCudaImage {
    cndcam::CudaImageBuffer buffer;
    std::shared_ptr<void> holder;
};

// What grab()/calc() hand to Python: numpy copies of the host images, valid for as long as Python
// keeps them, and the native frame for the device views and the host-copy helpers.
struct PyFrame {
    pybind11::object color = pybind11::none();           // BGR8 (h, w, 3) uint8; None when the mode has no colour
    pybind11::object color_right = pybind11::none();     // the right eye, in modes that deliver a pair with depth
    pybind11::object depth = pybind11::none();           // Z16 (h, w) uint16, raw units; metres = raw * depth_scale
    pybind11::object confidence = pybind11::none();      // GRAY8, or None
    pybind11::object disparity = pybind11::none();       // float32 model disparity, or None
    std::shared_ptr<cndcam::Frame> native = std::make_shared<cndcam::Frame>();
};
PyFrame makeFrame(const cndcam::Frame& frame);

// One synchronised left/right pair. left/right/raw_* are numpy copies (None when the camera keeps
// frames on the GPU); cuda_* are views of the GPU frames. `native` is the frame itself: it keeps the
// memory alive and is what StereoPipeline.process() takes.
struct PyStereoFrame {
    pybind11::object left = pybind11::none();
    pybind11::object right = pybind11::none();
    pybind11::object raw_left = pybind11::none();
    pybind11::object raw_right = pybind11::none();
    PyCudaImage cuda_left;
    PyCudaImage cuda_right;
    uint64_t timestamp_ns = 0;
    uint64_t seq = 0;
    cndcam::StereoCaptureMeta capture;
    cndcam::StereoIntrinsics intrinsics;
    std::shared_ptr<cndcam::StereoFrame> native = std::make_shared<cndcam::StereoFrame>();
};
PyStereoFrame makeStereoFrame(std::shared_ptr<cndcam::StereoFrame> native);

} // namespace cndcam_py
