// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam_common.hpp"

#include <pybind11/numpy.h>

#include <cstring>
#include <string>
#include <vector>

namespace py = pybind11;

namespace cndcam_py {

namespace {
py::object g_error_type;
}

void bindCommon(py::module_& m) {
    py::enum_<cndcam::StatusCode>(m, "StatusCode")
        .value("Ok", cndcam::StatusCode::Ok)
        .value("InvalidParam", cndcam::StatusCode::InvalidParam)
        .value("DeviceNotFound", cndcam::StatusCode::DeviceNotFound)
        .value("DeviceBusy", cndcam::StatusCode::DeviceBusy)
        .value("PermissionDenied", cndcam::StatusCode::PermissionDenied)
        .value("Timeout", cndcam::StatusCode::Timeout)
        .value("BackendError", cndcam::StatusCode::BackendError)
        .value("NotSupported", cndcam::StatusCode::NotSupported)
        .value("Disconnected", cndcam::StatusCode::Disconnected)
        .value("IoError", cndcam::StatusCode::IoError)
        .value("CalibError", cndcam::StatusCode::CalibError)
        .value("InternalError", cndcam::StatusCode::InternalError);

    // What a callback receives (a streaming failure, a reconnect). Calls that fail raise Error instead.
    py::class_<cndcam::Status>(m, "Status", "The outcome of an SDK operation, as a callback receives it.")
        .def(py::init<>())
        .def(py::init<cndcam::StatusCode, std::string, int>(), py::arg("code"), py::arg("message") = "",
             py::arg("system_code") = 0)
        .def("ok", &cndcam::Status::ok)
        .def("__bool__", &cndcam::Status::ok)
        .def("code", &cndcam::Status::code)
        .def("message", &cndcam::Status::message)
        .def("system_code", &cndcam::Status::systemCode)
        .def("to_string", &cndcam::Status::toString)
        .def("__repr__", [](const cndcam::Status& s) { return "<cndcam.Status " + s.toString() + ">"; });

    g_error_type = py::reinterpret_borrow<py::object>(
        PyErr_NewExceptionWithDoc("cndcam.Error", "A failed SDK call. .status is a StatusCode, .message the reason, .system_code the OS error (0 if none).",
                                  PyExc_RuntimeError, nullptr));
    m.attr("Error") = g_error_type;
}

void raiseStatus(const cndcam::Status& status) {
    py::object error = g_error_type(status.toString());
    error.attr("status") = status.code();
    error.attr("message") = status.message();
    error.attr("system_code") = status.systemCode();   // errno / GetLastError(), 0 when none
    PyErr_SetObject(g_error_type.ptr(), error.ptr());
    throw py::error_already_set();
}

py::object copyImage(const cndcam::ImageBuffer& image) {
    using cndcam::PixelFormat;
    if (image.empty()) return py::none();
    size_t channels = 1, bytes = 1;
    switch (image.format) {
    case PixelFormat::BGR8:
    case PixelFormat::RGB8:      channels = 3; break;
    case PixelFormat::GRAY8:     break;
    case PixelFormat::Z16:
    case PixelFormat::BAYER_GRBG16:
    case PixelFormat::BAYER_RGGB16:
    case PixelFormat::BAYER_BGGR16:
    case PixelFormat::BAYER_GBRG16: bytes = 2; break;
    case PixelFormat::DEPTH_F32:
    case PixelFormat::DISPARITY_F32: bytes = 4; break;
    default:
        raiseStatus(cndcam::Status::Error(cndcam::StatusCode::NotSupported,
                                          "pixel format " + std::to_string(static_cast<int>(image.format)) +
                                              " cannot be converted to a numpy array yet"));
    }
    const size_t row = static_cast<size_t>(image.width) * channels * bytes;
    std::vector<py::ssize_t> shape{image.height, image.width};
    if (channels > 1) shape.push_back(static_cast<py::ssize_t>(channels));
    py::dtype dtype = bytes == 1 ? py::dtype::of<uint8_t>()
                    : (bytes == 2 ? py::dtype::of<uint16_t>() : py::dtype::of<float>());
    // Packed row-major strides, given explicitly: pybind11 2.9 gives an array built without them
    // a stride of 0, which makes every pixel read the same byte.
    std::vector<py::ssize_t> strides(shape.size());
    py::ssize_t step = static_cast<py::ssize_t>(bytes);
    for (size_t i = shape.size(); i-- > 0;) {
        strides[i] = step;
        step *= shape[i];
    }
    py::array out(dtype, shape, strides);
    auto* dst = static_cast<uint8_t*>(out.mutable_data());
    for (int y = 0; y < image.height; ++y)
        std::memcpy(dst + y * row, image.data + static_cast<size_t>(y) * image.stride, row);
    return std::move(out);
}

HostImage hostImage(const py::array& array) {
    // uint8 only: forcecast would turn a float image in 0..1 into black pixels without a word.
    if (!array.dtype().is(py::dtype::of<uint8_t>()))
        raiseStatus(cndcam::Status::Error(cndcam::StatusCode::InvalidParam,
                                          "expected a uint8 image, got dtype " + py::str(array.dtype()).cast<std::string>()));
    auto packed = py::array_t<uint8_t, py::array::c_style | py::array::forcecast>::ensure(array);
    if (!packed || (packed.ndim() != 2 && !(packed.ndim() == 3 && packed.shape(2) == 3)))
        raiseStatus(cndcam::Status::Error(cndcam::StatusCode::InvalidParam,
                                          "expected a uint8 image of shape (h, w, 3) [BGR] or (h, w) [gray]"));
    HostImage out;
    out.keep = packed;
    out.buffer.data = static_cast<const uint8_t*>(packed.data());
    out.buffer.height = static_cast<int>(packed.shape(0));
    out.buffer.width = static_cast<int>(packed.shape(1));
    const bool colour = packed.ndim() == 3;
    out.buffer.stride = out.buffer.width * (colour ? 3 : 1);
    out.buffer.format = colour ? cndcam::PixelFormat::BGR8 : cndcam::PixelFormat::GRAY8;
    return out;
}

PyFrame makeFrame(const cndcam::Frame& frame) {
    PyFrame out;
    *out.native = frame;
    out.color = copyImage(frame.color);
    out.color_right = copyImage(frame.color_right);
    out.depth = copyImage(frame.depth);
    out.confidence = copyImage(frame.confidence);
    out.disparity = copyImage(frame.disparity);
    return out;
}

PyStereoFrame makeStereoFrame(std::shared_ptr<cndcam::StereoFrame> native) {
    PyStereoFrame out;
    out.left = copyImage(native->left);
    out.right = copyImage(native->right);
    out.raw_left = copyImage(native->raw_left);
    out.raw_right = copyImage(native->raw_right);
    out.cuda_left = PyCudaImage{native->cuda_left, native->holder};
    out.cuda_right = PyCudaImage{native->cuda_right, native->holder};
    out.timestamp_ns = native->timestamp_ns;
    out.seq = native->seq;
    out.capture = native->capture;
    out.intrinsics = native->intrinsics;
    out.native = std::move(native);
    return out;
}

} // namespace cndcam_py
