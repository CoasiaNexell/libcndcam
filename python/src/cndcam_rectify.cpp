// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam_rectify: stereo rectification and the calibration file (cndcam/rectify.hpp,
// rectify_params.hpp).
#include "cndcam_common.hpp"

#include <cndcam/rectify.hpp>
#include <cndcam/rectify_params.hpp>

#include <pybind11/stl.h>

#include <fstream>
#include <memory>
#include <string>

namespace py = pybind11;

namespace {

[[noreturn]] void fail(cndcam::StatusCode code, const std::string& what, const std::string& why = "") {
    cndcam_py::raiseStatus(cndcam::Status::Error(code, why.empty() ? what : what + ": " + why));
}

// Rectifier::rectify*() return false and say no more. Say what can be told from outside: the
// SDK's codes (InvalidParam: an input the call cannot take; NotSupported: not on this build or
// machine; BackendError is for a driver that refuses, which the false cannot be told apart from).
[[noreturn]] void rectifyFailed(const cndcam::Rectifier& r, bool cuda, bool empty_input) {
    if (!r.ready()) fail(cndcam::StatusCode::InvalidParam, "Rectification failed", "the rectifier is not ready");
    if (empty_input) fail(cndcam::StatusCode::InvalidParam, "Rectification failed", "an input image is empty");
    if (cuda && !r.hasCudaOutput())
        fail(cndcam::StatusCode::NotSupported, "GPU rectification failed", "this build or machine has no CUDA rectifier");
    fail(cndcam::StatusCode::InvalidParam, cuda ? "GPU rectification failed" : "Rectification failed",
         "the pair's size must equal the calibration mode's size");
}

} // namespace

namespace cndcam_py {

void bindRectify(py::module_& m) {
    py::class_<cndcam::CalibrationModeQuery>(m, "CalibrationModeQuery",
                                             "Which calibration mode to open. Zero / -1 matches anything.")
        .def(py::init<>())
        .def_readwrite("sensor_mode", &cndcam::CalibrationModeQuery::sensor_mode)
        .def_readwrite("read_x", &cndcam::CalibrationModeQuery::read_x)
        .def_readwrite("read_y", &cndcam::CalibrationModeQuery::read_y)
        .def_readwrite("read_w", &cndcam::CalibrationModeQuery::read_w)
        .def_readwrite("read_h", &cndcam::CalibrationModeQuery::read_h)
        .def_readwrite("out_w", &cndcam::CalibrationModeQuery::out_w)
        .def_readwrite("out_h", &cndcam::CalibrationModeQuery::out_h);

    m.def("load_stereo_calibration_yaml",
          [](const std::string& path) {
              cndcam::StereoCalibration cal;
              std::string why;
              if (!std::ifstream(path)) fail(cndcam::StatusCode::IoError, "Calibration load failed", "cannot read " + path);
              if (!cndcam::loadStereoCalibrationYaml(path, cal, &why))
                  fail(cndcam::StatusCode::CalibError, "Calibration load failed", why);
              return cal;
          },
          py::arg("path"), "Read a calibration YAML file. Raises cndcam.Error (StatusCode.CalibError).");

    m.def("parse_stereo_calibration_yaml",
          [](const std::string& text) {
              cndcam::StereoCalibration cal;
              std::string why;
              if (!cndcam::parseStereoCalibrationYaml(text, cal, &why))
                  fail(cndcam::StatusCode::CalibError, "Calibration parse failed", why);
              return cal;
          },
          py::arg("text"), "The same for a document already in memory, such as the text read from an EEPROM.");

    m.def("select_stereo_rectify_params",
          [](const cndcam::StereoCalibration& cal, const cndcam::CalibrationModeQuery& query) {
              cndcam::StereoRectifyParams params;
              std::string why;
              if (!cndcam::selectStereoRectifyParams(cal, query, params, &why))
                  fail(cndcam::StatusCode::CalibError, "Calibration mode selection failed", why);
              return params;
          },
          py::arg("calibration"), py::arg("query"),
          "The rectification parameters of the one mode matching `query`. There is no nearest match:\n"
          "raises cndcam.Error when no mode, or more than one, matches.");

    m.def("describe_calibration_modes", &cndcam::describeCalibrationModes, py::arg("calibration"),
          "The modes a calibration carries, as text for messages.");

    py::enum_<cndcam::RectifyDevice>(m, "RectifyDevice")
        .value("Auto", cndcam::RectifyDevice::Auto, "The GPU when the build and the machine have one.")
        .value("Cpu", cndcam::RectifyDevice::Cpu, "The reference path, the same bytes on every platform.");

    py::class_<cndcam::Rectifier>(m, "Rectifier", "Rectifies a left/right pair with a calibration mode's parameters.")
        .def(py::init<const cndcam::StereoRectifyParams&, cndcam::RectifyDevice>(), py::arg("params"),
             py::arg("device") = cndcam::RectifyDevice::Auto)
        .def("ready", &cndcam::Rectifier::ready)
        .def("rectify",
             [](cndcam::Rectifier& r, const py::array& left, const py::array& right) {
                 HostImage l = hostImage(left), rr = hostImage(right);
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = r.rectify(l.buffer, rr.buffer);
                 }
                 if (!ok) rectifyFailed(r, false, l.buffer.empty() || rr.buffer.empty());
             },
             py::arg("left"), py::arg("right"),
             "Rectify a BGR pair (numpy). Read the result with left_rect() / right_rect().")
        .def("rectify_cuda",
             [](cndcam::Rectifier& r, const PyCudaImage& left, const PyCudaImage& right) {
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = r.rectifyCuda(left.buffer, right.buffer);
                 }
                 if (!ok) rectifyFailed(r, true, left.buffer.empty() || right.buffer.empty());
             },
             py::arg("left"), py::arg("right"),
             "Rectify a pair already on the GPU (StereoFrame.cuda_left / cuda_right). Read the result with\n"
             "left_rect_cuda() / right_rect_cuda().")
        .def("rectify_cuda",
             [](cndcam::Rectifier& r, const py::array& left, const py::array& right) {
                 HostImage l = hostImage(left), rr = hostImage(right);
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = r.rectifyCuda(l.buffer, rr.buffer);
                 }
                 if (!ok) rectifyFailed(r, true, l.buffer.empty() || rr.buffer.empty());
             },
             py::arg("left"), py::arg("right"), "The same for a numpy pair, which is uploaded first.")
        .def("has_cuda_output", &cndcam::Rectifier::hasCudaOutput)
        .def(
            "left_rect_cuda",
            [](const cndcam::Rectifier& r) { return PyCudaImage{r.leftRectCuda(), nullptr}; },
            py::keep_alive<0, 1>(), "GPU view of the rectified left eye, valid until the next rectify call.")
        .def(
            "right_rect_cuda",
            [](const cndcam::Rectifier& r) { return PyCudaImage{r.rightRectCuda(), nullptr}; },
            py::keep_alive<0, 1>(), "GPU view of the rectified right eye, valid until the next rectify call.")
        .def("left_rect", [](const cndcam::Rectifier& r) { return copyImage(r.leftRect()); },
                               "The rectified left eye as a BGR numpy image (a copy).")
        .def("right_rect", [](const cndcam::Rectifier& r) { return copyImage(r.rightRect()); },
                               "The rectified right eye as a BGR numpy image (a copy).")
        .def("left_rectified_intrinsics", &cndcam::Rectifier::leftRectifiedIntrinsics)
        .def("right_rectified_intrinsics", &cndcam::Rectifier::rightRectifiedIntrinsics)
        .def("baseline", &cndcam::Rectifier::baseline, "Rectified baseline in metres.")
        .def("memory_usage", &cndcam::Rectifier::memoryUsage,
             "The maps and output slots this rectifier holds. Call it after the first frame.");
}

} // namespace cndcam_py
