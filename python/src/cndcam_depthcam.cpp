// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam_depthcam: opening a camera and grabbing frames (cndcam/factory.hpp, idepth_camera.hpp,
// istereo_raw_source.hpp).
#include "cndcam_common.hpp"

#include <cndcam/decorators/align_decorator.hpp>
#include <cndcam/depth_capabilities.hpp>
#include <cndcam/factory.hpp>
#include <cndcam/istereo_raw_source.hpp>
#include <cndcam/stereo_capabilities.hpp>
#include <cndcam/version.hpp>

#include <array>

#include <pybind11/stl.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace py = pybind11;

namespace cndcam_py {

void bindDepthcam(py::module_& m) {
    py::class_<cndcam::IDepthCamera, std::shared_ptr<cndcam::IDepthCamera>>(m, "DepthCamera")
        .def("open_device",
             [](cndcam::IDepthCamera& cam, const cndcam::OpenParams& params) {
                 cndcam::Status s;
                 {
                     py::gil_scoped_release release;
                     s = cam.openDevice(params);
                 }
                 if (!s.ok()) raiseStatus(s);
             },
             py::arg("params") = cndcam::OpenParams{},
             "Open the device and start streaming. params.serial picks the camera (empty: the first one).\n"
             "Raises cndcam.Error.")
        .def("grab_frame",
             [](cndcam::IDepthCamera& cam) {
                 cndcam::Frame frame;
                 cndcam::Status s;
                 {
                     py::gil_scoped_release release;   // Waits for the next frame.
                     s = cam.grabFrame(frame);
                 }
                 if (!s.ok()) raiseStatus(s);
                 return makeFrame(frame);
             },
             "Wait for the next frame. Raises cndcam.Error (StatusCode.Timeout for a dropped frame).")
        .def("close", &cndcam::IDepthCamera::close)
        .def("is_open", &cndcam::IDepthCamera::isOpen)
        .def("intrinsics", &cndcam::IDepthCamera::intrinsics)
        .def("__enter__", [](std::shared_ptr<cndcam::IDepthCamera> cam) { return cam; })
        .def("__exit__", [](cndcam::IDepthCamera& cam, py::args) { cam.close(); });

    // --- decorators/align_decorator.hpp ---
    py::class_<cndcam::AlignParams>(m, "AlignParams",
                                    "Where to put depth: the color camera's intrinsics and the depth-to-color extrinsics.")
        .def(py::init<>())
        .def_readwrite("color_intrinsics", &cndcam::AlignParams::color_intrinsics,
                       "Target intrinsics; a width of 0 or less turns alignment off.")
        .def_property(
            "R", [](const cndcam::AlignParams& p) { return std::array<double, 9>{p.R[0], p.R[1], p.R[2], p.R[3], p.R[4], p.R[5], p.R[6], p.R[7], p.R[8]}; },
            [](cndcam::AlignParams& p, const std::array<double, 9>& v) {
                for (size_t i = 0; i < 9; ++i) p.R[i] = v[i];
            },
            "Depth-to-color rotation, 9 values row-major.")
        .def_property(
            "t", [](const cndcam::AlignParams& p) { return std::array<double, 3>{p.t[0], p.t[1], p.t[2]}; },
            [](cndcam::AlignParams& p, const std::array<double, 3>& v) {
                for (size_t i = 0; i < 3; ++i) p.t[i] = v[i];
            },
            "Depth-to-color translation in meters.");
    py::class_<cndcam::AlignDecorator, cndcam::IDepthCamera, std::shared_ptr<cndcam::AlignDecorator>>(
        m, "AlignDecorator", "A DepthCamera whose depth is reprojected into the color camera's frame.")
        .def(py::init<std::shared_ptr<cndcam::IDepthCamera>, cndcam::AlignParams>(), py::arg("inner"),
             py::arg("params") = cndcam::AlignParams{});

    // --- version.hpp ---
    m.def("library_version", [] { return std::string(cndcam::libraryVersion()); },
          "The library actually loaded, as git describes it: \"0.9.0\", \"0.9.0+25.gc655689\", ...");
    m.def("library_release_version", [] { return std::string(cndcam::libraryReleaseVersion()); });
    m.def("library_commit", [] { return std::string(cndcam::libraryCommit()); });
    m.def("library_commit_date", [] { return std::string(cndcam::libraryCommitDate()); });
    m.def("library_build_type", [] { return std::string(cndcam::libraryBuildType()); });

    m.def("create_depth_camera",
          [](const std::string& backend) {
              auto cam = cndcam::createDepthCamera(backend);
              if (!cam)
                  raiseStatus(cndcam::Status::Error(cndcam::StatusCode::NotSupported,
                                                    "unknown or unavailable backend '" + backend + "'"));
              return cam;
          },
          py::arg("backend") = "cnd100",
          "Create a depth camera by name (\"cnd100\", \"cnd110\"; legacy \"cnd_usb\").");
    m.def("create_depth_camera",
          [](cndcam::DeviceModel model) {
              auto cam = cndcam::createDepthCamera(model);
              if (!cam) raiseStatus(cndcam::Status::Error(cndcam::StatusCode::NotSupported, "model not available"));
              return cam;
          },
          py::arg("model"), "Create a depth camera by product model.");
    m.def("create_depth_camera",
          [](cndcam::DeviceFamily family) {
              auto cam = cndcam::createDepthCamera(family);
              if (!cam) raiseStatus(cndcam::Status::Error(cndcam::StatusCode::NotSupported, "family not available"));
              return cam;
          },
          py::arg("family"), "Create a depth camera by product family.");

    // --- stereo pair sources (CNS) ---
    auto stereo_open_params = py::class_<cndcam::StereoOpenParams>(m, "StereoOpenParams",
                                         "How to open a stereo camera. Start from StereoCamera.default_open_params_for() and\n"
                                         "change what you mean to.")
        .def(py::init<>())
        .def_readwrite("model", &cndcam::StereoOpenParams::model)
        .def_readwrite("width", &cndcam::StereoOpenParams::width)
        .def_readwrite("height", &cndcam::StereoOpenParams::height)
        .def_readwrite("fps", &cndcam::StereoOpenParams::fps)
        .def_readwrite("left_serial", &cndcam::StereoOpenParams::left_serial)
        .def_readwrite("right_serial", &cndcam::StereoOpenParams::right_serial)
        .def_readwrite("swap_lr", &cndcam::StereoOpenParams::swap_lr)
        .def_readwrite("preferred_format", &cndcam::StereoOpenParams::preferred_format)
        .def_readwrite("sensor_mode", &cndcam::StereoOpenParams::sensor_mode)
        .def_readwrite("module_profile", &cndcam::StereoOpenParams::module_profile)
        .def_readwrite("white_balance_calibration", &cndcam::StereoOpenParams::white_balance_calibration)
        .def_readwrite("usage_profile", &cndcam::StereoOpenParams::usage_profile);
#if CNDCAM_WITH_SWISP
    // Only in an SDK built with the Nexell SW ISP (cndcam/build_config.hpp).
    stereo_open_params.def_readwrite("isp", &cndcam::StereoOpenParams::isp,
                       "The ISP's settings (cndcam.swisp.IspConfig): AE, AWB, colour matrix, tone, lens shading,\n"
                       "noise reduction, sharpening.");
#endif

    py::class_<PyStereoFrame>(m, "StereoFrame", "One synchronised left/right pair.")
        .def(py::init<>())
        .def_readonly("left", &PyStereoFrame::left)
        .def_readonly("right", &PyStereoFrame::right)
        .def_readonly("raw_left", &PyStereoFrame::raw_left)
        .def_readonly("raw_right", &PyStereoFrame::raw_right)
        .def_readonly("cuda_left", &PyStereoFrame::cuda_left)
        .def_readonly("cuda_right", &PyStereoFrame::cuda_right)
        .def_readonly("timestamp_ns", &PyStereoFrame::timestamp_ns)
        .def_readonly("seq", &PyStereoFrame::seq)
        .def_readonly("capture", &PyStereoFrame::capture)
        .def_readonly("intrinsics", &PyStereoFrame::intrinsics);

    py::class_<cndcam::IStereoRawSource, std::shared_ptr<cndcam::IStereoRawSource>>(m, "StereoCamera")
        .def("default_open_params", &cndcam::IStereoRawSource::defaultOpenParams,
             "This camera's defaults with the installed module profile (default_open_params_for() with no profile).")
        .def("default_open_params_for",
             [](const cndcam::IStereoRawSource& cam, const std::string& module_profile, const std::string& usage_profile) {
                 return cam.defaultOpenParamsFor(module_profile, usage_profile);
             },
             py::arg("module_profile") = "", py::arg("usage_profile") = "",
             "What this camera opens with when you have no preference. module_profile: empty, the one\n"
             "installed with the SW ISP (the released SW ISP takes no other). usage_profile: an installed\n"
             "usage or one in /var/lib/nexell_swisp/usage (empty: the module's).")
        .def("open_device",
             [](cndcam::IStereoRawSource& cam, const cndcam::StereoOpenParams& params) {
                 cndcam::Status s;
                 {
                     py::gil_scoped_release release;
                     s = cam.openDevice(params);
                 }
                 if (!s.ok()) raiseStatus(s);
             },
             py::arg("params"), "Open both eyes. Raises cndcam.Error.")
        .def("grab_frame",
             [](cndcam::IStereoRawSource& cam) {
                 auto native = std::make_shared<cndcam::StereoFrame>();
                 cndcam::Status s;
                 {
                     py::gil_scoped_release release;   // Waits for the next pair.
                     s = cam.grabFrame(*native);
                 }
                 if (!s.ok()) raiseStatus(s);
                 return makeStereoFrame(std::move(native));
             },
             "Wait for the next pair. Raises cndcam.Error.")
        .def("close", &cndcam::IStereoRawSource::close)
        .def("is_open", &cndcam::IStereoRawSource::isOpen)
        .def("intrinsics", &cndcam::IStereoRawSource::intrinsics)
        .def("__enter__", [](std::shared_ptr<cndcam::IStereoRawSource> cam) { return cam; })
        .def("__exit__", [](cndcam::IStereoRawSource& cam, py::args) { cam.close(); });

    m.def("create_stereo_camera",
          [](const std::string& backend) {
              auto cam = cndcam::createStereoRawSource(backend);
              if (!cam)
                  raiseStatus(cndcam::Status::Error(cndcam::StatusCode::NotSupported,
                                                    "unknown or unavailable backend '" + backend + "'"));
              return cam;
          },
          py::arg("backend") = "cns_gmsl",
          "Create a stereo pair source by name (\"cns_gmsl\" on a Jetson with a CNS camera).");
    m.def("create_stereo_camera",
          [](cndcam::DeviceModel model) {
              auto cam = cndcam::createStereoRawSource(model);
              if (!cam) raiseStatus(cndcam::Status::Error(cndcam::StatusCode::NotSupported, "model not available"));
              return cam;
          },
          py::arg("model"), "Create a stereo pair source by product model.");
    m.def("create_stereo_camera",
          [](cndcam::DeviceFamily family) {
              auto cam = cndcam::createStereoRawSource(family);
              if (!cam) raiseStatus(cndcam::Status::Error(cndcam::StatusCode::NotSupported, "family not available"));
              return cam;
          },
          py::arg("family"), "Create a stereo pair source by product family.");
}

} // namespace cndcam_py
