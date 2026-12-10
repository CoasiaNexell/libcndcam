// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam_calcdepth: depth from a rectified stereo pair (cndcam/calc_depth_factory.hpp,
// icalc_depth.hpp, stereo_params.hpp, and the host-copy helpers of stereo_pipeline.hpp).
#include "cndcam_common.hpp"

#include <cndcam/calc_depth_factory.hpp>
#include <cndcam/icalc_depth.hpp>
#include <cndcam/stereo_params.hpp>
#include <cndcam/stereo_pipeline.hpp>

#include <opencv2/core.hpp>

#include <pybind11/stl.h>

#ifdef CNDCAM_PY_CUDA
#include <cuda_runtime_api.h>
#endif

#include <array>
#include <memory>
#include <string>

namespace py = pybind11;

namespace {

// A cv::Mat the SDK filled (Z16 or BGR8), as a numpy array.
py::object matToArray(const cv::Mat& mat) {
    cndcam::ImageBuffer view;
    view.data = mat.data;
    view.width = mat.cols;
    view.height = mat.rows;
    view.stride = static_cast<int>(mat.step);
    if (mat.type() == CV_16UC1) view.format = cndcam::PixelFormat::Z16;
    else if (mat.type() == CV_8UC3) view.format = cndcam::PixelFormat::BGR8;
    else if (mat.type() == CV_8UC1) view.format = cndcam::PixelFormat::GRAY8;
    else cndcam_py::raiseStatus(cndcam::Status::Error(cndcam::StatusCode::InternalError,
                                                      "unexpected image type from the SDK"));
    return cndcam_py::copyImage(view);
}

std::array<double, 3> triple(const double (&v)[3]) { return {v[0], v[1], v[2]}; }

} // namespace

namespace cndcam_py {

// What the stage and process calls say when they return false: C++ gives no reason, so say what can
// be told from outside, with the SDK's codes.
[[noreturn]] void failWith(cndcam::StatusCode code, const char* what, const std::string& why) {
    raiseStatus(cndcam::Status::Error(code, std::string(what) + ": " + why));
}

[[noreturn]] void pipelineFailed(const cndcam::StereoPipeline& p, int width, int height, bool empty_input,
                                 const char* what) {
    using cndcam::StatusCode;
    if (!p.isOpen()) failWith(StatusCode::InvalidParam, what, "the pipeline is not open");
    if (empty_input) failWith(StatusCode::InvalidParam, what, "an input image is empty");
    const auto& rp = p.rectifyParams();
    if (width != rp.left.width || height != rp.left.height)
        failWith(StatusCode::InvalidParam, what, "the pair's size must equal the calibration mode's size");
    failWith(StatusCode::BackendError, what, "the rectifier or the depth engine failed");
}

// A rectified pair handed from rectify_stage() to depth_stage().
struct PyRectifiedFrame {
    std::shared_ptr<cndcam::RectifiedFrame> native = std::make_shared<cndcam::RectifiedFrame>();
};

void bindStereoPipeline(py::module_& m) {
    using cndcam::StereoPipeline;

    py::class_<PyRectifiedFrame>(m, "RectifiedFrame",
                                 "One rectified pair, from StereoPipeline.rectify_stage() to depth_stage(). Give depth_stage()\n"
                                 "the frame from the rectify_stage() call before it, not an older one.")
        .def(py::init<>())
        .def("empty", [](const PyRectifiedFrame& f) { return f.native->empty(); })
        .def_property_readonly("cuda", [](const PyRectifiedFrame& f) { return f.native->cuda; },
                               "Which path rectify_stage() took. On the device path the host images are None.")
        .def_property_readonly("left", [](const PyRectifiedFrame& f) { return copyImage(f.native->left); })
        .def_property_readonly("right", [](const PyRectifiedFrame& f) { return copyImage(f.native->right); })
        .def_property_readonly("cuda_left",
                               [](const PyRectifiedFrame& f) { return PyCudaImage{f.native->cuda_left, f.native->cuda_lease}; })
        .def_property_readonly("cuda_right",
                               [](const PyRectifiedFrame& f) { return PyCudaImage{f.native->cuda_right, f.native->cuda_lease}; })
        .def_property_readonly("flipped", [](const PyRectifiedFrame& f) { return f.native->flipped; })
        .def_property_readonly("started_ns", [](const PyRectifiedFrame& f) { return f.native->started_ns; })
        .def_property_readonly("rectified_ns", [](const PyRectifiedFrame& f) { return f.native->rectified_ns; });

    py::class_<StereoPipeline> pipeline(m, "StereoPipeline",
                                        "Stereo capture, rectification and software depth in one object, producing the same Frame as a\n"
                                        "hardware depth camera.");
    py::enum_<StereoPipeline::ReferenceView>(pipeline, "ReferenceView")
        .value("Left", StereoPipeline::ReferenceView::Left)
        .value("Right", StereoPipeline::ReferenceView::Right);

    pipeline
        .def(py::init<>())
        .def("open_with_status",
             [](StereoPipeline& p, const cndcam::StereoRectifyParams& rectify_params,
                const cndcam::StereoParams& depth_params, const std::string& depth_backend) {
                 // C++ takes a unique_ptr<ICalcDepth> from createCalcDepth(); Python has no way to give up
                 // an object's ownership, so the pipeline makes the engine from its name.
                 auto engine = cndcam::createCalcDepth(depth_backend);
                 if (!engine)
                     raiseStatus(cndcam::Status::Error(cndcam::StatusCode::NotSupported,
                                                       "unknown or unavailable calc-depth backend '" + depth_backend + "'"));
                 cndcam::Status s;
                 {
                     py::gil_scoped_release release;   // Loading an engine takes a while.
                     s = p.openWithStatus(rectify_params, depth_params, std::move(engine));
                 }
                 if (!s.ok()) raiseStatus(s);
             },
             py::arg("rectify_params"), py::arg("depth_params"), py::arg("depth_backend") = "sgbm",
             "Open the rectifier and the depth engine. depth_backend names the engine, as create_calc_depth() does:\n"
             "\"sgbm\" or \"nsdnet\". Raises cndcam.Error.")
        .def("close", &StereoPipeline::close)
        .def("is_open", &StereoPipeline::isOpen)
        .def("set_source", &StereoPipeline::setSource, py::arg("source"),
             "The StereoCamera that grab_with_status() reads from.")
        .def("source", &StereoPipeline::source, "The camera set by set_source(), or None.")
        .def("set_reference_view", &StereoPipeline::setReferenceView, py::arg("view"))
        .def("reference_view", &StereoPipeline::referenceView)
        .def("set_skip_rectification", &StereoPipeline::setSkipRectification, py::arg("enabled"),
             "Feed the source's pixels straight to the depth engine (for replay of rectified images).")
        .def("set_rectify_correction",
             [](StereoPipeline& p, const cndcam::RectifyCorrection& correction) {
                 if (!p.setRectifyCorrection(correction))
                     raiseStatus(cndcam::Status::Error(cndcam::StatusCode::InvalidParam,
                                                       "the pipeline is not open, or the corrected parameters cannot be used"));
             },
             py::arg("correction"),
             "Re-align the right eye's rectification while streaming. Live only: nothing is written. An identity\n"
             "correction restores the parameters as opened. Raises cndcam.Error.")
        .def("rectify_correction", &StereoPipeline::rectifyCorrection)
        .def("rectify_params", [](const StereoPipeline& p) { return p.rectifyParams(); },
             "The parameters as open_with_status() was given them, before any runtime correction.")
        .def("grab_with_status",
             [](StereoPipeline& p) {
                 cndcam::Frame out;
                 cndcam::Status s;
                 {
                     py::gil_scoped_release release;   // Waits for the camera's next pair.
                     s = p.grabWithStatus(out);
                 }
                 if (!s.ok()) raiseStatus(s);
                 return makeFrame(out);
             },
             "Grab a pair from the source, rectify it, and compute its depth. Raises cndcam.Error.")
        .def("process",
             [](StereoPipeline& p, const PyStereoFrame& stereo) {
                 cndcam::Frame out;
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = p.process(*stereo.native, out);
                 }
                 if (!ok)
                     pipelineFailed(p, stereo.native->left.width, stereo.native->left.height,
                                    stereo.native->left.empty() && stereo.native->cuda_left.empty(), "Processing failed");
                 return makeFrame(out);
             },
             py::arg("stereo"), "Rectify and compute the depth of a StereoFrame. Raises cndcam.Error.")
        .def("process",
             [](StereoPipeline& p, const py::array& left, const py::array& right) {
                 HostImage l = hostImage(left), r = hostImage(right);
                 cndcam::Frame out;
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = p.process(l.buffer, r.buffer, out);
                 }
                 if (!ok) pipelineFailed(p, l.buffer.width, l.buffer.height, l.buffer.empty() || r.buffer.empty(), "Processing failed");
                 return makeFrame(out);
             },
             py::arg("left"), py::arg("right"), "The same for a BGR numpy pair.")
        .def("rectify_stage",
             [](StereoPipeline& p, const PyStereoFrame& stereo) {
                 PyRectifiedFrame out;
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = p.rectifyStage(*stereo.native, *out.native);
                 }
                 if (!ok)
                     pipelineFailed(p, stereo.native->left.width, stereo.native->left.height,
                                    stereo.native->left.empty() && stereo.native->cuda_left.empty(), "Rectification failed");
                 return out;
             },
             py::arg("stereo"), "The first half of process(): rectify a StereoFrame. Raises cndcam.Error.")
        .def("rectify_stage",
             [](StereoPipeline& p, const py::array& left, const py::array& right) {
                 HostImage l = hostImage(left), r = hostImage(right);
                 PyRectifiedFrame out;
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = p.rectifyStage(l.buffer, r.buffer, *out.native);
                 }
                 if (!ok) pipelineFailed(p, l.buffer.width, l.buffer.height, l.buffer.empty() || r.buffer.empty(), "Rectification failed");
                 return out;
             },
             py::arg("left"), py::arg("right"), "The same for a BGR numpy pair.")
        .def("depth_stage",
             [](StereoPipeline& p, const PyRectifiedFrame& rectified) {
                 cndcam::Frame out;
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = p.depthStage(*rectified.native, out);
                 }
                 if (!ok)
                     pipelineFailed(p, rectified.native->left.width, rectified.native->left.height,
                                    rectified.native->empty(), "Depth computation failed");
                 return makeFrame(out);
             },
             py::arg("rectified"), "The second half of process(): the depth of a rectified pair. Raises cndcam.Error.")
        .def("prefers_cuda_input", &StereoPipeline::prefersCudaInput, py::arg("width"), py::arg("height"),
             "Whether a pair of this size would be consumed on the device.")
        .def("preferred_input_format", &StereoPipeline::preferredInputFormat)
        .def("intrinsics", &StereoPipeline::intrinsics)
        .def("baseline", &StereoPipeline::baseline)
        .def("set_filter_params", &StereoPipeline::setFilterParams, py::arg("params"),
             "Change the disparity filters while running, without reopening.")
        .def("memory_usage", &StereoPipeline::memoryUsage,
             "The rectifier's buffers, then the depth engine's. Call it after the first frame.")
        .def("__enter__", [](StereoPipeline& p) -> StereoPipeline& { return p; })
        .def("__exit__", [](StereoPipeline& p, py::args) { p.close(); })
        .def_static(
            "copy_depth_to_host",
            [](const PyFrame& frame) {
                cv::Mat out;
                bool ok;
                {
                    py::gil_scoped_release release;
                    ok = StereoPipeline::copyDepthToHost(*frame.native, out);
                }
                if (!ok)
                    raiseStatus(cndcam::Status::Error(cndcam::StatusCode::InvalidParam,
                                                      "the frame has no depth that can be copied to the host"));
                return matToArray(out);
            },
            py::arg("frame"),
            "The frame's Z16 depth (millimetres here; 0 is invalid) as a (h, w) uint16 numpy array.")
        .def_static(
            "copy_color_to_host",
            [](const PyFrame& frame) {
                cv::Mat out;
                bool ok;
                {
                    py::gil_scoped_release release;
                    ok = StereoPipeline::copyColorToHost(*frame.native, out);
                }
                if (!ok)
                    raiseStatus(cndcam::Status::Error(cndcam::StatusCode::InvalidParam,
                                                      "the frame has no colour image that can be copied to the host"));
                return matToArray(out);
            },
            py::arg("frame"),
            "The frame's colour image (cuda_color or color) as a (h, w, 3) BGR uint8 numpy array.");
}

void bindCalcdepth(py::module_& m) {
    py::class_<cndcam::StereoParams>(m, "StereoParams",
                                     "Settings for CalcDepth.open_engine(). The NSDNet fields (model_*) apply to the \"nsdnet\"\n"
                                     "backend, the SGBM fields to \"sgbm\"; a backend ignores the other's.")
        .def(py::init<>())
        .def_readwrite("width", &cndcam::StereoParams::width)
        .def_readwrite("height", &cndcam::StereoParams::height)
        .def_readwrite("fps", &cndcam::StereoParams::fps)
        .def_readwrite("left_intrinsics", &cndcam::StereoParams::left_intrinsics)
        .def_readwrite("right_intrinsics", &cndcam::StereoParams::right_intrinsics)
        .def_readwrite("baseline_m", &cndcam::StereoParams::baseline_m)
        .def_readwrite("min_disparity", &cndcam::StereoParams::min_disparity)
        .def_readwrite("num_disparities", &cndcam::StereoParams::num_disparities)
        .def_readwrite("block_size", &cndcam::StereoParams::block_size)
        .def_readwrite("sgbm_mode", &cndcam::StereoParams::sgbm_mode)
        .def_readwrite("downscale", &cndcam::StereoParams::downscale)
        .def_readwrite("uniqueness_ratio", &cndcam::StereoParams::uniqueness_ratio)
        .def_readwrite("speckle_window_size", &cndcam::StereoParams::speckle_window_size)
        .def_readwrite("speckle_range", &cndcam::StereoParams::speckle_range)
        .def_readwrite("disp12_max_diff", &cndcam::StereoParams::disp12_max_diff)
        .def_readwrite("pre_filter_cap", &cndcam::StereoParams::pre_filter_cap)
        .def_readwrite("disp_filter", &cndcam::StereoParams::disp_filter)
        .def_readwrite("wls_lambda", &cndcam::StereoParams::wls_lambda)
        .def_readwrite("wls_sigma", &cndcam::StereoParams::wls_sigma)
        .def_readwrite("conf_threshold", &cndcam::StereoParams::conf_threshold)
        .def_readwrite("sgbm_cuda_p1", &cndcam::StereoParams::sgbm_cuda_p1)
        .def_readwrite("sgbm_cuda_p2", &cndcam::StereoParams::sgbm_cuda_p2)
        .def_readwrite("crop", &cndcam::StereoParams::crop)
        .def_readwrite("stage_timing", &cndcam::StereoParams::stage_timing)
        .def_readwrite("model_path", &cndcam::StereoParams::model_path)
        .def_readwrite("model_input_bin", &cndcam::StereoParams::model_input_bin)
        .def_readwrite("model_disparity_output", &cndcam::StereoParams::model_disparity_output)
        .def_readwrite("model_input_rgb", &cndcam::StereoParams::model_input_rgb)
        .def_readwrite("model_letterbox", &cndcam::StereoParams::model_letterbox)
        .def_readwrite("model_mean_std_en", &cndcam::StereoParams::model_mean_std_en)
        .def_property(
            "model_mean", [](const cndcam::StereoParams& p) { return triple(p.model_mean); },
            [](cndcam::StereoParams& p, const std::array<double, 3>& v) {
                for (int c = 0; c < 3; ++c) p.model_mean[c] = v[c];
            },
            "Per-channel mean in model channel order (three numbers).")
        .def_property(
            "model_std", [](const cndcam::StereoParams& p) { return triple(p.model_std); },
            [](cndcam::StereoParams& p, const std::array<double, 3>& v) {
                for (int c = 0; c < 3; ++c) p.model_std[c] = v[c];
            },
            "Per-channel standard deviation in model channel order (three numbers).")
        .def_readwrite("output_width", &cndcam::StereoParams::output_width)
        .def_readwrite("output_height", &cndcam::StereoParams::output_height)
        .def_readwrite("model_cuda_disparity_output", &cndcam::StereoParams::model_cuda_disparity_output);

    py::class_<cndcam::ICalcDepth>(m, "CalcDepth", "Depth computation from a rectified left/right pair.")
        .def("open_engine",
             [](cndcam::ICalcDepth& depth, const cndcam::StereoParams& params) {
                 cndcam::Status s;
                 {
                     py::gil_scoped_release release;   // Loading a TensorRT engine takes a while.
                     s = depth.openEngine(params);
                 }
                 if (!s.ok()) raiseStatus(s);
             },
             py::arg("params"), "Load the backend (and its model). Raises cndcam.Error.")
        .def("close", &cndcam::ICalcDepth::close)
        .def("is_open", &cndcam::ICalcDepth::isOpen)
        .def("calc_frame",
             [](cndcam::ICalcDepth& depth, const py::array& left, const py::array& right) {
                 HostImage l = hostImage(left), r = hostImage(right);
                 cndcam::Frame out;
                 cndcam::Status s;
                 {
                     py::gil_scoped_release release;
                     s = depth.calcFrame(l.buffer, r.buffer, out);
                 }
                 if (!s.ok()) raiseStatus(s);
                 return makeFrame(out);
             },
             py::arg("left"), py::arg("right"),
             "Depth of a rectified pair given as BGR numpy images (h, w, 3) uint8. Raises cndcam.Error.")
        .def("calc_cuda_frame",
             [](cndcam::ICalcDepth& depth, const PyCudaImage& left, const PyCudaImage& right) {
                 cndcam::Frame out;
                 cndcam::Status s;
                 {
                     py::gil_scoped_release release;
                     s = depth.calcCudaFrame(left.buffer, right.buffer, out);
                 }
                 if (!s.ok()) raiseStatus(s);
                 return makeFrame(out);
             },
             py::arg("left"), py::arg("right"),
             "Depth of a rectified pair already on the GPU (Rectifier.left_rect_cuda() / right_rect_cuda()).\n"
             "The result's depth is on the GPU too: download it with StereoPipeline.copy_depth_to_host.")
        .def("supports_cuda_input", &cndcam::ICalcDepth::supportsCudaInput)
        .def("device_output_for_host_input", &cndcam::ICalcDepth::deviceOutputForHostInput,
             "Whether StereoPipeline moves a host input pair to the GPU for this engine (device output only).")
        .def("intrinsics", &cndcam::ICalcDepth::intrinsics,
             "The intrinsics of the depth result (size after output_width/output_height).")
        .def("set_filter_params", &cndcam::ICalcDepth::setFilterParams, py::arg("params"),
             "Change the disparity filters while running, without reopening.")
        .def("preferred_input_format", &cndcam::ICalcDepth::preferredInputFormat,
             "The format the engine uses. A hint: every engine accepts BGR8.")
        .def("memory_usage", &cndcam::ICalcDepth::memoryUsage, "What the engine has allocated, host and device.");

    m.def("create_calc_depth",
          [](const std::string& backend) {
              auto depth = cndcam::createCalcDepth(backend);
              if (!depth)
                  raiseStatus(cndcam::Status::Error(cndcam::StatusCode::NotSupported,
                                                    "unknown or unavailable calc-depth backend '" + backend + "'"));
              return depth;
          },
          py::arg("backend") = "sgbm",
          "Create a depth backend: \"sgbm\" (OpenCV), or \"nsdnet\" (TensorRT, Jetson builds with CUDA).");

    m.def("sgbm_cuda_available", &cndcam::sgbmCudaAvailable,
          "Whether the \"sgbm\" backend computes on CUDA in this build (for information).");

    m.def("cuda_synchronize",
          [] {
#ifdef CNDCAM_PY_CUDA
              py::gil_scoped_release release;
              const cudaError_t error = cudaDeviceSynchronize();
              if (error != cudaSuccess)
                  raiseStatus(cndcam::Status::Error(cndcam::StatusCode::BackendError,
                                                    std::string("cudaDeviceSynchronize: ") + cudaGetErrorString(error)));
#else
              raiseStatus(cndcam::Status::Error(cndcam::StatusCode::NotSupported,
                                                "this module was built without CUDA"));
#endif
          },
          "Wait for all GPU work to finish. calc_cuda_frame() leaves work in flight: call this before timing it\n"
          "or before the camera reuses its buffers. Raises cndcam.Error without a CUDA build.");

    bindStereoPipeline(m);
}

} // namespace cndcam_py
