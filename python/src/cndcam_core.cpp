// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam_core: the types every other library passes around (cndcam/types.hpp, image_buffer.hpp,
// stereo_calibration.hpp). core has no functions of its own to call, so this only registers them.
#include "cndcam_common.hpp"

#include <cndcam/stereo_calibration.hpp>

#include <pybind11/stl.h>

#include <array>
#include <string>
#include <vector>

namespace py = pybind11;

namespace cndcam_py {

namespace {

// A C array member as a Python list. Python has no fixed-size array member: the C++ `double R[9]`
// is a list of nine numbers.
template <size_t N, class T> std::array<T, N> toArray(const T (&v)[N]) {
    std::array<T, N> out;
    for (size_t i = 0; i < N; ++i) out[i] = v[i];
    return out;
}
template <size_t N, class T> void fromArray(T (&dst)[N], const std::array<T, N>& v) {
    for (size_t i = 0; i < N; ++i) dst[i] = v[i];
}

} // namespace

void bindCore(py::module_& m) {
    using cndcam::PixelFormat;
    py::enum_<PixelFormat>(m, "PixelFormat")
        .value("Unknown", PixelFormat::Unknown)
        .value("BGR8", PixelFormat::BGR8)
        .value("RGB8", PixelFormat::RGB8)
        .value("YUYV", PixelFormat::YUYV)
        .value("NV12", PixelFormat::NV12)
        .value("GRAY8", PixelFormat::GRAY8)
        .value("Z16", PixelFormat::Z16)
        .value("DEPTH_F32", PixelFormat::DEPTH_F32)
        .value("BAYER_GRBG16", PixelFormat::BAYER_GRBG16)
        .value("BAYER_RGGB16", PixelFormat::BAYER_RGGB16)
        .value("BAYER_BGGR16", PixelFormat::BAYER_BGGR16)
        .value("BAYER_GBRG16", PixelFormat::BAYER_GBRG16)
        .value("DISPARITY_F32", PixelFormat::DISPARITY_F32);

    py::enum_<cndcam::DeviceFamily>(m, "DeviceFamily")
        .value("CND", cndcam::DeviceFamily::CND)
        .value("CNS", cndcam::DeviceFamily::CNS);
    py::enum_<cndcam::DeviceModel>(m, "DeviceModel")
        .value("CND100", cndcam::DeviceModel::CND100)
        .value("CND110", cndcam::DeviceModel::CND110)
        .value("CNS100", cndcam::DeviceModel::CNS100)
        .value("CNS101", cndcam::DeviceModel::CNS101);
    // C++ `None` is a Python keyword: PEP 8 puts a trailing underscore on such a name.
    py::enum_<cndcam::DistortionModel>(m, "DistortionModel")
        .value("None_", cndcam::DistortionModel::None)
        .value("PlumbBob", cndcam::DistortionModel::PlumbBob)
        .value("RationalPolynomial", cndcam::DistortionModel::RationalPolynomial)
        .value("Equidistant", cndcam::DistortionModel::Equidistant);
    py::enum_<cndcam::CalibrationSource>(m, "CalibrationSource")
        .value("Unknown", cndcam::CalibrationSource::Unknown)
        .value("Estimated", cndcam::CalibrationSource::Estimated)
        .value("HostFile", cndcam::CalibrationSource::HostFile)
        .value("DeviceFlash", cndcam::CalibrationSource::DeviceFlash)
        .value("DeviceEeprom", cndcam::CalibrationSource::DeviceEeprom);
    py::enum_<cndcam::DepthComputeDevice>(m, "DepthComputeDevice")
        .value("Unknown", cndcam::DepthComputeDevice::Unknown)
        .value("Cpu", cndcam::DepthComputeDevice::Cpu)
        .value("Cuda", cndcam::DepthComputeDevice::Cuda);

    py::class_<cndcam::CameraIntrinsics>(m, "CameraIntrinsics", "Pinhole model of one eye, as the rectifier reports it.")
        .def(py::init<>())
        .def_readwrite("width", &cndcam::CameraIntrinsics::width)
        .def_readwrite("height", &cndcam::CameraIntrinsics::height)
        .def_readwrite("fx", &cndcam::CameraIntrinsics::fx)
        .def_readwrite("fy", &cndcam::CameraIntrinsics::fy)
        .def_readwrite("cx", &cndcam::CameraIntrinsics::cx)
        .def_readwrite("cy", &cndcam::CameraIntrinsics::cy)
        .def_property(
            "dist", [](const cndcam::CameraIntrinsics& c) { return toArray(c.dist); },
            [](cndcam::CameraIntrinsics& c, const std::array<double, 8>& v) { fromArray(c.dist, v); },
            "Distortion coefficients (eight numbers; num_dist of them are used).")
        .def_readwrite("num_dist", &cndcam::CameraIntrinsics::num_dist);

    py::class_<cndcam::Intrinsics>(m, "Intrinsics")
        .def(py::init<>())
        .def(py::init([](const cndcam::CameraIntrinsics& src) {
                 cndcam::Intrinsics dst;
                 dst.width = src.width;
                 dst.height = src.height;
                 dst.fx = src.fx;
                 dst.fy = src.fy;
                 dst.cx = src.cx;
                 dst.cy = src.cy;
                 return dst;
             }),
             py::arg("camera_intrinsics"), "Take the size and pinhole values of a CameraIntrinsics.")
        .def_readwrite("width", &cndcam::Intrinsics::width)
        .def_readwrite("height", &cndcam::Intrinsics::height)
        .def_readwrite("fx", &cndcam::Intrinsics::fx)
        .def_readwrite("fy", &cndcam::Intrinsics::fy)
        .def_readwrite("cx", &cndcam::Intrinsics::cx)
        .def_readwrite("cy", &cndcam::Intrinsics::cy)
        .def_readwrite("depth_scale", &cndcam::Intrinsics::depth_scale)
        .def_readwrite("distortion_model", &cndcam::Intrinsics::distortion_model)
        .def_property(
            "distortion", [](const cndcam::Intrinsics& i) { return toArray(i.distortion); },
            [](cndcam::Intrinsics& i, const std::array<double, 5>& v) { fromArray(i.distortion, v); },
            "k1, k2, p1, p2, k3.")
        .def_readwrite("calibration_source", &cndcam::Intrinsics::calibration_source);
    // A CameraIntrinsics (rectifier) can be assigned where an Intrinsics (depth engine) is wanted.
    py::implicitly_convertible<cndcam::CameraIntrinsics, cndcam::Intrinsics>();

    py::class_<cndcam::StereoIntrinsics>(m, "StereoIntrinsics")
        .def_readonly("left", &cndcam::StereoIntrinsics::left)
        .def_readonly("right", &cndcam::StereoIntrinsics::right)
        .def_readonly("baseline_m", &cndcam::StereoIntrinsics::baseline_m)
        .def_readonly("calibration_source", &cndcam::StereoIntrinsics::calibration_source);

    py::class_<cndcam::OpenParams>(m, "OpenParams", "How to open a depth camera (DepthCamera.open_device).")
        .def(py::init<>())
        .def_readwrite("model", &cndcam::OpenParams::model)
        .def_readwrite("width", &cndcam::OpenParams::width)
        .def_readwrite("height", &cndcam::OpenParams::height)
        .def_readwrite("fps", &cndcam::OpenParams::fps)
        .def_readwrite("serial", &cndcam::OpenParams::serial)
        .def_readwrite("align_to_color", &cndcam::OpenParams::align_to_color);

    py::class_<cndcam::AeDiagnostics>(m, "AeDiagnostics", "The auto exposure loop as of one frame.")
        .def_readonly("active", &cndcam::AeDiagnostics::active)
        .def_readonly("state", &cndcam::AeDiagnostics::state)
        .def_readonly("metered", &cndcam::AeDiagnostics::metered)
        .def_readonly("committed", &cndcam::AeDiagnostics::committed)
        .def_readonly("at_limit", &cndcam::AeDiagnostics::at_limit)
        .def_readonly("exposure_us", &cndcam::AeDiagnostics::exposure_us)
        .def_readonly("exposure_min_us", &cndcam::AeDiagnostics::exposure_min_us)
        .def_readonly("exposure_max_us", &cndcam::AeDiagnostics::exposure_max_us)
        .def_readonly("gain_x", &cndcam::AeDiagnostics::gain_x)
        .def_readonly("gain_max_x", &cndcam::AeDiagnostics::gain_max_x)
        .def_readonly("write_failures", &cndcam::AeDiagnostics::write_failures)
        .def_readonly("scene_log2", &cndcam::AeDiagnostics::scene_log2)
        .def_readonly("target_log2", &cndcam::AeDiagnostics::target_log2)
        .def_readonly("error_stops", &cndcam::AeDiagnostics::error_stops)
        .def_readonly("worst_saturation", &cndcam::AeDiagnostics::worst_saturation)
        .def_readonly("frames_dropped", &cndcam::AeDiagnostics::frames_dropped);

    py::class_<cndcam::StereoCaptureMeta>(m, "StereoCaptureMeta", "Per-sensor capture metadata of a stereo pair.")
        .def_readonly("valid", &cndcam::StereoCaptureMeta::valid)
        .def_readonly("left_timestamp_ns", &cndcam::StereoCaptureMeta::left_timestamp_ns)
        .def_readonly("right_timestamp_ns", &cndcam::StereoCaptureMeta::right_timestamp_ns)
        .def_readonly("left_sequence", &cndcam::StereoCaptureMeta::left_sequence)
        .def_readonly("right_sequence", &cndcam::StereoCaptureMeta::right_sequence)
        .def_readonly("pair_delta_ns", &cndcam::StereoCaptureMeta::pair_delta_ns)
        .def_readonly("isp_config_id", &cndcam::StereoCaptureMeta::isp_config_id)
        .def_readonly("left_wait_started_ns", &cndcam::StereoCaptureMeta::left_wait_started_ns)
        .def_readonly("left_dequeued_ns", &cndcam::StereoCaptureMeta::left_dequeued_ns)
        .def_readonly("left_uploaded_ns", &cndcam::StereoCaptureMeta::left_uploaded_ns)
        .def_readonly("left_processed_ns", &cndcam::StereoCaptureMeta::left_processed_ns)
        .def_readonly("left_downloaded_ns", &cndcam::StereoCaptureMeta::left_downloaded_ns)
        .def_readonly("right_wait_started_ns", &cndcam::StereoCaptureMeta::right_wait_started_ns)
        .def_readonly("right_dequeued_ns", &cndcam::StereoCaptureMeta::right_dequeued_ns)
        .def_readonly("right_uploaded_ns", &cndcam::StereoCaptureMeta::right_uploaded_ns)
        .def_readonly("right_processed_ns", &cndcam::StereoCaptureMeta::right_processed_ns)
        .def_readonly("right_downloaded_ns", &cndcam::StereoCaptureMeta::right_downloaded_ns)
        .def_readonly("ae_written_ns", &cndcam::StereoCaptureMeta::ae_written_ns)
        .def_readonly("sensor_gain_left", &cndcam::StereoCaptureMeta::sensor_gain_left)
        .def_readonly("sensor_gain_right", &cndcam::StereoCaptureMeta::sensor_gain_right)
        .def_readonly("sensor_gain_factor", &cndcam::StereoCaptureMeta::sensor_gain_factor)
        .def_readonly("ae", &cndcam::StereoCaptureMeta::ae);

    py::class_<PyCudaImage>(m, "CudaImage",
                            "A view of an image in GPU memory. It cannot be read from Python: pass it to the next\n"
                            "SDK call (Rectifier.rectify_cuda, CalcDepth.calc_cuda_frame) or download it with\n"
                            "StereoPipeline.copy_color_to_host / copy_depth_to_host.")
        .def_property_readonly("width", [](const PyCudaImage& i) { return i.buffer.width; })
        .def_property_readonly("height", [](const PyCudaImage& i) { return i.buffer.height; })
        .def_property_readonly("stride", [](const PyCudaImage& i) { return i.buffer.stride; })
        .def_property_readonly("format", [](const PyCudaImage& i) { return i.buffer.format; })
        .def_property_readonly("device_id", [](const PyCudaImage& i) { return i.buffer.device_id; })
        .def("empty", [](const PyCudaImage& i) { return i.buffer.empty(); })
        .def("__repr__", [](const PyCudaImage& i) {
            return "<cndcam.CudaImage " + std::to_string(i.buffer.width) + "x" + std::to_string(i.buffer.height) + ">";
        });

    py::class_<PyFrame>(m, "Frame",
                        "A colour/depth result. The numpy members are copies; the cuda_* members are views of GPU\n"
                        "memory that stay valid until the producer's next call.")
        .def(py::init<>())
        .def_readonly("color", &PyFrame::color)
        .def_readonly("color_right", &PyFrame::color_right)
        .def_readonly("depth", &PyFrame::depth)
        .def_readonly("confidence", &PyFrame::confidence)
        .def_readonly("disparity", &PyFrame::disparity, "float32 disparity in model output pixels, or None.")
        .def_property_readonly("timestamp_ns", [](const PyFrame& f) { return f.native->timestamp_ns; })
        .def_property_readonly("seq", [](const PyFrame& f) { return f.native->seq; })
        .def_property_readonly("intrinsics", [](const PyFrame& f) { return f.native->intrinsics; })
        .def_property_readonly("stereo_capture", [](const PyFrame& f) { return f.native->stereo_capture; })
        .def_property_readonly("pipeline_started_ns", [](const PyFrame& f) { return f.native->pipeline_started_ns; })
        .def_property_readonly("pipeline_rectified_ns", [](const PyFrame& f) { return f.native->pipeline_rectified_ns; })
        .def_property_readonly("pipeline_depth_ns", [](const PyFrame& f) { return f.native->pipeline_depth_ns; })
        .def_property_readonly("disparity_baseline_m", [](const PyFrame& f) { return f.native->disparity_baseline_m; })
        .def_property_readonly("depth_compute", [](const PyFrame& f) { return f.native->depth_compute; },
                               "Where a host stereo engine computed this frame's depth (DepthComputeDevice).")
        .def_property(
            "cuda_color",
            [](const PyFrame& f) { return PyCudaImage{f.native->cuda_color, f.native->holder}; },
            [](PyFrame& f, const PyCudaImage& image) {
                f.native->cuda_color = image.buffer;
                if (image.holder) f.native->holder = image.holder;
            })
        .def_property_readonly("cuda_color_right",
                               [](const PyFrame& f) { return PyCudaImage{f.native->cuda_color_right, f.native->holder}; })
        .def_property_readonly("cuda_depth",
                               [](const PyFrame& f) { return PyCudaImage{f.native->cuda_depth, f.native->holder}; })
        .def_property_readonly("cuda_disparity",
                               [](const PyFrame& f) { return PyCudaImage{f.native->cuda_disparity, f.native->holder}; },
                               "Device snapshot of the raw disparity (StereoParams.model_cuda_disparity_output).");

    // --- calibration model (read only; made by cndcam.load_stereo_calibration_yaml etc.) ---
    py::class_<cndcam::CalibrationIdentity>(m, "CalibrationIdentity", "Who a calibration belongs to and how it was obtained.")
        .def_readonly("format_version", &cndcam::CalibrationIdentity::format_version)
        .def_readonly("serial_num", &cndcam::CalibrationIdentity::serial_num)
        .def_readonly("stereo_model", &cndcam::CalibrationIdentity::stereo_model)
        .def_readonly("calibrated_at", &cndcam::CalibrationIdentity::calibrated_at)
        .def_readonly("source", &cndcam::CalibrationIdentity::source);

    py::class_<cndcam::CalibrationQuality>(m, "CalibrationQuality", "About the solve itself. -1 means not measured.")
        .def_readonly("num_views", &cndcam::CalibrationQuality::num_views)
        .def_readonly("rms_stereo", &cndcam::CalibrationQuality::rms_stereo)
        .def_readonly("z_min_m", &cndcam::CalibrationQuality::z_min_m)
        .def_readonly("z_max_m", &cndcam::CalibrationQuality::z_max_m)
        .def_readonly("dist_ratio_z", &cndcam::CalibrationQuality::dist_ratio_z)
        .def_readonly("z_log_ks", &cndcam::CalibrationQuality::z_log_ks)
        .def_readonly("z_band_min", &cndcam::CalibrationQuality::z_band_min)
        .def_readonly("z_bands", &cndcam::CalibrationQuality::z_bands)
        .def_readonly("present", &cndcam::CalibrationQuality::present);

    // C++ `pass` is a Python keyword: `pass_`.
    py::class_<cndcam::CalibrationModeQc>(m, "CalibrationModeQc", "What the QC measured for one mode. -1 means not measured.")
        .def_readonly("present", &cndcam::CalibrationModeQc::present)
        .def_readonly("pass_", &cndcam::CalibrationModeQc::pass)
        .def_readonly("failed", &cndcam::CalibrationModeQc::failed)
        .def_readonly("views", &cndcam::CalibrationModeQc::views)
        .def_property_readonly("rms", [](const cndcam::CalibrationModeQc& q) { return toArray(q.rms); })
        .def_property_readonly("epipolar_dy", [](const cndcam::CalibrationModeQc& q) { return toArray(q.epipolar_dy); })
        .def_property_readonly("epipolar_edge", [](const cndcam::CalibrationModeQc& q) { return toArray(q.epipolar_edge); })
        .def_readonly("depth_error_max_pct", &cndcam::CalibrationModeQc::depth_error_max_pct)
        .def_property_readonly("coverage", [](const cndcam::CalibrationModeQc& q) { return toArray(q.coverage); })
        .def_readonly("pose_diversity_deg", &cndcam::CalibrationModeQc::pose_diversity_deg)
        .def_property_readonly("src_lost_pct", [](const cndcam::CalibrationModeQc& q) { return toArray(q.src_lost_pct); });

    py::class_<cndcam::CalibrationMode>(m, "CalibrationMode")
        .def_readonly("sensor_mode", &cndcam::CalibrationMode::sensor_mode)
        .def_property_readonly("read", [](const cndcam::CalibrationMode& c) { return toArray(c.read); },
                               "The window the sensor delivers: x, y, width, height in sensor pixels.")
        .def_readonly("rect_width", &cndcam::CalibrationMode::rect_width)
        .def_readonly("rect_height", &cndcam::CalibrationMode::rect_height)
        .def_readonly("rect_f", &cndcam::CalibrationMode::rect_f)
        .def_readonly("rect_cx", &cndcam::CalibrationMode::rect_cx)
        .def_readonly("rect_cy", &cndcam::CalibrationMode::rect_cy)
        .def_readonly("qc", &cndcam::CalibrationMode::qc);

    py::class_<cndcam::RectifyCorrection>(m, "RectifyCorrection", "A small correction to the right eye's rectification.")
        .def(py::init<>())
        .def_readwrite("pitch_rad", &cndcam::RectifyCorrection::pitch_rad)
        .def_readwrite("roll_rad", &cndcam::RectifyCorrection::roll_rad)
        .def_readwrite("vscale", &cndcam::RectifyCorrection::vscale)
        .def("is_identity", &cndcam::RectifyCorrection::isIdentity);

    py::class_<cndcam::MemoryItem>(m, "MemoryItem", "One entry of a memory report (memory_usage()).")
        .def_readonly("name", &cndcam::MemoryItem::name)
        .def_readonly("bytes", &cndcam::MemoryItem::bytes)
        .def_readonly("count", &cndcam::MemoryItem::count)
        .def_readonly("host", &cndcam::MemoryItem::host);

    py::class_<cndcam::CalibrationCorrection>(m, "CalibrationCorrection", "A correction stored with a calibration, and what measured it.")
        .def_readonly("present", &cndcam::CalibrationCorrection::present)
        .def_readonly("value", &cndcam::CalibrationCorrection::value)
        .def_readonly("measured_at", &cndcam::CalibrationCorrection::measured_at)
        .def_readonly("method", &cndcam::CalibrationCorrection::method)
        .def_readonly("samples", &cndcam::CalibrationCorrection::samples)
        .def_readonly("dy_rms_before", &cndcam::CalibrationCorrection::dy_rms_before)
        .def_readonly("dy_rms_after", &cndcam::CalibrationCorrection::dy_rms_after)
        .def_readonly("dy_median_before", &cndcam::CalibrationCorrection::dy_median_before)
        .def_readonly("dy_median_after", &cndcam::CalibrationCorrection::dy_median_after)
        .def_readonly("dy_p95_before", &cndcam::CalibrationCorrection::dy_p95_before)
        .def_readonly("dy_p95_after", &cndcam::CalibrationCorrection::dy_p95_after);

    py::class_<cndcam::StereoCalibration>(m, "StereoCalibration", "A stereo calibration: the file or EEPROM document, parsed.")
        .def(py::init<>())
        .def_readonly("identity", &cndcam::StereoCalibration::identity)
        .def_readonly("distortion_model", &cndcam::StereoCalibration::distortion_model)
        .def_readonly("sensor_width", &cndcam::StereoCalibration::sensor_width)
        .def_readonly("sensor_height", &cndcam::StereoCalibration::sensor_height)
        .def_property_readonly("solve_window", [](const cndcam::StereoCalibration& c) { return toArray(c.solve_window); })
        .def_readonly("left", &cndcam::StereoCalibration::left)
        .def_readonly("right", &cndcam::StereoCalibration::right)
        .def_property_readonly("R", [](const cndcam::StereoCalibration& c) { return toArray(c.R); })
        .def_property_readonly("T", [](const cndcam::StereoCalibration& c) { return toArray(c.T); })
        .def_readonly("baseline_m", &cndcam::StereoCalibration::baseline_m)
        .def_property_readonly("R1", [](const cndcam::StereoCalibration& c) { return toArray(c.R1); })
        .def_property_readonly("R2", [](const cndcam::StereoCalibration& c) { return toArray(c.R2); })
        .def_readonly("quality", &cndcam::StereoCalibration::quality)
        .def_readonly("qc_at", &cndcam::StereoCalibration::qc_at)
        .def_readonly("qc_tool", &cndcam::StereoCalibration::qc_tool)
        .def_readonly("modes", &cndcam::StereoCalibration::modes)
        .def_readonly("correction", &cndcam::StereoCalibration::correction);

    py::class_<cndcam::StereoRectifyParams>(m, "StereoRectifyParams",
                                            "Rectification parameters for one resolution, from select_stereo_rectify_params.")
        .def_readonly("left", &cndcam::StereoRectifyParams::left)
        .def_readonly("right", &cndcam::StereoRectifyParams::right)
        .def_readonly("baseline_m", &cndcam::StereoRectifyParams::baseline_m)
        .def_property_readonly("R", [](const cndcam::StereoRectifyParams& p) { return toArray(p.R); })
        .def_property_readonly("T", [](const cndcam::StereoRectifyParams& p) { return toArray(p.T); })
        .def_property_readonly("R1", [](const cndcam::StereoRectifyParams& p) { return toArray(p.R1); })
        .def_property_readonly("R2", [](const cndcam::StereoRectifyParams& p) { return toArray(p.R2); })
        .def_property_readonly("P1", [](const cndcam::StereoRectifyParams& p) { return toArray(p.P1); })
        .def_property_readonly("P2", [](const cndcam::StereoRectifyParams& p) { return toArray(p.P2); })
        .def_property_readonly("Q", [](const cndcam::StereoRectifyParams& p) { return toArray(p.Q); })
        .def_readonly("rect_width", &cndcam::StereoRectifyParams::rect_width)
        .def_readonly("rect_height", &cndcam::StereoRectifyParams::rect_height)
        .def_readonly("distortion_model", &cndcam::StereoRectifyParams::distortion_model)
        .def_readonly("identity", &cndcam::StereoRectifyParams::identity)
        .def_readonly("quality", &cndcam::StereoRectifyParams::quality)
        .def_readonly("qc", &cndcam::StereoRectifyParams::qc)
        .def_readonly("sensor_mode", &cndcam::StereoRectifyParams::sensor_mode)
        .def_property_readonly("read", [](const cndcam::StereoRectifyParams& p) { return toArray(p.read); })
        .def_readonly("correction", &cndcam::StereoRectifyParams::correction)
        .def("output_width", &cndcam::StereoRectifyParams::outputWidth)
        .def("output_height", &cndcam::StereoRectifyParams::outputHeight);
}

} // namespace cndcam_py
