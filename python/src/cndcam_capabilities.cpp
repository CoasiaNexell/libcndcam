// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam_depthcam: the capability interfaces (cndcam/depth_capabilities.hpp, stereo_capabilities.hpp).
//
// C++ asks a camera for a capability with cam->as<IExposureControl>(), which is null when the camera
// has none. A template cannot be called from Python, so each capability gets a method of its own:
// camera.as_exposure_control() returns the capability, or None. The classes drop the leading I, as
// everywhere else (IDepthCamera is DepthCamera).
//
// Skipped on purpose: IDepthModeControl (the header marks it superseded by ICaptureModeControl) and
// IChipCorrectionStore (it writes the module's calibration flash).
//
// A call the camera refuses, which C++ reports as false, raises cndcam.Error; values C++ hands back
// through reference arguments are returned instead.
#include "cndcam_common.hpp"

#include <cndcam/depth_capabilities.hpp>
#include <cndcam/idepth_camera.hpp>
#include <cndcam/build_config.hpp>
#if CNDCAM_WITH_SWISP
#include <cndcam/isp_config.hpp>
#endif
#include <cndcam/istereo_raw_source.hpp>
#include <cndcam/stereo_capabilities.hpp>

#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace py = pybind11;

namespace {

[[noreturn]] void callFailed(const char* name) {
    cndcam_py::raiseStatus(cndcam::Status::Error(
        cndcam::StatusCode::BackendError,
        std::string(name) + " failed: the camera refused it, or does not implement it (C++ reports only false)"));
}

// The helpers below turn C++'s "bool, value through a reference" into "value, or an exception". The
// call runs without the GIL: it talks to the device.

// bool get(T&)
template <class Cap, class T>
auto readValue(const char* name, bool (Cap::*fn)(T&)) {
    return [name, fn](Cap& cap) {
        T value{};
        bool ok;
        {
            py::gil_scoped_release release;
            ok = (cap.*fn)(value);
        }
        if (!ok) callFailed(name);
        return value;
    };
}

// bool get(T&) const
template <class Cap, class T>
auto readValue(const char* name, bool (Cap::*fn)(T&) const) {
    return [name, fn](const Cap& cap) {
        T value{};
        bool ok;
        {
            py::gil_scoped_release release;
            ok = (cap.*fn)(value);
        }
        if (!ok) callFailed(name);
        return value;
    };
}

// bool get(int index, T&)
template <class Cap, class T>
auto readIndexed(const char* name, bool (Cap::*fn)(int, T&)) {
    return [name, fn](Cap& cap, int index) {
        T value{};
        bool ok;
        {
            py::gil_scoped_release release;
            ok = (cap.*fn)(index, value);
        }
        if (!ok) callFailed(name);
        return value;
    };
}

// bool get(int index, double& min, double& max) -> (min, max)
template <class Cap>
auto readRange(const char* name, bool (Cap::*fn)(int, double&, double&)) {
    return [name, fn](Cap& cap, int index) {
        std::pair<double, double> range{0.0, 0.0};
        bool ok;
        {
            py::gil_scoped_release release;
            ok = (cap.*fn)(index, range.first, range.second);
        }
        if (!ok) callFailed(name);
        return range;
    };
}

// bool set(A)
template <class Cap, class A>
auto writeValue(const char* name, bool (Cap::*fn)(A)) {
    return [name, fn](Cap& cap, A a) {
        bool ok;
        {
            py::gil_scoped_release release;
            ok = (cap.*fn)(a);
        }
        if (!ok) callFailed(name);
    };
}

// bool set(A, B)
template <class Cap, class A, class B>
auto writeValue(const char* name, bool (Cap::*fn)(A, B)) {
    return [name, fn](Cap& cap, A a, B b) {
        bool ok;
        {
            py::gil_scoped_release release;
            ok = (cap.*fn)(a, b);
        }
        if (!ok) callFailed(name);
    };
}

// What a camera hands back for as<Cap>(): the capability, owned by the camera, so the camera has to
// stay alive for as long as Python holds it (reference_internal).
template <class Cap, class Cam>
void defAs(py::class_<Cam, std::shared_ptr<Cam>>& cam, const char* name, const char* doc) {
    cam.def(name, [](Cam& c) { return c.template as<Cap>(); }, py::return_value_policy::reference_internal, doc);
}

std::string text(const char* chars, std::size_t size) {
    return std::string(chars, std::find(chars, chars + size, '\0'));
}

} // namespace

namespace cndcam_py {

// Registered after the cameras (bindDepthcam), whose classes get the as_*() methods.
void bindCapabilities(py::module_& m) {
    using namespace cndcam;

    // --- value types ---
    py::class_<ControlRange>(m, "ControlRange", "The range a control accepts.")
        .def_readonly("min", &ControlRange::min)
        .def_readonly("max", &ControlRange::max)
        .def_readonly("step", &ControlRange::step)
        .def_readonly("def_", &ControlRange::def, "The default (`def` is a Python keyword).");

    py::class_<CaptureModeInfo> mode(m, "CaptureModeInfo",
                                     "One capture mode a camera can run. The flags say what the mode produces: a mode\n"
                                     "can have no colour, carry both eyes in one frame, or deliver depth at another size.");
    py::enum_<CaptureModeInfo::Face>(mode, "Face", "Which interface delivers the mode.")
        .value("kDepthCamera", CaptureModeInfo::Face::kDepthCamera)
        .value("kStereoSource", CaptureModeInfo::Face::kStereoSource)
        .value("kBoth", CaptureModeInfo::Face::kBoth);
    mode.def_readonly("id", &CaptureModeInfo::id, "Pass to CaptureModeControl.set_capture_mode().")
        .def_property_readonly("description",
                               [](const CaptureModeInfo& i) { return text(i.description, sizeof i.description); })
        .def_readonly("has_colour", &CaptureModeInfo::has_colour)
        .def_readonly("has_depth", &CaptureModeInfo::has_depth)
        .def_readonly("colour_is_pair", &CaptureModeInfo::colour_is_pair)
        .def_readonly("rectified", &CaptureModeInfo::rectified)
        .def_readonly("interleaved", &CaptureModeInfo::interleaved)
        .def_readonly("needs_lookup_table", &CaptureModeInfo::needs_lookup_table)
        .def_readonly("colour_width", &CaptureModeInfo::colour_width)
        .def_readonly("colour_height", &CaptureModeInfo::colour_height)
        .def_readonly("depth_width", &CaptureModeInfo::depth_width)
        .def_readonly("depth_height", &CaptureModeInfo::depth_height)
        .def_readonly("fps", &CaptureModeInfo::fps)
        .def_readonly("face", &CaptureModeInfo::face);

    py::class_<SensorExposure>(m, "SensorExposure", "What one image sensor is running at.")
        .def_readonly("exposure_ms", &SensorExposure::exposure_ms)
        .def_readonly("analog_gain", &SensorExposure::analog_gain, "Multiples of x1.")
        .def_readonly("digital_gain", &SensorExposure::digital_gain, "Multiples of x1.");

    py::enum_<SparseParam>(m, "SparseParam", "The chip's sparse-depth parameters.")
        .value("kLrCheckDiff", SparseParam::kLrCheckDiff)
        .value("kSadThreshold", SparseParam::kSadThreshold)
        .value("kSadRatio", SparseParam::kSadRatio)
        .value("kTextureLimit", SparseParam::kTextureLimit)
        .value("kTexturePositiveGain", SparseParam::kTexturePositiveGain)
        .value("kTextureNegativeGain", SparseParam::kTextureNegativeGain)
        .value("kSparseThreshold", SparseParam::kSparseThreshold);

    py::class_<SparseParamInfo>(m, "SparseParamInfo")
        .def_readonly("id", &SparseParamInfo::id)
        .def_property_readonly("name", [](const SparseParamInfo& i) { return std::string(i.name ? i.name : ""); })
        .def_readonly("min", &SparseParamInfo::min)
        .def_readonly("max", &SparseParamInfo::max)
        .def_readonly("def_", &SparseParamInfo::def, "The chip vendor's default (`def` is a Python keyword).");

    py::class_<StereoSensorMode>(m, "StereoSensorMode", "One geometry the sensor driver can be put into.")
        .def_readonly("index", &StereoSensorMode::index, "Goes in StereoOpenParams.sensor_mode.")
        .def_readonly("width", &StereoSensorMode::width)
        .def_readonly("height", &StereoSensorMode::height)
        .def_readonly("fps", &StereoSensorMode::fps, "Frame rates this mode accepts, ascending.")
        .def_readonly("read_x", &StereoSensorMode::read_x, "Where the window sits in the sensor's frame; -1 when unknown.")
        .def_readonly("read_y", &StereoSensorMode::read_y);

    py::class_<StereoStreamInfo>(m, "StereoStreamInfo", "What the stream was opened as, per eye.")
        .def_readonly("width", &StereoStreamInfo::width)
        .def_readonly("height", &StereoStreamInfo::height)
        .def_readonly("pixel_format", &StereoStreamInfo::pixel_format, "For example \"GRBG 10-bit\".");

    // --- capabilities in depth_capabilities.hpp ---
    py::class_<ICaptureModeControl>(m, "CaptureModeControl",
                                    "The capture modes a device can run, where the choice is more than independent controls.")
        .def("list_capture_modes", readValue("list_capture_modes", &ICaptureModeControl::listCaptureModes),
             "The modes this device can run, in a stable order.")
        .def("get_capture_mode", readValue("get_capture_mode", &ICaptureModeControl::getCaptureMode),
             "The id of the running mode.")
        .def("set_capture_mode", writeValue("set_capture_mode", &ICaptureModeControl::setCaptureMode), py::arg("id"),
             "Switch mode. This restarts streaming; a mode the camera refuses leaves the previous one running.");

    py::class_<IExposureControl>(m, "ExposureControl", "Exposure of a hardware depth camera.")
        .def("get_auto_exposure", readValue("get_auto_exposure", &IExposureControl::getAutoExposure))
        .def("get_exposure", readValue("get_exposure", &IExposureControl::getExposure))
        .def("get_exposure_range", readValue("get_exposure_range", &IExposureControl::getExposureRange))
        .def("set_auto_exposure", &IExposureControl::setAutoExposure, py::arg("on"))
        .def("set_exposure", &IExposureControl::setExposure, py::arg("value"))
        .def("exposure_tracks_auto", &IExposureControl::exposureTracksAuto,
             "Whether get_exposure() follows the camera's own loop while auto exposure is on. False: it\n"
             "returns only the last value set, so it is not the exposure the loop chose.");

    py::class_<ISensorExposureControl>(m, "SensorExposureControl",
                                       "The image sensors' own exposure and gain. Setting them is refused while the\n"
                                       "camera's exposure loop runs (turn auto exposure off first).")
        .def("sensor_count", &ISensorExposureControl::sensorCount, "How many sensors can be reached; 0 when none.")
        .def("read_sensor_exposure", readIndexed("read_sensor_exposure", &ISensorExposureControl::readSensorExposure),
             py::arg("index"), "What sensor `index` runs at, read from the sensor.")
        .def("get_sensor_gain_range", readRange("get_sensor_gain_range", &ISensorExposureControl::getSensorGainRange),
             py::arg("index"), "(min, max) of the total gain, in multiples of x1.")
        .def("set_sensor_gain", writeValue("set_sensor_gain", &ISensorExposureControl::setSensorGain),
             py::arg("index"), py::arg("gain"))
        .def("get_analog_gain_range", readRange("get_analog_gain_range", &ISensorExposureControl::getAnalogGainRange),
             py::arg("index"))
        .def("set_analog_gain", writeValue("set_analog_gain", &ISensorExposureControl::setAnalogGain),
             py::arg("index"), py::arg("gain"))
        .def("get_digital_gain_range", readRange("get_digital_gain_range", &ISensorExposureControl::getDigitalGainRange),
             py::arg("index"))
        .def("set_digital_gain", writeValue("set_digital_gain", &ISensorExposureControl::setDigitalGain),
             py::arg("index"), py::arg("gain"))
        .def("get_sensor_exposure_range",
             readRange("get_sensor_exposure_range", &ISensorExposureControl::getSensorExposureRange), py::arg("index"),
             "(min, max) integration time in milliseconds at the running mode.")
        .def("set_sensor_exposure", writeValue("set_sensor_exposure", &ISensorExposureControl::setSensorExposure),
             py::arg("index"), py::arg("ms"));

    py::class_<IWhiteBalanceControl>(m, "WhiteBalanceControl", "White balance of a hardware depth camera.")
        .def("get_auto_white_balance", readValue("get_auto_white_balance", &IWhiteBalanceControl::getAutoWhiteBalance))
        .def("get_white_balance", readValue("get_white_balance", &IWhiteBalanceControl::getWhiteBalance))
        .def("get_white_balance_range", readValue("get_white_balance_range", &IWhiteBalanceControl::getWhiteBalanceRange))
        .def("set_auto_white_balance", &IWhiteBalanceControl::setAutoWhiteBalance, py::arg("on"))
        .def("set_white_balance", &IWhiteBalanceControl::setWhiteBalance, py::arg("value"))
        .def("white_balance_tracks_auto", &IWhiteBalanceControl::whiteBalanceTracksAuto,
             "Whether get_white_balance() follows the camera's loop while auto white balance is on.");

    py::class_<IHardwarePostProcessControl>(m, "HardwarePostProcessControl",
                                            "The post-process block of a camera that computes depth on the chip.")
        .def("get_hardware_post_process",
             readValue("get_hardware_post_process", &IHardwarePostProcessControl::getHardwarePostProcess))
        .def("set_hardware_post_process", &IHardwarePostProcessControl::setHardwarePostProcess, py::arg("on"));

    py::class_<ISparseModeControl>(m, "SparseModeControl",
                                   "The chip's sparse depth mode: pixels that fail its confidence checks are left empty (0).")
        .def("list_sparse_params", readValue("list_sparse_params", &ISparseModeControl::listSparseParams),
             "Every parameter, in SparseParam order.")
        .def("get_sparse_mode", readValue("get_sparse_mode", &ISparseModeControl::getSparseMode))
        .def("set_sparse_mode", writeValue("set_sparse_mode", &ISparseModeControl::setSparseMode), py::arg("enabled"))
        .def("get_sparse_param",
             [](ISparseModeControl& c, SparseParam id) {
                 int value = 0;
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = c.getSparseParam(id, value);
                 }
                 if (!ok) callFailed("get_sparse_param");
                 return value;
             },
             py::arg("id"))
        .def("set_sparse_param", writeValue("set_sparse_param", &ISparseModeControl::setSparseParam), py::arg("id"),
             py::arg("value"), "Raises for a value outside the parameter's range.")
        .def("reset_sparse_defaults", readValue("reset_sparse_defaults", &ISparseModeControl::resetSparseDefaults),
             "Factory reset of the depth-quality block. Returns the parameters' defaults, in SparseParam order.");

    py::class_<IChipRectification>(m, "ChipRectification",
                                   "The rectification a camera that rectifies on the chip runs. Volatile: a mode change\n"
                                   "or a reopen reloads the calibration slot.")
        .def("chip_rectify_params",
             [](IChipRectification& c) {
                 StereoRectifyParams params;
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = c.chipRectifyParams(params);
                 }
                 if (!ok) callFailed("chip_rectify_params");
                 return params;
             },
             "R1, R2, P1, P2 and the per-eye size of the running mode's slot (cndcam.StereoRectifyParams).")
        .def("set_chip_right_rotation",
             [](IChipRectification& c, const py::array_t<double, py::array::c_style | py::array::forcecast>& r2) {
                 if (r2.size() != 9)
                     cndcam_py::raiseStatus(Status::Error(StatusCode::InvalidParam,
                                                          "R2 needs 9 values (a 3x3 matrix, row-major)"));
                 std::array<double, 9> rotation;
                 std::copy(r2.data(), r2.data() + 9, rotation.begin());
                 bool ok;
                 {
                     py::gil_scoped_release release;
                     ok = c.setChipRightRotation(rotation.data());
                 }
                 if (!ok) callFailed("set_chip_right_rotation");
             },
             py::arg("R2"), "Rectify the right eye with R2 (9 values, row-major) from now on.");

    py::class_<IDeviceInfo>(m, "DeviceInfoQuery", "What the device says about itself (IDeviceInfo; the name DeviceInfo is the struct).")
        .def("get_firmware_version",
             [](IDeviceInfo& d) {
                 char buf[256] = {};
                 if (!d.getFirmwareVersion(buf, sizeof buf)) callFailed("get_firmware_version");
                 return text(buf, sizeof buf);
             })
        .def("get_serial_number",
             [](IDeviceInfo& d) {
                 char buf[256] = {};
                 if (!d.getSerialNumber(buf, sizeof buf)) callFailed("get_serial_number");
                 return text(buf, sizeof buf);
             });

    py::class_<IDepthDeviceControl>(m, "DepthDeviceControl", "Depth-sensor-specific options.")
        .def("get_power_line_frequency",
             readValue("get_power_line_frequency", &IDepthDeviceControl::getPowerLineFrequency))
        .def("set_power_line_frequency", &IDepthDeviceControl::setPowerLineFrequency, py::arg("value"));

    // --- capabilities in stereo_capabilities.hpp ---
    py::class_<IStereoSyncControl>(m, "StereoSyncControl", "Sync and pairing of a stereo source.")
        .def("get_hardware_sync_enabled",
             readValue("get_hardware_sync_enabled", &IStereoSyncControl::getHardwareSyncEnabled))
        .def("get_frame_offset", readValue("get_frame_offset", &IStereoSyncControl::getFrameOffset),
             "Signed frame offset between the left and right streams.")
        .def("set_hardware_sync_enabled", &IStereoSyncControl::setHardwareSyncEnabled, py::arg("on"))
        .def("set_frame_offset", &IStereoSyncControl::setFrameOffset, py::arg("value"));

    py::class_<IStereoSensorControl>(m, "StereoSensorControl",
                                     "Per-eye exposure and gain. While the source's exposure loop runs it owns both.")
        .def("get_left_exposure", readValue("get_left_exposure", &IStereoSensorControl::getLeftExposure))
        .def("get_right_exposure", readValue("get_right_exposure", &IStereoSensorControl::getRightExposure))
        .def("get_left_gain", readValue("get_left_gain", &IStereoSensorControl::getLeftGain))
        .def("get_right_gain", readValue("get_right_gain", &IStereoSensorControl::getRightGain))
        .def("get_exposure_range", readValue("get_exposure_range", &IStereoSensorControl::getExposureRange))
        .def("get_gain_range", readValue("get_gain_range", &IStereoSensorControl::getGainRange))
        .def("set_left_exposure", &IStereoSensorControl::setLeftExposure, py::arg("value"))
        .def("set_right_exposure", &IStereoSensorControl::setRightExposure, py::arg("value"))
        .def("set_left_gain", &IStereoSensorControl::setLeftGain, py::arg("value"))
        .def("set_right_gain", &IStereoSensorControl::setRightGain, py::arg("value"))
        .def("get_auto_exposure", readValue("get_auto_exposure", &IStereoSensorControl::getAutoExposure))
        .def("set_auto_exposure", &IStereoSensorControl::setAutoExposure, py::arg("on"),
             "A request, applied between frames. get_auto_exposure() reports False afterwards when the source declined.")
        .def("get_auto_white_balance", readValue("get_auto_white_balance", &IStereoSensorControl::getAutoWhiteBalance))
        .def("set_auto_white_balance", &IStereoSensorControl::setAutoWhiteBalance, py::arg("on"));

#if CNDCAM_WITH_SWISP
    // Only in an SDK built with the Nexell SW ISP (cndcam/build_config.hpp).
    py::class_<IStereoIspControl>(m, "StereoIspControl",
                                  "The ISP's settings while streaming. Read the config in force, change what you need, hand it back.")
        .def("isp_config", &IStereoIspControl::ispConfig, "What the ISP actually applied (cndcam.swisp.IspConfig).")
        .def("set_isp_config", &IStereoIspControl::setIspConfig, py::arg("config"),
             "Apply from the next frame boundary. Returns a cndcam.swisp.IspApplyResult: config_id stamps the\n"
             "frames it applies to, adjusted lists the fields the source could not take as given.");
#endif

    py::class_<IStereoSensorModes>(m, "StereoSensorModes",
                                   "The geometries the sensor driver offers. Query only: a mode is chosen at open\n"
                                   "(StereoOpenParams.sensor_mode).")
        .def("sensor_modes", &IStereoSensorModes::sensorModes, "Empty when the source has no fixed mode table.")
        .def("current_sensor_mode", &IStereoSensorModes::currentSensorMode,
             "The mode the source was last opened with; -1 when none was requested.");

    py::class_<IStereoHostFrames>(m, "StereoHostFrames",
                                  "Whether the source puts each frame in host memory (StereoCamera.set_host_frames() is the\n"
                                  "shortcut for the setter).")
        .def("set_host_frames", &IStereoHostFrames::setHostFrames, py::arg("on"))
        .def("host_frames", &IStereoHostFrames::hostFrames);

    py::class_<IStereoRawPlanes>(m, "StereoRawPlanes",
                                 "Whether the source also hands out the raw Bayer planes. Takes effect on the next\n"
                                 "grab; set it from the thread that grabs.")
        .def("set_want_raw", &IStereoRawPlanes::setWantRaw, py::arg("on"))
        .def("want_raw", &IStereoRawPlanes::wantRaw);

    py::class_<IMemoryReport>(m, "MemoryReport", "What the source has allocated: capture and ISP buffers, per eye.")
        .def("memory_usage", &IMemoryReport::memoryUsage,
             "A snapshot for logging. Ask once frames are flowing, with the stages you use switched on.");

    py::class_<IStereoStreamInfo>(m, "StereoStreamInfoQuery", "What the stream was opened as (IStereoStreamInfo; the name StereoStreamInfo is the struct).")
        .def("stream_info", readValue("stream_info", &IStereoStreamInfo::streamInfo),
             "The size and pixel format the driver settled on. Raises while no stream is open.");

    // --- the entry points ---
    py::class_<IDepthCamera, std::shared_ptr<IDepthCamera>> depth =
        py::reinterpret_borrow<py::class_<IDepthCamera, std::shared_ptr<IDepthCamera>>>(m.attr("DepthCamera"));
    py::class_<IStereoRawSource, std::shared_ptr<IStereoRawSource>> stereo =
        py::reinterpret_borrow<py::class_<IStereoRawSource, std::shared_ptr<IStereoRawSource>>>(m.attr("StereoCamera"));

    // Each returns the capability, or None when the camera does not have it. The capability belongs to
    // the camera: keep the camera alive while you use it.
    constexpr const char* kAsDoc = "The capability, or None when this camera does not have it.";
    defAs<ICaptureModeControl>(depth, "as_capture_mode_control", kAsDoc);
    defAs<IExposureControl>(depth, "as_exposure_control", kAsDoc);
    defAs<ISensorExposureControl>(depth, "as_sensor_exposure_control", kAsDoc);
    defAs<IWhiteBalanceControl>(depth, "as_white_balance_control", kAsDoc);
    defAs<IHardwarePostProcessControl>(depth, "as_hardware_post_process_control", kAsDoc);
    defAs<ISparseModeControl>(depth, "as_sparse_mode_control", kAsDoc);
    defAs<IChipRectification>(depth, "as_chip_rectification", kAsDoc);
    defAs<IDeviceInfo>(depth, "as_device_info", kAsDoc);
    defAs<IDepthDeviceControl>(depth, "as_depth_device_control", kAsDoc);

    defAs<ICaptureModeControl>(stereo, "as_capture_mode_control", kAsDoc);
    defAs<IExposureControl>(stereo, "as_exposure_control", kAsDoc);
    defAs<ISensorExposureControl>(stereo, "as_sensor_exposure_control", kAsDoc);
    defAs<IWhiteBalanceControl>(stereo, "as_white_balance_control", kAsDoc);
    defAs<IHardwarePostProcessControl>(stereo, "as_hardware_post_process_control", kAsDoc);
    defAs<ISparseModeControl>(stereo, "as_sparse_mode_control", kAsDoc);
    defAs<IChipRectification>(stereo, "as_chip_rectification", kAsDoc);
    defAs<IDeviceInfo>(stereo, "as_device_info", kAsDoc);
    defAs<IDepthDeviceControl>(stereo, "as_depth_device_control", kAsDoc);
    defAs<IStereoSyncControl>(stereo, "as_stereo_sync_control", kAsDoc);
    defAs<IStereoSensorControl>(stereo, "as_stereo_sensor_control", kAsDoc);
#if CNDCAM_WITH_SWISP
    defAs<IStereoIspControl>(stereo, "as_stereo_isp_control", kAsDoc);
#endif
    defAs<IStereoSensorModes>(stereo, "as_stereo_sensor_modes", kAsDoc);
    defAs<IStereoHostFrames>(stereo, "as_stereo_host_frames", kAsDoc);
    defAs<IStereoRawPlanes>(stereo, "as_stereo_raw_planes", kAsDoc);
    defAs<IMemoryReport>(stereo, "as_memory_report", kAsDoc);
    defAs<IStereoStreamInfo>(stereo, "as_stereo_stream_info", kAsDoc);

    // Shortcuts for what the tutorials use.
    depth.def(
        "capture_mode",
        [](IDepthCamera& cam) -> std::optional<CaptureModeInfo> {
            auto* modes = cam.as<ICaptureModeControl>();
            int running = -1;
            if (!modes || !modes->getCaptureMode(running)) return std::nullopt;
            std::vector<CaptureModeInfo> available;
            if (!modes->listCaptureModes(available)) return std::nullopt;
            for (const auto& info : available)
                if (info.id == running) return info;
            return std::nullopt;
        },
        "The running capture mode (CaptureModeInfo), or None when the backend has no selectable modes.\n"
        "Joins as_capture_mode_control().get_capture_mode() and list_capture_modes().");
    stereo.def(
        "set_host_frames",
        [](IStereoRawSource& cam, bool on) {
            auto* host = cam.as<IStereoHostFrames>();
            if (!host)
                cndcam_py::raiseStatus(Status::Error(StatusCode::NotSupported,
                                                     "this camera does not support GPU-only capture"));
            host->setHostFrames(on);
        },
        py::arg("on"),
        "True (the default): frames also arrive as numpy images. False: only the GPU views\n"
        "(cuda_left/cuda_right) are filled, which saves a download per eye.");
}

} // namespace cndcam_py
