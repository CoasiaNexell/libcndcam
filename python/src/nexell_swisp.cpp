// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// nexell_swisp: the Nexell SW ISP (nexell/swisp/*.hpp), as the submodule cndcam.swisp.
//
// The settings (IspConfig and its parts), which StereoOpenParams.isp uses, and the session
// (IspSession), which turns raw Bayer frames into pictures, both come from the installed
// libnexell-swisp: they are bound only in an SDK built with it (CNDCAM_WITH_SWISP in
// cndcam/build_config.hpp; CNDCAM_PY_SWISP here, a Jetson). Elsewhere cndcam.swisp is empty.
#include "cndcam_common.hpp"

#include <cndcam/build_config.hpp>
#if CNDCAM_WITH_SWISP
#include <cndcam/isp_config.hpp>
#endif

#include <pybind11/stl.h>

#include <string>
#include <vector>

#ifdef CNDCAM_PY_SWISP
#include <nexell/swisp/isp_config_io.hpp>
#include <nexell/swisp/session.hpp>
#include <nexell/swisp/version.hpp>

#include <array>
#include <limits>
#include <optional>
#endif

namespace py = pybind11;

namespace cndcam_py {

#if CNDCAM_WITH_SWISP
namespace sw = nexell::swisp;

namespace {

void bindConfig(py::module_& m) {
    py::enum_<sw::AeMetering>(m, "AeMetering")
        .value("Average", sw::AeMetering::Average)
        .value("Center", sw::AeMetering::Center);
    py::enum_<sw::CcmMode>(m, "CcmMode").value("Off", sw::CcmMode::Off).value("Sensor", sw::CcmMode::Sensor);
    py::enum_<sw::ToneCurve>(m, "ToneCurve").value("Gamma", sw::ToneCurve::Gamma).value("Srgb", sw::ToneCurve::Srgb);
    py::enum_<sw::LumaNrMethod>(m, "LumaNrMethod")
        .value("Bilateral", sw::LumaNrMethod::Bilateral)
        .value("Nlm", sw::LumaNrMethod::Nlm);
    py::enum_<sw::SharpenProfile>(m, "SharpenProfile")
        .value("Off", sw::SharpenProfile::Off)
        .value("Natural", sw::SharpenProfile::Natural)
        .value("Crisp", sw::SharpenProfile::Crisp);

    py::class_<sw::AeRoi>(m, "AeRoi")
        .def(py::init<>())
        .def_readwrite("x", &sw::AeRoi::x)
        .def_readwrite("y", &sw::AeRoi::y)
        .def_readwrite("w", &sw::AeRoi::w)
        .def_readwrite("h", &sw::AeRoi::h);
    py::class_<sw::AeConfig>(m, "AeConfig")
        .def(py::init<>())
        .def_readwrite("enabled", &sw::AeConfig::enabled)
        .def_readwrite("flicker_hz", &sw::AeConfig::flicker_hz)
        .def_readwrite("exposure_max_us", &sw::AeConfig::exposure_max_us)
        .def_readwrite("exposure_min_us", &sw::AeConfig::exposure_min_us)
        .def_readwrite("gain_max", &sw::AeConfig::gain_max)
        .def_readwrite("target", &sw::AeConfig::target)
        .def_readwrite("ev_stops", &sw::AeConfig::ev_stops)
        .def_readwrite("metering", &sw::AeConfig::metering)
        .def_readwrite("roi", &sw::AeConfig::roi)
        .def_readwrite("speed", &sw::AeConfig::speed);
    py::class_<sw::AwbConfig>(m, "AwbConfig").def(py::init<>()).def_readwrite("enabled", &sw::AwbConfig::enabled);
    py::class_<sw::CcmConfig>(m, "CcmConfig").def(py::init<>()).def_readwrite("mode", &sw::CcmConfig::mode);
    py::class_<sw::ToneConfig>(m, "ToneConfig")
        .def(py::init<>())
        .def_readwrite("curve", &sw::ToneConfig::curve)
        .def_readwrite("gamma", &sw::ToneConfig::gamma)
        .def_readwrite("contrast", &sw::ToneConfig::contrast)
        .def_readwrite("lift", &sw::ToneConfig::lift)
        .def_readwrite("toe_sigmas", &sw::ToneConfig::toe_sigmas);
    py::class_<sw::ShadingConfig>(m, "ShadingConfig")
        .def(py::init<>())
        .def_readwrite("strength", &sw::ShadingConfig::strength)
        .def_readwrite("gain_limit", &sw::ShadingConfig::gain_limit)
        .def_readwrite("high_gain_limit", &sw::ShadingConfig::high_gain_limit)
        .def_readwrite("high_gain_from_x", &sw::ShadingConfig::high_gain_from_x);
    py::class_<sw::NrConfig>(m, "NrConfig")
        .def(py::init<>())
        .def_readwrite("enabled", &sw::NrConfig::enabled)
        .def_readwrite("strength", &sw::NrConfig::strength);
    py::class_<sw::LumaNrConfig>(m, "LumaNrConfig")
        .def(py::init<>())
        .def_readwrite("enabled", &sw::LumaNrConfig::enabled)
        .def_readwrite("strength", &sw::LumaNrConfig::strength)
        .def_readwrite("method", &sw::LumaNrConfig::method)
        .def_readwrite("radius", &sw::LumaNrConfig::radius);
    py::class_<sw::ChromaNrConfig>(m, "ChromaNrConfig")
        .def(py::init<>())
        .def_readwrite("enabled", &sw::ChromaNrConfig::enabled)
        .def_readwrite("strength", &sw::ChromaNrConfig::strength)
        .def_readwrite("radius", &sw::ChromaNrConfig::radius)
        .def_readwrite("coarse_radius", &sw::ChromaNrConfig::coarse_radius);
    py::class_<sw::SharpenConfig>(m, "SharpenConfig")
        .def(py::init<>())
        .def_readwrite("profile", &sw::SharpenConfig::profile)
        .def_readwrite("strength", &sw::SharpenConfig::strength)
        .def_readwrite("gain_floor", &sw::SharpenConfig::gain_floor);
    py::class_<sw::IspConfig>(m, "IspConfig",
                              "What a user may set on the ISP. Start from a camera's default_open_params_for().isp or\n"
                              "IspSession.default_config(), change what you mean to, and hand the whole config back.")
        .def(py::init<>())
        .def_readwrite("ae", &sw::IspConfig::ae)
        .def_readwrite("awb", &sw::IspConfig::awb)
        .def_readwrite("ccm", &sw::IspConfig::ccm)
        .def_readwrite("tone", &sw::IspConfig::tone)
        .def_readwrite("shading", &sw::IspConfig::shading)
        .def_readwrite("chroma_nr", &sw::IspConfig::chroma_nr)
        .def_readwrite("luma_nr", &sw::IspConfig::luma_nr)
        .def_readwrite("sharpen", &sw::IspConfig::sharpen)
        .def_readwrite("want_raw", &sw::IspConfig::want_raw);
}

#ifdef CNDCAM_PY_SWISP

[[noreturn]] void raiseSwisp(const sw::Status& status) {
    // The codes are the CNDCAM SDK's, value for value (nexell/swisp/status.hpp).
    raiseStatus(cndcam::Status::Error(static_cast<cndcam::StatusCode>(static_cast<int>(status.code())),
                                      status.message()));
}

// A 16-bit Bayer mosaic lent to the session. `keep` holds the data for the length of the call.
struct RawImage {
    py::array keep;
    sw::Buffer buffer;
};
RawImage rawImage(const py::array& array) {
    auto packed = py::array_t<uint16_t, py::array::c_style | py::array::forcecast>::ensure(array);
    if (!packed || packed.ndim() != 2)
        raiseStatus(cndcam::Status::Error(cndcam::StatusCode::InvalidParam,
                                          "expected a uint16 Bayer mosaic of shape (height, width)"));
    RawImage out;
    out.keep = packed;
    const int height = static_cast<int>(packed.shape(0)), width = static_cast<int>(packed.shape(1));
    out.buffer = sw::Buffer::fromHost(packed.data(), width, height, static_cast<size_t>(width) * sizeof(uint16_t));
    return out;
}

// One processed pair. The device images are the session's output slots: valid until the next
// process() on the same session.
struct PySwispFrame {
    py::tuple image;        // (left, right) CudaImage
    py::tuple host_image;   // (left, right) numpy BGR, or (None, None) unless set_host_output(True)
    py::tuple sensor;       // (left, right) SensorState, as given
    uint64_t sequence = 0;
    uint64_t timestamp_ns = 0;
    uint32_t config_id = 0;
};

PyCudaImage deviceImage(const sw::Buffer& b, sw::PixelFormat format) {
    if (b.kind != sw::Buffer::Kind::Native || b.native == nullptr)
        raiseStatus(cndcam::Status::Error(cndcam::StatusCode::BackendError, "the ISP returned no device image"));
    if (b.pitch > static_cast<size_t>(std::numeric_limits<int>::max()))
        raiseStatus(cndcam::Status::Error(cndcam::StatusCode::BackendError, "invalid ISP device pitch"));
    cndcam::CudaImageBuffer out;
    out.data = b.native;
    out.width = b.width;
    out.height = b.height;
    out.stride = static_cast<int>(b.pitch);
    out.format = format == sw::PixelFormat::Gray8 ? cndcam::PixelFormat::GRAY8 : cndcam::PixelFormat::BGR8;
    return PyCudaImage{out, nullptr};
}

py::object hostImageOf(const sw::Buffer& b, sw::PixelFormat format) {
    if (b.kind != sw::Buffer::Kind::Host || b.host == nullptr) return py::none();
    cndcam::ImageBuffer view;
    view.data = static_cast<const uint8_t*>(b.host);
    view.width = b.width;
    view.height = b.height;
    view.stride = static_cast<int>(b.pitch);
    view.format = format == sw::PixelFormat::Gray8 ? cndcam::PixelFormat::GRAY8 : cndcam::PixelFormat::BGR8;
    return copyImage(view);
}

void bindSession(py::module_& m) {
    py::enum_<sw::PixelFormat>(m, "PixelFormat").value("Bgr8", sw::PixelFormat::Bgr8).value("Gray8", sw::PixelFormat::Gray8);
    py::enum_<sw::BayerPattern>(m, "BayerPattern",
                                "The colour of the top-left pixel of the mosaic (the V4L2 fourcc convention).")
        .value("Rggb", sw::BayerPattern::Rggb)
        .value("Grbg", sw::BayerPattern::Grbg)
        .value("Gbrg", sw::BayerPattern::Gbrg)
        .value("Bggr", sw::BayerPattern::Bggr);
    py::enum_<sw::Eyes>(m, "Eyes").value("Mono", sw::Eyes::Mono).value("Stereo", sw::Eyes::Stereo);

    py::class_<sw::ProfileParams>(m, "ProfileParams", "The profile files a session reads at open; empty paths take the installed ones.")
        .def(py::init<>())
        .def_readwrite("module_profile", &sw::ProfileParams::module_profile)
        .def_readwrite("usage_profile", &sw::ProfileParams::usage_profile)
        .def_readwrite("awb_calibration", &sw::ProfileParams::awb_calibration)
        .def_readwrite("overrides", &sw::ProfileParams::overrides);

    py::class_<sw::SensorState>(m, "SensorState", "What the sensor was doing when a frame was shot.")
        .def(py::init<>())
        .def_readwrite("exposure_us", &sw::SensorState::exposure_us)
        .def_readwrite("gain", &sw::SensorState::gain, "Driver units (the s5k3lu: 100 = x1, 1600 = x16).")
        .def_readwrite("red_balance", &sw::SensorState::red_balance, "256 = x1.")
        .def_readwrite("blue_balance", &sw::SensorState::blue_balance, "256 = x1.");

    py::class_<sw::RawParams>(m, "RawParams", "How to open a session on raw frames (IspSession.open_raw).")
        .def(py::init<>())
        .def_readwrite("eyes", &sw::RawParams::eyes)
        .def_readwrite("width", &sw::RawParams::width)
        .def_readwrite("height", &sw::RawParams::height)
        .def_readwrite("pattern", &sw::RawParams::pattern)
        .def_readwrite("bits", &sw::RawParams::bits)
        .def_readwrite("output", &sw::RawParams::output)
        .def_readwrite("sensor_mode", &sw::RawParams::sensor_mode)
        .def_readwrite("shading_corner_field", &sw::RawParams::shading_corner_field)
        .def_readwrite("profile", &sw::RawParams::profile)
        .def_readwrite("isp", &sw::RawParams::isp);

    py::class_<PySwispFrame>(m, "Frame", "One processed pair.")
        .def_readonly("image", &PySwispFrame::image, "(left, right) CudaImage, valid until the next process().")
        .def_readonly("host_image", &PySwispFrame::host_image)
        .def_readonly("sensor", &PySwispFrame::sensor)
        .def_readonly("sequence", &PySwispFrame::sequence)
        .def_readonly("timestamp_ns", &PySwispFrame::timestamp_ns)
        .def_readonly("config_id", &PySwispFrame::config_id);

    py::class_<sw::IspApplyResult>(m, "IspApplyResult")
        .def_readonly("accepted", &sw::IspApplyResult::accepted)
        .def_readonly("config_id", &sw::IspApplyResult::config_id)
        .def_property_readonly("adjusted", [](const sw::IspApplyResult& r) {
            std::vector<std::pair<std::string, std::string>> out;
            for (const auto& a : r.adjusted) out.emplace_back(a.field, a.reason);
            return out;
        }, "(field, reason) for each value the ISP did not take as given.");

    py::class_<sw::IspSession>(m, "IspSession", "The Nexell SW ISP: raw Bayer frames in, pictures out (on the GPU).")
        .def_static("default_config",
                    [](const sw::ProfileParams& profile) {
                        sw::Status s;
                        sw::IspConfig config = sw::IspSession::defaultConfig(profile, &s);
                        if (!s.ok()) raiseSwisp(s);
                        return config;
                    },
                    py::arg("profile") = sw::ProfileParams{},
                    "The module's settings: the defaults with the profile layers over them.")
        .def_static("installed_module_profile", &sw::IspSession::installedModuleProfile)
        .def("process",
             [](sw::IspSession& isp, const py::array& left, const py::array& right,
                const std::optional<sw::SensorState>& sensor_left, const std::optional<sw::SensorState>& sensor_right,
                uint64_t timestamp_ns) {
                 RawImage l = rawImage(left), r = rawImage(right);
                 sw::RawFrame in;
                 in.raw[0] = l.buffer;
                 in.raw[1] = r.buffer;
                 if (sensor_left) in.sensor[0] = *sensor_left;
                 if (sensor_right) in.sensor[1] = *sensor_right;
                 in.timestamp_ns = timestamp_ns;
                 sw::Frame out;
                 sw::Status s;
                 {
                     py::gil_scoped_release release;
                     s = isp.process(in, out);
                 }
                 if (!s.ok()) raiseSwisp(s);
                 PySwispFrame frame;
                 const sw::PixelFormat format = isp.output();
                 frame.image = py::make_tuple(deviceImage(out.image[0], format), deviceImage(out.image[1], format));
                 frame.host_image = py::make_tuple(hostImageOf(out.host_image[0], format),
                                                   hostImageOf(out.host_image[1], format));
                 frame.sensor = py::make_tuple(out.sensor[0], out.sensor[1]);
                 frame.sequence = out.sequence;
                 frame.timestamp_ns = out.timestamp_ns;
                 frame.config_id = out.config_id;
                 return frame;
             },
             py::arg("left"), py::arg("right"), py::arg("sensor_left") = std::nullopt,
             py::arg("sensor_right") = std::nullopt, py::arg("timestamp_ns") = 0,
             py::keep_alive<0, 1>(),
             "Run one pair of uint16 Bayer mosaics, (height, width) each, through the ISP, with the sensor state\n"
             "each was shot at. Raises cndcam.Error.")
        .def("width", &sw::IspSession::width)
        .def("height", &sw::IspSession::height)
        .def("eyes", &sw::IspSession::eyes)
        .def("output", &sw::IspSession::output)
        .def("sensor_mode", &sw::IspSession::sensorMode)
        .def("config", &sw::IspSession::config)
        .def("set_config", &sw::IspSession::setConfig, py::arg("config"),
             "Apply a new config from the next frame boundary; the result says what was adjusted.")
        .def("set_host_output", &sw::IspSession::setHostOutput, py::arg("on"),
             "Also copy each picture to host memory (Frame.host_image).")
        .def("host_output", &sw::IspSession::hostOutput)
        .def("is_open", &sw::IspSession::isOpen)
        .def("close", &sw::IspSession::close)
        .def_static("open_raw",
                    [](const sw::RawParams& params) {
                        sw::Status s;
                        auto isp = sw::IspSession::openRaw(params, s);
                        if (!isp) raiseSwisp(s);
                        return isp;
                    },
                    py::arg("params"), "Open a session on raw frames you bring yourself. Raises cndcam.Error.");

    m.def("library_version", [] { return std::string(sw::libraryVersion()); });
    m.def("library_commit", [] { return std::string(sw::libraryCommit()); });
}

// cndcam/isp_config_io.hpp: the SW ISP's YAML reader and writer, which the SDK puts in the cndcam
// namespace, so they go on the root module.
void bindConfigIo(py::module_& root) {
    root.def("read_isp_config",
             [](const std::string& path) {
                 sw::IspConfig config;
                 std::string error;
                 if (!sw::readIspConfig(path, config, error))
                     raiseStatus(cndcam::Status::Error(cndcam::StatusCode::IoError, error));
                 return config;
             },
             py::arg("path"), "Read an IspConfig from a YAML file. Raises cndcam.Error (IoError) with the reason.");
    root.def("write_isp_config",
             [](const std::string& path, const sw::IspConfig& config) {
                 std::string error;
                 if (!sw::writeIspConfig(path, config, error))
                     raiseStatus(cndcam::Status::Error(cndcam::StatusCode::IoError, error));
             },
             py::arg("path"), py::arg("config"), "Write an IspConfig to a YAML file. Raises cndcam.Error (IoError).");
}

#endif // CNDCAM_PY_SWISP

} // namespace
#endif // CNDCAM_WITH_SWISP

void bindSwisp(py::module_& root) {
#if CNDCAM_WITH_SWISP
    py::module_ m = root.def_submodule("swisp", "Nexell SW ISP");
    bindConfig(m);
#ifdef CNDCAM_PY_SWISP
    bindSession(m);
    bindConfigIo(root);
#endif
#else
    root.def_submodule("swisp", "Nexell SW ISP: not in this build (an SDK built without libnexell-swisp)");
#endif
}

} // namespace cndcam_py
